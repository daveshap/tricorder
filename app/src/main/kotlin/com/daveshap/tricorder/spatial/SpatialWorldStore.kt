package com.daveshap.tricorder.spatial

import com.daveshap.tricorder.ar.DepthPointExtractor
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.ScientificColorMap
import com.daveshap.tricorder.model.SensorFieldMode
import com.daveshap.tricorder.model.SensorLayer
import java.io.BufferedWriter
import java.io.DataInputStream
import java.io.DataOutputStream
import java.io.File
import java.io.FileWriter
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.util.Locale
import kotlin.math.abs
import kotlin.math.exp
import kotlin.math.floor
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * High-throughput sparse 3D spatial store (v0.4):
 * - Zero-allocation PrimitiveLongIntMap (eliminates GC pauses)
 * - Sub-millisecond array-copy snapshot so meshing runs 100% outside the store lock
 * - Adaptive LOD stride support to hold target 30 FPS under heavy multi-room scans
 * - Fast O(1) voxel & sensor queries for 4-DoF Monte Carlo Particle Filter relocalization
 */
class SpatialWorldStore {

  companion object {
    const val STRUCTURE_VOXEL_METERS = 0.08f
    const val SENSOR_VOXEL_METERS = 0.24f
    const val IMPUTED_GRID_METERS = 0.38f

    const val MAX_STRUCTURE_SLOTS = 64_000
    const val MAX_SENSOR_VOXELS = 16_000
    const val MAX_IMPUTED_POINTS = 2_400
    const val MAX_TRAJECTORY_POINTS = 10_000

    const val MESH_FLOATS_PER_VERTEX = 9 // x,y,z, nx,ny,nz, r,g,b
    const val MAX_MESH_TRIANGLES = 80_000
    const val MAX_MESH_VERTICES = MAX_MESH_TRIANGLES * 3

    const val STRUCT_POINT_FLOATS = 6 // x, y, z, r, g, b
    const val SENSOR_FLOATS_PER_VERTEX = 7 // x, y, z, r, g, b, alpha

    private const val SOLID_OCCUPANCY_THRESHOLD = 3
    private const val MAX_OCCUPANCY = 14

    fun packVoxelKey(ix: Int, iy: Int, iz: Int): Long {
      val x = (ix.toLong() + 1_048_576L) and 0x1FFFFFL
      val y = (iy.toLong() + 1_048_576L) and 0x1FFFFFL
      val z = (iz.toLong() + 1_048_576L) and 0x1FFFFFL
      return (x shl 42) or (y shl 21) or z
    }
  }

  class SensorVoxel(
    val ix: Int,
    val iy: Int,
    val iz: Int,
    var x: Float,
    var y: Float,
    var z: Float
  ) {
    var samples: Int = 0
    var wifiRssiDbm: Float = Float.NaN
    val wifiPerBssid: HashMap<String, Float> = HashMap(4)
    var bleRssiDbm: Float = Float.NaN
    var emfMagnitudeUt: Float = Float.NaN
    var emfWx: Float = 0f
    var emfWy: Float = 0f
    var emfWz: Float = 0f
    var lux: Float = Float.NaN
    var pressureHpa: Float = Float.NaN
    var gnssCn0DbHz: Float = Float.NaN

    fun blend(valueOld: Float, valueNew: Float, alpha: Float = 0.25f): Float {
      if (!valueNew.isFinite()) return valueOld
      if (!valueOld.isFinite()) return valueNew
      return valueOld * (1f - alpha) + valueNew * alpha
    }

    fun readChannel(layer: SensorLayer, selectedWifiBssid: String?): Float = when (layer) {
      SensorLayer.WIFI -> if (selectedWifiBssid != null) {
        wifiPerBssid[selectedWifiBssid] ?: Float.NaN
      } else {
        wifiRssiDbm
      }
      SensorLayer.BLE -> bleRssiDbm
      SensorLayer.EMF -> emfMagnitudeUt
      SensorLayer.LUX -> lux
      SensorLayer.PRESSURE -> pressureHpa
      SensorLayer.GNSS -> gnssCn0DbHz
    }
  }

  private val lock = Any()

  private val structureIndexByKey = PrimitiveLongIntMap(65_536)
  private val structureData = FloatArray(MAX_STRUCTURE_SLOTS * 9)
  private val structureIx = IntArray(MAX_STRUCTURE_SLOTS)
  private val structureIy = IntArray(MAX_STRUCTURE_SLOTS)
  private val structureIz = IntArray(MAX_STRUCTURE_SLOTS)
  private val structureOccupancy = ByteArray(MAX_STRUCTURE_SLOTS)
  private val structureKeysBySlot = LongArray(MAX_STRUCTURE_SLOTS) { Long.MIN_VALUE }
  private val freeStructureSlots = IntArray(MAX_STRUCTURE_SLOTS)
  private var freeSlotTop = 0
  private var highWaterSlots = 0
  private var activeSolidCount = 0
  private var evictionCursor = 0
  private var carveScanCursor = 0

  // Reusable lock-free mesher scratch arrays (only accessed by single mesh worker thread)
  private val snapData = FloatArray(MAX_STRUCTURE_SLOTS * 9)
  private val snapIx = IntArray(MAX_STRUCTURE_SLOTS)
  private val snapIy = IntArray(MAX_STRUCTURE_SLOTS)
  private val snapIz = IntArray(MAX_STRUCTURE_SLOTS)
  private val snapOcc = ByteArray(MAX_STRUCTURE_SLOTS)
  private val snapLookup = PrimitiveLongIntMap(65_536)

  @Volatile var structureGeneration: Int = 1
    private set
  @Volatile var sensorGeneration: Int = 1
    private set
  @Volatile var trajectoryGeneration: Int = 1
    private set
  @Volatile var surfaceTriangleCount = 0
    private set

  private val sensorVoxels = LinkedHashMap<Long, SensorVoxel>(4_096)
  private val sensorSpatialIndex = PrimitiveLongIntMap(8_192)
  private val sensorSlotList = ArrayList<SensorVoxel>(4_096)

  private val trajectoryData = FloatArray(MAX_TRAJECTORY_POINTS * 3)
  private var trajectoryCount = 0
  private var lastTrajX = Float.NaN
  private var lastTrajY = Float.NaN
  private var lastTrajZ = Float.NaN

  @Volatile var baselinePressureHpa: Float = Float.NaN
    private set

  fun getStructureCount(): Int = synchronized(lock) { activeSolidCount }
  fun getSensorVoxelCount(): Int = synchronized(lock) { sensorVoxels.size }

  fun computeScanCentroid(): FloatArray = synchronized(lock) {
    var sx = 0.0
    var sy = 0.0
    var sz = 0.0
    var n = 0
    for (slot in 0 until highWaterSlots) {
      if (structureOccupancy[slot] >= SOLID_OCCUPANCY_THRESHOLD) {
        val b = slot * 9
        sx += structureData[b]
        sy += structureData[b + 1]
        sz += structureData[b + 2]
        n++
      }
    }
    if (n == 0) {
      for (v in sensorVoxels.values) {
        sx += v.x
        sy += v.y
        sz += v.z
        n++
      }
    }
    if (n == 0) floatArrayOf(0f, 0f, 0f)
    else floatArrayOf((sx / n).toFloat(), (sy / n).toFloat(), (sz / n).toFloat())
  }

  /**
   * Returns sampled 3D trajectory positions [x0,y0,z0, x1,y1,z1, ...] to seed the Particle Filter!
   */
  fun getSeedPositionsForRelocalization(maxSeeds: Int = 200): FloatArray = synchronized(lock) {
    if (trajectoryCount > 0) {
      val step = (trajectoryCount / maxSeeds).coerceAtLeast(1)
      val out = ArrayList<Float>(maxSeeds * 3)
      var i = 0
      while (i < trajectoryCount) {
        val b = i * 3
        out.add(trajectoryData[b])
        out.add(trajectoryData[b + 1])
        out.add(trajectoryData[b + 2])
        i += step
      }
      return out.toFloatArray()
    }
    if (sensorVoxels.isNotEmpty()) {
      val out = ArrayList<Float>(min(sensorVoxels.size, maxSeeds) * 3)
      for (v in sensorVoxels.values.take(maxSeeds)) {
        out.add(v.x)
        out.add(v.y)
        out.add(v.z)
      }
      return out.toFloatArray()
    }
    val c = computeScanCentroid()
    return floatArrayOf(c[0], c[1], c[2])
  }

  /**
   * Fast O(1) check used by Monte Carlo Particle Filter: returns true if [wx, wy, wz] lands within
   * 1 voxel (~8-16cm) of a confirmed solid surface in the saved map!
   */
  fun hasSolidSurfaceNear(wx: Float, wy: Float, wz: Float): Boolean {
    val inv = 1f / STRUCTURE_VOXEL_METERS
    val ix = floor(wx * inv).toInt()
    val iy = floor(wy * inv).toInt()
    val iz = floor(wz * inv).toInt()
    synchronized(lock) {
      val direct = structureIndexByKey.getOrDefault(packVoxelKey(ix, iy, iz), -1)
      if (direct >= 0 && structureOccupancy[direct] >= SOLID_OCCUPANCY_THRESHOLD) return true
      // Check 6 face neighbors for 16cm tolerance
      val n1 = structureIndexByKey.getOrDefault(packVoxelKey(ix + 1, iy, iz), -1)
      if (n1 >= 0 && structureOccupancy[n1] >= SOLID_OCCUPANCY_THRESHOLD) return true
      val n2 = structureIndexByKey.getOrDefault(packVoxelKey(ix - 1, iy, iz), -1)
      if (n2 >= 0 && structureOccupancy[n2] >= SOLID_OCCUPANCY_THRESHOLD) return true
      val n3 = structureIndexByKey.getOrDefault(packVoxelKey(ix, iy + 1, iz), -1)
      if (n3 >= 0 && structureOccupancy[n3] >= SOLID_OCCUPANCY_THRESHOLD) return true
      val n4 = structureIndexByKey.getOrDefault(packVoxelKey(ix, iy - 1, iz), -1)
      if (n4 >= 0 && structureOccupancy[n4] >= SOLID_OCCUPANCY_THRESHOLD) return true
      val n5 = structureIndexByKey.getOrDefault(packVoxelKey(ix, iy, iz + 1), -1)
      if (n5 >= 0 && structureOccupancy[n5] >= SOLID_OCCUPANCY_THRESHOLD) return true
      val n6 = structureIndexByKey.getOrDefault(packVoxelKey(ix, iy, iz - 1), -1)
      if (n6 >= 0 && structureOccupancy[n6] >= SOLID_OCCUPANCY_THRESHOLD) return true
      return false
    }
  }

  /**
   * Fast O(1) sensor fingerprint lookup near [wx, wy, wz] for Particle Filter radio/EMF weighting.
   */
  fun lookupSensorNear(wx: Float, wy: Float, wz: Float): SensorVoxel? {
    val inv = 1f / SENSOR_VOXEL_METERS
    val ix = floor(wx * inv).toInt()
    val iy = floor(wy * inv).toInt()
    val iz = floor(wz * inv).toInt()
    synchronized(lock) {
      for (dx in -1..1) {
        for (dy in -1..1) {
          for (dz in -1..1) {
            val idx = sensorSpatialIndex.getOrDefault(packVoxelKey(ix + dx, iy + dy, iz + dz), -1)
            if (idx in 0 until sensorSlotList.size) {
              return sensorSlotList[idx]
            }
          }
        }
      }
      return null
    }
  }

  /**
   * Exports raw solid voxel arrays & sensor list snapshot for offline ScanCompiler (Gaussian Splats + Analytics).
   */
  data class RawScanDataSnapshot(
    val count: Int,
    val ix: IntArray,
    val iy: IntArray,
    val iz: IntArray,
    val data9: FloatArray, // x,y,z, r,g,b, nx,ny,nz
    val sensors: List<SensorVoxel>,
    val baselinePressure: Float
  )

  fun snapshotForCompiler(): RawScanDataSnapshot = synchronized(lock) {
    var solid = 0
    for (s in 0 until highWaterSlots) {
      if (structureOccupancy[s] >= SOLID_OCCUPANCY_THRESHOLD) solid++
    }
    val outIx = IntArray(solid)
    val outIy = IntArray(solid)
    val outIz = IntArray(solid)
    val outData = FloatArray(solid * 9)
    var w = 0
    for (s in 0 until highWaterSlots) {
      if (structureOccupancy[s] < SOLID_OCCUPANCY_THRESHOLD) continue
      outIx[w] = structureIx[s]
      outIy[w] = structureIy[s]
      outIz[w] = structureIz[s]
      System.arraycopy(structureData, s * 9, outData, w * 9, 9)
      w++
    }
    RawScanDataSnapshot(
      count = solid,
      ix = outIx,
      iy = outIy,
      iz = outIz,
      data9 = outData,
      sensors = sensorVoxels.values.toList(),
      baselinePressure = baselinePressureHpa
    )
  }

  fun clear() {
    synchronized(lock) {
      structureIndexByKey.clear()
      structureKeysBySlot.fill(Long.MIN_VALUE)
      structureOccupancy.fill(0)
      freeSlotTop = 0
      highWaterSlots = 0
      activeSolidCount = 0
      evictionCursor = 0
      carveScanCursor = 0
      surfaceTriangleCount = 0

      sensorVoxels.clear()
      sensorSpatialIndex.clear()
      sensorSlotList.clear()

      trajectoryCount = 0
      lastTrajX = Float.NaN
      lastTrajY = Float.NaN
      lastTrajZ = Float.NaN
      baselinePressureHpa = Float.NaN

      structureGeneration++
      sensorGeneration++
      trajectoryGeneration++
    }
  }

  fun addStructurePoints(points: FloatArray, count: Int) {
    if (count <= 0) return
    synchronized(lock) {
      val inv = 1f / STRUCTURE_VOXEL_METERS
      var idx = 0
      for (i in 0 until count) {
        val wx = points[idx]
        val wy = points[idx + 1]
        val wz = points[idx + 2]
        val r = points[idx + 3]
        val g = points[idx + 4]
        val b = points[idx + 5]
        val nx = points[idx + 6]
        val ny = points[idx + 7]
        val nz = points[idx + 8]
        idx += DepthPointExtractor.FLOATS_PER_POINT

        if (!wx.isFinite() || !wy.isFinite() || !wz.isFinite()) continue

        val ix = floor(wx * inv).toInt()
        val iy = floor(wy * inv).toInt()
        val iz = floor(wz * inv).toInt()
        val key = packVoxelKey(ix, iy, iz)

        val existingSlot = structureIndexByKey.getOrDefault(key, -1)
        if (existingSlot >= 0) {
          val base = existingSlot * 9
          structureData[base] = structureData[base] * 0.72f + wx * 0.28f
          structureData[base + 1] = structureData[base + 1] * 0.72f + wy * 0.28f
          structureData[base + 2] = structureData[base + 2] * 0.72f + wz * 0.28f
          structureData[base + 3] = structureData[base + 3] * 0.75f + r * 0.25f
          structureData[base + 4] = structureData[base + 4] * 0.75f + g * 0.25f
          structureData[base + 5] = structureData[base + 5] * 0.75f + b * 0.25f

          val snx = structureData[base + 6] * 0.75f + nx * 0.25f
          val sny = structureData[base + 7] * 0.75f + ny * 0.25f
          val snz = structureData[base + 8] * 0.75f + nz * 0.25f
          val nLen = sqrt(snx * snx + sny * sny + snz * snz).coerceAtLeast(1e-4f)
          structureData[base + 6] = snx / nLen
          structureData[base + 7] = sny / nLen
          structureData[base + 8] = snz / nLen

          val prevOcc = structureOccupancy[existingSlot].toInt()
          val nextOcc = (prevOcc + 2).coerceAtMost(MAX_OCCUPANCY)
          structureOccupancy[existingSlot] = nextOcc.toByte()
          if (prevOcc < SOLID_OCCUPANCY_THRESHOLD && nextOcc >= SOLID_OCCUPANCY_THRESHOLD) {
            activeSolidCount++
          }
        } else {
          val slot = allocateSlotLocked()
          structureKeysBySlot[slot] = key
          structureIndexByKey.put(key, slot)
          structureIx[slot] = ix
          structureIy[slot] = iy
          structureIz[slot] = iz
          structureOccupancy[slot] = 2

          val base = slot * 9
          structureData[base] = wx
          structureData[base + 1] = wy
          structureData[base + 2] = wz
          structureData[base + 3] = r
          structureData[base + 4] = g
          structureData[base + 5] = b
          structureData[base + 6] = nx
          structureData[base + 7] = ny
          structureData[base + 8] = nz
        }
      }
      structureGeneration++
    }
  }

  fun carveDynamicObstacles(
    depthGrid: FloatArray,
    gridW: Int,
    gridH: Int,
    worldToCam: FloatArray,
    fxNorm: Float,
    fyNorm: Float,
    cxNorm: Float,
    cyNorm: Float
  ) {
    synchronized(lock) {
      if (highWaterSlots == 0) return
      val batchToCheck = min(highWaterSlots, 3_500)
      var carvedAny = false

      for (step in 0 until batchToCheck) {
        val slot = carveScanCursor
        carveScanCursor = (carveScanCursor + 1) % highWaterSlots

        val occ = structureOccupancy[slot].toInt()
        if (occ <= 0) continue

        val base = slot * 9
        val wx = structureData[base]
        val wy = structureData[base + 1]
        val wz = structureData[base + 2]

        val cx = worldToCam[0] * wx + worldToCam[4] * wy + worldToCam[8] * wz + worldToCam[12]
        val cy = worldToCam[1] * wx + worldToCam[5] * wy + worldToCam[9] * wz + worldToCam[13]
        val cz = worldToCam[2] * wx + worldToCam[6] * wy + worldToCam[10] * wz + worldToCam[14]

        val voxelDist = -cz
        if (voxelDist !in 0.38f..4.1f) continue

        val uNorm = (cx / voxelDist) * fxNorm + cxNorm
        val vNorm = (-cy / voxelDist) * fyNorm + cyNorm
        if (uNorm !in 0.06f..0.94f || vNorm !in 0.06f..0.94f) continue

        val gx = (uNorm * gridW).toInt().coerceIn(1, gridW - 2)
        val gy = (vNorm * gridH).toInt().coerceIn(1, gridH - 2)

        var minMeasured = Float.POSITIVE_INFINITY
        var validSamples = 0
        for (dy in -1..1) {
          val row = (gy + dy) * gridW
          for (dx in -1..1) {
            val d = depthGrid[row + gx + dx]
            if (d > 0.25f) {
              validSamples++
              if (d < minMeasured) minMeasured = d
            }
          }
        }

        if (validSamples >= 7 && minMeasured > voxelDist + 0.24f) {
          val newOcc = occ - 3
          if (newOcc <= 0) {
            if (occ >= SOLID_OCCUPANCY_THRESHOLD) activeSolidCount = max(0, activeSolidCount - 1)
            val key = structureKeysBySlot[slot]
            if (key != Long.MIN_VALUE) structureIndexByKey.remove(key)
            structureKeysBySlot[slot] = Long.MIN_VALUE
            structureOccupancy[slot] = 0
            freeStructureSlots[freeSlotTop++] = slot
          } else {
            if (occ >= SOLID_OCCUPANCY_THRESHOLD && newOcc < SOLID_OCCUPANCY_THRESHOLD) {
              activeSolidCount = max(0, activeSolidCount - 1)
            }
            structureOccupancy[slot] = newOcc.toByte()
          }
          carvedAny = true
        }
      }

      if (carvedAny) {
        structureGeneration++
      }
    }
  }

  private fun allocateSlotLocked(): Int {
    if (freeSlotTop > 0) {
      return freeStructureSlots[--freeSlotTop]
    }
    if (highWaterSlots < MAX_STRUCTURE_SLOTS) {
      return highWaterSlots++
    }
    for (tries in 0 until 64) {
      val candidate = evictionCursor
      evictionCursor = (evictionCursor + 1) % MAX_STRUCTURE_SLOTS
      if (structureOccupancy[candidate] < 6) {
        evictSlotLocked(candidate)
        return candidate
      }
    }
    val victim = evictionCursor
    evictionCursor = (evictionCursor + 1) % MAX_STRUCTURE_SLOTS
    evictSlotLocked(victim)
    return victim
  }

  private fun evictSlotLocked(slot: Int) {
    if (structureOccupancy[slot] >= SOLID_OCCUPANCY_THRESHOLD) {
      activeSolidCount = max(0, activeSolidCount - 1)
    }
    val oldKey = structureKeysBySlot[slot]
    if (oldKey != Long.MIN_VALUE) {
      structureIndexByKey.remove(oldKey)
    }
    structureKeysBySlot[slot] = Long.MIN_VALUE
    structureOccupancy[slot] = 0
  }

  fun recordSensorPoseSample(
    wx: Float,
    wy: Float,
    wz: Float,
    emfWorldX: Float,
    emfWorldY: Float,
    emfWorldZ: Float,
    snapshot: LiveSensorSnapshot
  ) {
    if (!wx.isFinite() || !wy.isFinite() || !wz.isFinite()) return

    synchronized(lock) {
      val movedSq = if (lastTrajX.isNaN()) Float.POSITIVE_INFINITY else {
        val dx = wx - lastTrajX
        val dy = wy - lastTrajY
        val dz = wz - lastTrajZ
        dx * dx + dy * dy + dz * dz
      }
      if (movedSq >= 0.08f * 0.08f && trajectoryCount < MAX_TRAJECTORY_POINTS) {
        val tBase = trajectoryCount * 3
        trajectoryData[tBase] = wx
        trajectoryData[tBase + 1] = wy
        trajectoryData[tBase + 2] = wz
        trajectoryCount++
        lastTrajX = wx
        lastTrajY = wy
        lastTrajZ = wz
        trajectoryGeneration++
      }

      if (baselinePressureHpa.isNaN() && snapshot.pressureHpa.isFinite()) {
        baselinePressureHpa = snapshot.pressureHpa
      }

      val inv = 1f / SENSOR_VOXEL_METERS
      val ix = floor(wx * inv).toInt()
      val iy = floor(wy * inv).toInt()
      val iz = floor(wz * inv).toInt()
      val key = packVoxelKey(ix, iy, iz)

      var voxel = sensorVoxels[key]
      if (voxel == null) {
        if (sensorVoxels.size >= MAX_SENSOR_VOXELS) {
          val eldestKey = sensorVoxels.keys.firstOrNull()
          if (eldestKey != null) sensorVoxels.remove(eldestKey)
        }
        voxel = SensorVoxel(
          ix = ix,
          iy = iy,
          iz = iz,
          x = (ix + 0.5f) * SENSOR_VOXEL_METERS,
          y = (iy + 0.5f) * SENSOR_VOXEL_METERS,
          z = (iz + 0.5f) * SENSOR_VOXEL_METERS
        )
        sensorVoxels[key] = voxel
        sensorSpatialIndex.put(key, sensorSlotList.size)
        sensorSlotList.add(voxel)
      }

      val alpha = if (voxel.samples == 0) 1f else 0.25f
      voxel.samples++
      voxel.x = voxel.x * 0.8f + wx * 0.2f
      voxel.y = voxel.y * 0.8f + wy * 0.2f
      voxel.z = voxel.z * 0.8f + wz * 0.2f

      voxel.wifiRssiDbm = voxel.blend(voxel.wifiRssiDbm, snapshot.wifiRssiDbm, alpha)
      for ((bssid, rssi) in snapshot.wifiByBssid) {
        val prev = voxel.wifiPerBssid[bssid] ?: Float.NaN
        voxel.wifiPerBssid[bssid] = voxel.blend(prev, rssi, alpha)
      }

      voxel.bleRssiDbm = voxel.blend(voxel.bleRssiDbm, snapshot.bleStrongestDbm, alpha)
      voxel.emfMagnitudeUt = voxel.blend(voxel.emfMagnitudeUt, snapshot.emfMagnitudeUt, alpha)
      if (snapshot.emfMagnitudeUt.isFinite()) {
        voxel.emfWx = voxel.emfWx * (1f - alpha) + emfWorldX * alpha
        voxel.emfWy = voxel.emfWy * (1f - alpha) + emfWorldY * alpha
        voxel.emfWz = voxel.emfWz * (1f - alpha) + emfWorldZ * alpha
      }
      voxel.lux = voxel.blend(voxel.lux, snapshot.lux, alpha)
      voxel.pressureHpa = voxel.blend(voxel.pressureHpa, snapshot.pressureHpa, alpha)

      val satOrCell = when {
        snapshot.gnssTop4Cn0DbHz.isFinite() -> snapshot.gnssTop4Cn0DbHz
        snapshot.cellularDbm.isFinite() -> (snapshot.cellularDbm + 125f) * 0.65f
        else -> Float.NaN
      }
      voxel.gnssCn0DbHz = voxel.blend(voxel.gnssCn0DbHz, satOrCell, alpha)
      sensorGeneration++
    }
  }

  /**
   * Lock-free solid surface & point-cloud builder!
   * Copies raw primitive arrays under lock in < 0.6ms, then builds both buffers completely outside [lock].
   */
  fun buildStructureAndMeshLockFree(
    meshBuffer: FloatBuffer,
    pointBuffer: FloatBuffer,
    sliceEnabled: Boolean,
    sliceCeilingY: Float,
    lodStride: Int = 1
  ): Pair<Int, Int> {
    val slotLimit: Int
    synchronized(lock) {
      slotLimit = highWaterSlots
      if (slotLimit > 0) {
        System.arraycopy(structureData, 0, snapData, 0, slotLimit * 9)
        System.arraycopy(structureIx, 0, snapIx, 0, slotLimit)
        System.arraycopy(structureIy, 0, snapIy, 0, slotLimit)
        System.arraycopy(structureIz, 0, snapIz, 0, slotLimit)
        System.arraycopy(structureOccupancy, 0, snapOcc, 0, slotLimit)
      }
    }

    meshBuffer.clear()
    pointBuffer.clear()
    if (slotLimit == 0) {
      meshBuffer.flip()
      pointBuffer.flip()
      surfaceTriangleCount = 0
      return 0 to 0
    }

    // Build zero-allocation lookup table on the worker thread
    snapLookup.clear()
    var ptCount = 0
    val safeStride = lodStride.coerceIn(1, 4)

    for (slot in 0 until slotLimit) {
      if (snapOcc[slot] < SOLID_OCCUPANCY_THRESHOLD) continue
      val b = slot * 9
      val y = snapData[b + 1]
      if (sliceEnabled && y > sliceCeilingY) continue

      snapLookup.put(packVoxelKey(snapIx[slot], snapIy[slot], snapIz[slot]), slot)
      if (slot % safeStride == 0 && pointBuffer.remaining() >= 6) {
        pointBuffer.put(snapData, b, 6)
        ptCount++
      }
    }

    val halfSurfel = STRUCTURE_VOXEL_METERS * 0.56f * safeStride.coerceAtMost(2)
    for (slot in 0 until slotLimit step safeStride) {
      if (snapOcc[slot] < SOLID_OCCUPANCY_THRESHOLD) continue
      val b0 = slot * 9
      if (sliceEnabled && snapData[b0 + 1] > sliceCeilingY) continue
      if (meshBuffer.remaining() < 6 * MESH_FLOATS_PER_VERTEX) break

      val nx = snapData[b0 + 6]
      val ny = snapData[b0 + 7]
      val nz = snapData[b0 + 8]
      val ax = abs(nx)
      val ay = abs(ny)
      val az = abs(nz)

      val ix = snapIx[slot]
      val iy = snapIy[slot]
      val iz = snapIz[slot]

      var stitched = false
      if (safeStride == 1) {
        if (ay >= ax && ay >= az) {
          val sRight = findSnapNeighbor(ix + 1, iy, iz, 1)
          val sFwd = findSnapNeighbor(ix, iy, iz + 1, 1)
          val sDiag = findSnapNeighbor(ix + 1, iy, iz + 1, 1)
          stitched = emitSnapQuad(meshBuffer, slot, sRight, sFwd, sDiag, sliceEnabled, sliceCeilingY)
        } else if (ax >= ay && ax >= az) {
          val sUp = findSnapNeighbor(ix, iy + 1, iz, 0)
          val sFwd = findSnapNeighbor(ix, iy, iz + 1, 0)
          val sDiag = findSnapNeighbor(ix, iy + 1, iz + 1, 0)
          stitched = emitSnapQuad(meshBuffer, slot, sUp, sFwd, sDiag, sliceEnabled, sliceCeilingY)
        } else {
          val sRight = findSnapNeighbor(ix + 1, iy, iz, 2)
          val sUp = findSnapNeighbor(ix, iy + 1, iz, 2)
          val sDiag = findSnapNeighbor(ix + 1, iy + 1, iz, 2)
          stitched = emitSnapQuad(meshBuffer, slot, sRight, sUp, sDiag, sliceEnabled, sliceCeilingY)
        }
      }

      if (!stitched) {
        emitSnapSurfel(meshBuffer, b0, halfSurfel)
      }
    }

    val meshVerts = meshBuffer.position() / MESH_FLOATS_PER_VERTEX
    meshBuffer.flip()
    pointBuffer.flip()
    surfaceTriangleCount = meshVerts / 3
    return meshVerts to ptCount
  }

  private fun findSnapNeighbor(ix: Int, iy: Int, iz: Int, axisSearch: Int): Int {
    for (delta in 0..2) {
      val off = when (delta) {
        0 -> 0
        1 -> 1
        else -> -1
      }
      val kx = if (axisSearch == 0) ix + off else ix
      val ky = if (axisSearch == 1) iy + off else iy
      val kz = if (axisSearch == 2) iz + off else iz
      val slot = snapLookup.getOrDefault(packVoxelKey(kx, ky, kz), -1)
      if (slot >= 0) return slot
    }
    return -1
  }

  private fun emitSnapQuad(
    buf: FloatBuffer,
    s00: Int,
    s10: Int,
    s01: Int,
    s11: Int,
    sliceEnabled: Boolean,
    sliceCeilingY: Float
  ): Boolean {
    var emitted = false
    val maxEdgeSq = 0.19f * 0.19f
    if (s10 >= 0 && s01 >= 0 && buf.remaining() >= 3 * MESH_FLOATS_PER_VERTEX) {
      if (withinSnapEdge(s00, s10, s01, maxEdgeSq, sliceEnabled, sliceCeilingY)) {
        putSnapVertex(buf, s00)
        putSnapVertex(buf, s10)
        putSnapVertex(buf, s01)
        emitted = true
      }
    }
    if (s10 >= 0 && s01 >= 0 && s11 >= 0 && buf.remaining() >= 3 * MESH_FLOATS_PER_VERTEX) {
      if (withinSnapEdge(s10, s11, s01, maxEdgeSq, sliceEnabled, sliceCeilingY)) {
        putSnapVertex(buf, s10)
        putSnapVertex(buf, s11)
        putSnapVertex(buf, s01)
        emitted = true
      }
    }
    return emitted
  }

  private fun withinSnapEdge(a: Int, b: Int, c: Int, maxSq: Float, sliceEnabled: Boolean, sliceY: Float): Boolean {
    val ba = a * 9
    val bb = b * 9
    val bc = c * 9
    if (sliceEnabled && (snapData[bb + 1] > sliceY || snapData[bc + 1] > sliceY)) return false
    return snapDistSq(ba, bb) <= maxSq && snapDistSq(ba, bc) <= maxSq && snapDistSq(bb, bc) <= maxSq
  }

  private fun snapDistSq(b1: Int, b2: Int): Float {
    val dx = snapData[b1] - snapData[b2]
    val dy = snapData[b1 + 1] - snapData[b2 + 1]
    val dz = snapData[b1 + 2] - snapData[b2 + 2]
    return dx * dx + dy * dy + dz * dz
  }

  private fun putSnapVertex(buf: FloatBuffer, slot: Int) {
    val b = slot * 9
    buf.put(snapData[b]).put(snapData[b + 1]).put(snapData[b + 2])
    buf.put(snapData[b + 6]).put(snapData[b + 7]).put(snapData[b + 8])
    buf.put(snapData[b + 3]).put(snapData[b + 4]).put(snapData[b + 5])
  }

  private fun emitSnapSurfel(buf: FloatBuffer, base: Int, halfSize: Float) {
    if (buf.remaining() < 6 * MESH_FLOATS_PER_VERTEX) return
    val px = snapData[base]
    val py = snapData[base + 1]
    val pz = snapData[base + 2]
    val r = snapData[base + 3]
    val g = snapData[base + 4]
    val b = snapData[base + 5]
    val nx = snapData[base + 6]
    val ny = snapData[base + 7]
    val nz = snapData[base + 8]

    val upX = if (abs(ny) < 0.9f) 0f else 1f
    val upY = if (abs(ny) < 0.9f) 1f else 0f
    var tx = upY * nz
    var ty = -upX * nz
    var tz = upX * ny - upY * nx
    val tLen = sqrt(tx * tx + ty * ty + tz * tz).coerceAtLeast(1e-4f)
    tx = (tx / tLen) * halfSize
    ty = (ty / tLen) * halfSize
    tz = (tz / tLen) * halfSize

    val bx = (ny * tz - nz * ty)
    val by = (nz * tx - nx * tz)
    val bz = (nx * ty - ny * tx)

    fun putCorner(sx: Float, sy: Float, sz: Float) {
      buf.put(sx).put(sy).put(sz).put(nx).put(ny).put(nz).put(r).put(g).put(b)
    }

    val c0x = px - tx - bx; val c0y = py - ty - by; val c0z = pz - tz - bz
    val c1x = px + tx - bx; val c1y = py + ty - by; val c1z = pz + tz - bz
    val c2x = px + tx + bx; val c2y = py + ty + by; val c2z = pz + tz + bz
    val c3x = px - tx + bx; val c3y = py - ty + by; val c3z = pz - tz + bz

    putCorner(c0x, c0y, c0z); putCorner(c1x, c1y, c1z); putCorner(c2x, c2y, c2z)
    putCorner(c0x, c0y, c0z); putCorner(c2x, c2y, c2z); putCorner(c3x, c3y, c3z)
  }

  /**
   * Builds lightweight GPU VBO data for either RAW_READINGS or single-slab IMPUTED_HEATMAP (capped at 2,400 cells).
   */
  fun buildSensorBuffers(
    layer: SensorLayer,
    fieldMode: SensorFieldMode,
    selectedWifiBssid: String?,
    sliceEnabled: Boolean,
    sliceCeilingY: Float,
    pointBuffer: FloatBuffer,
    vectorLineBuffer: FloatBuffer
  ): Pair<Int, Int> {
    val rgbTmp = FloatArray(3)
    val anchors = ArrayList<SensorVoxel>()
    val basePress: Float

    synchronized(lock) {
      basePress = if (baselinePressureHpa.isFinite()) baselinePressureHpa else 1013.25f
      for (v in sensorVoxels.values) {
        if (sliceEnabled && v.y > sliceCeilingY) continue
        if (v.readChannel(layer, selectedWifiBssid).isFinite()) {
          anchors.add(v)
        }
      }
    }

    pointBuffer.clear()
    vectorLineBuffer.clear()
    if (anchors.isEmpty()) {
      pointBuffer.flip()
      vectorLineBuffer.flip()
      return 0 to 0
    }

    var ptCount = 0
    var vecVertices = 0

    if (layer == SensorLayer.EMF) {
      for (voxel in anchors) {
        if (vectorLineBuffer.remaining() < 12) break
        val t = layer.normalize(voxel.emfMagnitudeUt, basePress)
        ScientificColorMap.turboRgb(t, rgbTmp, 0)
        val mag = sqrt(voxel.emfWx * voxel.emfWx + voxel.emfWy * voxel.emfWy + voxel.emfWz * voxel.emfWz)
        if (mag > 1e-3f) {
          val arrowLen = 0.09f + 0.15f * t
          val nx = (voxel.emfWx / mag) * arrowLen
          val ny = (voxel.emfWy / mag) * arrowLen
          val nz = (voxel.emfWz / mag) * arrowLen
          vectorLineBuffer.put(voxel.x).put(voxel.y).put(voxel.z)
            .put(rgbTmp[0]).put(rgbTmp[1]).put(rgbTmp[2])
          vectorLineBuffer.put(voxel.x + nx).put(voxel.y + ny).put(voxel.z + nz)
            .put((rgbTmp[0] * 0.5f + 0.5f).coerceAtMost(1f))
            .put((rgbTmp[1] * 0.5f + 0.5f).coerceAtMost(1f))
            .put((rgbTmp[2] * 0.5f + 0.5f).coerceAtMost(1f))
          vecVertices += 2
        }
      }
    }

    if (fieldMode == SensorFieldMode.RAW_READINGS) {
      for (voxel in anchors) {
        if (pointBuffer.remaining() < SENSOR_FLOATS_PER_VERTEX) break
        val raw = voxel.readChannel(layer, selectedWifiBssid)
        val t = layer.normalize(raw, basePress)
        ScientificColorMap.turboRgb(t, rgbTmp, 0)
        val alpha = 0.58f + 0.34f * (voxel.samples.coerceAtMost(8) / 8f)
        pointBuffer.put(voxel.x).put(voxel.y).put(voxel.z)
          .put(rgbTmp[0]).put(rgbTmp[1]).put(rgbTmp[2]).put(alpha)
        ptCount++
      }
    } else {
      // Single-slab 0.38m grid (~1.9m radius, max 2,400 cells -> minimal overdraw, silky 30 FPS!)
      val cell = IMPUTED_GRID_METERS
      val invCell = 1f / cell
      val radiusCells = 5
      val maxRadiusSq = (radiusCells * cell) * (radiusCells * cell)

      val candidateCells = LinkedHashSet<Long>(min(anchors.size * 16, MAX_IMPUTED_POINTS))
      val step = (anchors.size / 220).coerceAtLeast(1)
      var idx = 0
      while (idx < anchors.size && candidateCells.size < MAX_IMPUTED_POINTS) {
        val a = anchors[idx]
        val cix = floor(a.x * invCell).toInt()
        val ciy = floor(a.y * invCell).toInt()
        val ciz = floor(a.z * invCell).toInt()
        for (dx in -radiusCells..radiusCells) {
          for (dz in -radiusCells..radiusCells) {
            if (dx * dx + dz * dz <= radiusCells * radiusCells && candidateCells.size < MAX_IMPUTED_POINTS) {
              candidateCells.add(packVoxelKey(cix + dx, ciy, ciz + dz))
            }
          }
        }
        idx += step
      }

      val bucketInv = 1f / 1.5f
      val buckets = HashMap<Long, MutableList<Pair<FloatArray, Float>>>(128)
      for (a in anchors) {
        val v = a.readChannel(layer, selectedWifiBssid)
        if (!v.isFinite()) continue
        val bx = floor(a.x * bucketInv).toInt()
        val by = floor(a.y * bucketInv).toInt()
        val bz = floor(a.z * bucketInv).toInt()
        buckets.getOrPut(packVoxelKey(bx, by, bz)) { ArrayList(8) }.add(floatArrayOf(a.x, a.y, a.z) to v)
      }

      for (cellKey in candidateCells) {
        if (pointBuffer.remaining() < SENSOR_FLOATS_PER_VERTEX) break
        val ix = (((cellKey ushr 42) and 0x1FFFFFL) - 1_048_576L).toInt()
        val iy = (((cellKey ushr 21) and 0x1FFFFFL) - 1_048_576L).toInt()
        val iz = ((cellKey and 0x1FFFFFL) - 1_048_576L).toInt()

        val qx = (ix + 0.5f) * cell
        val qy = (iy + 0.5f) * cell
        val qz = (iz + 0.5f) * cell
        if (sliceEnabled && qy > sliceCeilingY) continue

        val bx = floor(qx * bucketInv).toInt()
        val by = floor(qy * bucketInv).toInt()
        val bz = floor(qz * bucketInv).toInt()

        var weightSum = 0f
        var weightedVal = 0f
        var minDistSq = Float.POSITIVE_INFINITY

        for (dbx in -1..1) {
          for (dby in -1..1) {
            for (dbz in -1..1) {
              val list = buckets[packVoxelKey(bx + dbx, by + dby, bz + dbz)] ?: continue
              for ((pos, value) in list) {
                val dx = qx - pos[0]
                val dy = (qy - pos[1]) * 1.3f
                val dz = qz - pos[2]
                val d2 = dx * dx + dy * dy + dz * dz
                if (d2 <= maxRadiusSq) {
                  if (d2 < minDistSq) minDistSq = d2
                  val w = exp(-d2 * 0.95f) / (d2 + 0.04f)
                  weightSum += w
                  weightedVal += w * value
                }
              }
            }
          }
        }

        if (weightSum > 0f && minDistSq <= maxRadiusSq) {
          val imputedVal = weightedVal / weightSum
          val t = layer.normalize(imputedVal, basePress)
          ScientificColorMap.turboRgb(t, rgbTmp, 0)
          val prox = (1f - sqrt(minDistSq / maxRadiusSq)).coerceIn(0.22f, 1f)
          val alpha = 0.28f + 0.44f * prox
          pointBuffer.put(qx).put(qy).put(qz)
            .put(rgbTmp[0]).put(rgbTmp[1]).put(rgbTmp[2]).put(alpha)
          ptCount++
        }
      }
    }

    pointBuffer.flip()
    vectorLineBuffer.flip()
    return ptCount to vecVertices
  }

  fun copyTrajectoryBuffer(buffer: FloatBuffer): Int {
    synchronized(lock) {
      buffer.clear()
      buffer.put(trajectoryData, 0, trajectoryCount * 3)
      buffer.flip()
      return trajectoryCount
    }
  }

  fun writeBinarySnapshot(out: DataOutputStream) {
    synchronized(lock) {
      out.writeFloat(if (baselinePressureHpa.isFinite()) baselinePressureHpa else Float.NaN)

      var solidTotal = 0
      for (s in 0 until highWaterSlots) {
        if (structureOccupancy[s] >= SOLID_OCCUPANCY_THRESHOLD) solidTotal++
      }
      out.writeInt(solidTotal)
      for (s in 0 until highWaterSlots) {
        val occ = structureOccupancy[s].toInt()
        if (occ < SOLID_OCCUPANCY_THRESHOLD) continue
        val b = s * 9
        out.writeInt(structureIx[s])
        out.writeInt(structureIy[s])
        out.writeInt(structureIz[s])
        out.writeByte(occ)
        for (k in 0 until 9) out.writeFloat(structureData[b + k])
      }

      out.writeInt(sensorVoxels.size)
      for (v in sensorVoxels.values) {
        out.writeInt(v.ix)
        out.writeInt(v.iy)
        out.writeInt(v.iz)
        out.writeInt(v.samples)
        out.writeFloat(v.x)
        out.writeFloat(v.y)
        out.writeFloat(v.z)
        out.writeFloat(v.wifiRssiDbm)
        out.writeFloat(v.bleRssiDbm)
        out.writeFloat(v.emfMagnitudeUt)
        out.writeFloat(v.emfWx)
        out.writeFloat(v.emfWy)
        out.writeFloat(v.emfWz)
        out.writeFloat(v.lux)
        out.writeFloat(v.pressureHpa)
        out.writeFloat(v.gnssCn0DbHz)
      }

      out.writeInt(trajectoryCount)
      for (i in 0 until trajectoryCount * 3) {
        out.writeFloat(trajectoryData[i])
      }
    }
  }

  fun readBinarySnapshot(inp: DataInputStream) {
    synchronized(lock) {
      clear()
      baselinePressureHpa = inp.readFloat()

      val solidTotal = inp.readInt().coerceIn(0, MAX_STRUCTURE_SLOTS)
      for (i in 0 until solidTotal) {
        val ix = inp.readInt()
        val iy = inp.readInt()
        val iz = inp.readInt()
        val occ = inp.readByte().toInt().coerceIn(SOLID_OCCUPANCY_THRESHOLD, MAX_OCCUPANCY)
        val slot = allocateSlotLocked()
        val key = packVoxelKey(ix, iy, iz)
        structureKeysBySlot[slot] = key
        structureIndexByKey.put(key, slot)
        structureIx[slot] = ix
        structureIy[slot] = iy
        structureIz[slot] = iz
        structureOccupancy[slot] = occ.toByte()
        val b = slot * 9
        for (k in 0 until 9) {
          structureData[b + k] = inp.readFloat()
        }
        activeSolidCount++
      }

      val voxCount = inp.readInt().coerceIn(0, MAX_SENSOR_VOXELS)
      for (i in 0 until voxCount) {
        val ix = inp.readInt()
        val iy = inp.readInt()
        val iz = inp.readInt()
        val samples = inp.readInt()
        val vx = inp.readFloat()
        val vy = inp.readFloat()
        val vz = inp.readFloat()
        val v = SensorVoxel(ix, iy, iz, vx, vy, vz)
        v.samples = samples
        v.wifiRssiDbm = inp.readFloat()
        v.bleRssiDbm = inp.readFloat()
        v.emfMagnitudeUt = inp.readFloat()
        v.emfWx = inp.readFloat()
        v.emfWy = inp.readFloat()
        v.emfWz = inp.readFloat()
        v.lux = inp.readFloat()
        v.pressureHpa = inp.readFloat()
        v.gnssCn0DbHz = inp.readFloat()
        val key = packVoxelKey(ix, iy, iz)
        sensorVoxels[key] = v
        sensorSpatialIndex.put(key, sensorSlotList.size)
        sensorSlotList.add(v)
      }

      val trajTotal = inp.readInt().coerceIn(0, MAX_TRAJECTORY_POINTS)
      trajectoryCount = trajTotal
      for (i in 0 until trajTotal * 3) {
        trajectoryData[i] = inp.readFloat()
      }

      structureGeneration++
      sensorGeneration++
      trajectoryGeneration++
    }
  }

  fun exportPlyBundle(exportDir: File, timestampTag: String): List<File> {
    exportDir.mkdirs()
    val structFile = File(exportDir, "tricorder_${timestampTag}_structure.ply")
    val fieldFile = File(exportDir, "tricorder_${timestampTag}_sensors.ply")

    synchronized(lock) {
      var solidTotal = 0
      for (s in 0 until highWaterSlots) {
        if (structureOccupancy[s] >= SOLID_OCCUPANCY_THRESHOLD) solidTotal++
      }

      BufferedWriter(FileWriter(structFile)).use { out ->
        out.write("ply\n")
        out.write("format ascii 1.0\n")
        out.write("comment Generated by Tricorder Android\n")
        out.write("element vertex $solidTotal\n")
        out.write("property float x\n")
        out.write("property float y\n")
        out.write("property float z\n")
        out.write("property float nx\n")
        out.write("property float ny\n")
        out.write("property float nz\n")
        out.write("property uchar red\n")
        out.write("property uchar green\n")
        out.write("property uchar blue\n")
        out.write("end_header\n")
        for (s in 0 until highWaterSlots) {
          if (structureOccupancy[s] < SOLID_OCCUPANCY_THRESHOLD) continue
          val b = s * 9
          val r = (structureData[b + 3] * 255f).toInt().coerceIn(0, 255)
          val g = (structureData[b + 4] * 255f).toInt().coerceIn(0, 255)
          val bl = (structureData[b + 5] * 255f).toInt().coerceIn(0, 255)
          out.write(
            String.format(
              Locale.US,
              "%.4f %.4f %.4f %.4f %.4f %.4f %d %d %d\n",
              structureData[b],
              structureData[b + 1],
              structureData[b + 2],
              structureData[b + 6],
              structureData[b + 7],
              structureData[b + 8],
              r,
              g,
              bl
            )
          )
        }
      }

      val voxelsSnapshot = sensorVoxels.values.toList()
      BufferedWriter(FileWriter(fieldFile)).use { out ->
        out.write("ply\n")
        out.write("format ascii 1.0\n")
        out.write("comment Generated by Tricorder Android\n")
        out.write("element vertex ${voxelsSnapshot.size}\n")
        out.write("property float x\n")
        out.write("property float y\n")
        out.write("property float z\n")
        out.write("property float wifi_dbm\n")
        out.write("property float ble_dbm\n")
        out.write("property float emf_ut\n")
        out.write("property float emf_bx\n")
        out.write("property float emf_by\n")
        out.write("property float emf_bz\n")
        out.write("property float lux\n")
        out.write("property float pressure_hpa\n")
        out.write("property float gnss_cn0\n")
        out.write("property int samples\n")
        out.write("end_header\n")
        fun clean(v: Float): Float = if (v.isFinite()) v else -999f
        for (v in voxelsSnapshot) {
          out.write(
            String.format(
              Locale.US,
              "%.4f %.4f %.4f %.2f %.2f %.2f %.2f %.2f %.2f %.2f %.3f %.2f %d\n",
              v.x,
              v.y,
              v.z,
              clean(v.wifiRssiDbm),
              clean(v.bleRssiDbm),
              clean(v.emfMagnitudeUt),
              v.emfWx,
              v.emfWy,
              v.emfWz,
              clean(v.lux),
              clean(v.pressureHpa),
              clean(v.gnssCn0DbHz),
              v.samples
            )
          )
        }
      }
    }
    return listOf(structFile, fieldFile)
  }
}

fun allocateDirectFloatBuffer(floatCount: Int): FloatBuffer =
  ByteBuffer.allocateDirect(floatCount * 4)
    .order(ByteOrder.nativeOrder())
    .asFloatBuffer()
