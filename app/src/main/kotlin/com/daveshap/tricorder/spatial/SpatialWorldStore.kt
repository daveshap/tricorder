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
 * Thread-safe sparse 3D world & field reconstruction store with:
 * 1) Probabilistic Log-Odds 6cm Structural Voxels + Projective Free-Space Ray Carving (erases moving dogs/bystanders!)
 * 2) Stitched 3D Solid Surface Mesh + Oriented Frontier Surfels (Lambertian shaded solid rooms & furniture!)
 * 3) Raw Trajectory Sensor Voxels (20cm) + Imputed Room-Wide Continuous Heatmap (Shepard-Gaussian IDW interpolation!)
 * 4) Binary serialization for instant privacy-first local Save/Load + PLY export
 */
class SpatialWorldStore {

  companion object {
    const val STRUCTURE_VOXEL_METERS = 0.06f
    const val SENSOR_VOXEL_METERS = 0.22f
    const val IMPUTED_GRID_METERS = 0.28f

    const val MAX_STRUCTURE_SLOTS = 140_000
    const val MAX_SENSOR_VOXELS = 25_000
    const val MAX_IMPUTED_POINTS = 32_000
    const val MAX_TRAJECTORY_POINTS = 12_000

    // Up to 150,000 shaded 3D triangles = 450,000 vertices * 9 floats (x,y,z, nx,ny,nz, r,g,b)
    const val MESH_FLOATS_PER_VERTEX = 9
    const val MAX_MESH_TRIANGLES = 150_000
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

  // Structural 6cm voxel table (9 floats/slot: x,y,z, r,g,b, nx,ny,nz) + occupancy score
  private val structureIndexByKey = HashMap<Long, Int>(65_536)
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

  @Volatile var structureDirty = false
    private set
  @Volatile var meshNeedsRebuild = false
    private set
  @Volatile var surfaceTriangleCount = 0
    private set

  // Sensor 22cm volumetric map
  private val sensorVoxels = LinkedHashMap<Long, SensorVoxel>(4_096)
  @Volatile var sensorDirty = false
    private set

  // Trajectory ribbon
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
    if (activeSolidCount == 0 && sensorVoxels.isEmpty()) {
      return floatArrayOf(0f, 0f, 0f)
    }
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
      structureDirty = true
      meshNeedsRebuild = true
      surfaceTriangleCount = 0

      sensorVoxels.clear()
      sensorDirty = true

      trajectoryCount = 0
      lastTrajX = Float.NaN
      lastTrajY = Float.NaN
      lastTrajZ = Float.NaN
      baselinePressureHpa = Float.NaN
    }
  }

  /**
   * Inserts dense 3D points with normals [wx, wy, wz, r, g, b, nx, ny, nz] and updates log-odds occupancy.
   */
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

        val existingSlot = structureIndexByKey[key]
        if (existingSlot != null) {
          val base = existingSlot * 9
          structureData[base] = structureData[base] * 0.72f + wx * 0.28f
          structureData[base + 1] = structureData[base + 1] * 0.72f + wy * 0.28f
          structureData[base + 2] = structureData[base + 2] * 0.72f + wz * 0.28f
          structureData[base + 3] = structureData[base + 3] * 0.75f + r * 0.25f
          structureData[base + 4] = structureData[base + 4] * 0.75f + g * 0.25f
          structureData[base + 5] = structureData[base + 5] * 0.75f + b * 0.25f

          var snx = structureData[base + 6] * 0.75f + nx * 0.25f
          var sny = structureData[base + 7] * 0.75f + ny * 0.25f
          var snz = structureData[base + 8] * 0.75f + nz * 0.25f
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
          structureIndexByKey[key] = slot
          structureIx[slot] = ix
          structureIy[slot] = iy
          structureIz[slot] = iz
          structureOccupancy[slot] = 2 // Needs one more corroborating frame (>= 3) to solidify!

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
      structureDirty = true
      meshNeedsRebuild = true
    }
  }

  /**
   * Projective Free-Space Ray Carving:
   * Checks a rolling slice of existing voxels against the current live depth map.
   * If the camera now clearly sees >= 22 cm PAST an existing voxel across a 3x3 depth neighborhood,
   * that voxel was a moving object (e.g. dog walking through frame) or fast-sweep ghost -> decays & vanishes!
   */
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
      val batchToCheck = min(highWaterSlots, 6_000)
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

        // Transform world point -> ARCore camera space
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

        // Check minimum valid depth in 3x3 neighborhood so object edges are never falsely eroded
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

        if (validSamples >= 7 && minMeasured > voxelDist + 0.22f) {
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
        structureDirty = true
        meshNeedsRebuild = true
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
    // Evict lowest-occupancy slot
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
      if (movedSq >= 0.06f * 0.06f && trajectoryCount < MAX_TRAJECTORY_POINTS) {
        val tBase = trajectoryCount * 3
        trajectoryData[tBase] = wx
        trajectoryData[tBase + 1] = wy
        trajectoryData[tBase + 2] = wz
        trajectoryCount++
        lastTrajX = wx
        lastTrajY = wy
        lastTrajZ = wz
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
      sensorDirty = true
    }
  }

  /**
   * Copies confirmed solid structural points [x, y, z, r, g, b] for DOTS mode & CV overlay.
   */
  fun syncStructurePointBuffer(
    buffer: FloatBuffer,
    sliceEnabled: Boolean,
    sliceCeilingY: Float
  ): Int {
    synchronized(lock) {
      buffer.clear()
      var written = 0
      for (slot in 0 until highWaterSlots) {
        if (structureOccupancy[slot] < SOLID_OCCUPANCY_THRESHOLD) continue
        val base = slot * 9
        val y = structureData[base + 1]
        if (sliceEnabled && y > sliceCeilingY) continue
        if (buffer.remaining() < 6) break
        buffer.put(structureData, base, 6)
        written++
      }
      buffer.flip()
      structureDirty = false
      return written
    }
  }

  /**
   * Builds imputed 3D solid surfaces (GL_TRIANGLES: [x,y,z, nx,ny,nz, r,g,b]):
   * - Stitches neighboring 6cm voxels along their dominant tangent plane (supporting +/-1 cell slopes)
   *   into continuous shaded surfaces across walls, floors, tables, and furniture.
   * - Fills isolated/frontier solid voxels with oriented 6.6cm 3D surfel quads so there are no gaps.
   * Returns total triangle vertex count (multiple of 3).
   */
  fun buildSolidSurfaceMesh(
    meshBuffer: FloatBuffer,
    sliceEnabled: Boolean,
    sliceCeilingY: Float
  ): Int {
    synchronized(lock) {
      meshBuffer.clear()
      var vertCount = 0
      val halfSurfel = STRUCTURE_VOXEL_METERS * 0.56f

      for (slot in 0 until highWaterSlots) {
        if (structureOccupancy[slot] < SOLID_OCCUPANCY_THRESHOLD) continue
        val b0 = slot * 9
        val y0 = structureData[b0 + 1]
        if (sliceEnabled && y0 > sliceCeilingY) continue
        if (meshBuffer.remaining() < 6 * MESH_FLOATS_PER_VERTEX) break

        val nx = structureData[b0 + 6]
        val ny = structureData[b0 + 7]
        val nz = structureData[b0 + 8]
        val ax = abs(nx)
        val ay = abs(ny)
        val az = abs(nz)

        val ix = structureIx[slot]
        val iy = structureIy[slot]
        val iz = structureIz[slot]

        var stitched = false
        if (ay >= ax && ay >= az) {
          // Horizontal-ish surface (floor, table, ceiling): stitch in XZ plane allowing +/-1 iy slope
          val sRight = findSolidNeighborLocked(ix + 1, iy, iz, axisSearch = 1)
          val sFwd = findSolidNeighborLocked(ix, iy, iz + 1, axisSearch = 1)
          val sDiag = findSolidNeighborLocked(ix + 1, iy, iz + 1, axisSearch = 1)
          stitched = emitQuadTrianglesIfCloseLocked(meshBuffer, slot, sRight, sFwd, sDiag, sliceEnabled, sliceCeilingY)
        } else if (ax >= ay && ax >= az) {
          // X-facing wall: stitch in YZ plane allowing +/-1 ix slope
          val sUp = findSolidNeighborLocked(ix, iy + 1, iz, axisSearch = 0)
          val sFwd = findSolidNeighborLocked(ix, iy, iz + 1, axisSearch = 0)
          val sDiag = findSolidNeighborLocked(ix, iy + 1, iz + 1, axisSearch = 0)
          stitched = emitQuadTrianglesIfCloseLocked(meshBuffer, slot, sUp, sFwd, sDiag, sliceEnabled, sliceCeilingY)
        } else {
          // Z-facing wall: stitch in XY plane allowing +/-1 iz slope
          val sRight = findSolidNeighborLocked(ix + 1, iy, iz, axisSearch = 2)
          val sUp = findSolidNeighborLocked(ix, iy + 1, iz, axisSearch = 2)
          val sDiag = findSolidNeighborLocked(ix + 1, iy + 1, iz, axisSearch = 2)
          stitched = emitQuadTrianglesIfCloseLocked(meshBuffer, slot, sRight, sUp, sDiag, sliceEnabled, sliceCeilingY)
        }

        if (stitched) {
          // Count how many vertices were just appended
          vertCount = meshBuffer.position() / MESH_FLOATS_PER_VERTEX
        } else {
          // Emit oriented 3D surfel quad perpendicular to (nx, ny, nz) so frontier surfaces look solid too!
          emitOrientedSurfelQuadLocked(meshBuffer, b0, halfSurfel)
          vertCount = meshBuffer.position() / MESH_FLOATS_PER_VERTEX
        }
      }

      meshBuffer.flip()
      meshNeedsRebuild = false
      surfaceTriangleCount = vertCount / 3
      return vertCount
    }
  }

  private fun findSolidNeighborLocked(ix: Int, iy: Int, iz: Int, axisSearch: Int): Int {
    for (delta in 0..2) {
      val off = when (delta) {
        0 -> 0
        1 -> 1
        else -> -1
      }
      val kx = if (axisSearch == 0) ix + off else ix
      val ky = if (axisSearch == 1) iy + off else iy
      val kz = if (axisSearch == 2) iz + off else iz
      val slot = structureIndexByKey[packVoxelKey(kx, ky, kz)]
      if (slot != null && structureOccupancy[slot] >= SOLID_OCCUPANCY_THRESHOLD) {
        return slot
      }
    }
    return -1
  }

  private fun emitQuadTrianglesIfCloseLocked(
    buf: FloatBuffer,
    s00: Int,
    s10: Int,
    s01: Int,
    s11: Int,
    sliceEnabled: Boolean,
    sliceCeilingY: Float
  ): Boolean {
    var emitted = false
    val maxEdgeSq = 0.145f * 0.145f
    if (s10 >= 0 && s01 >= 0 && buf.remaining() >= 3 * MESH_FLOATS_PER_VERTEX) {
      if (withinEdgeAndSliceLocked(s00, s10, s01, maxEdgeSq, sliceEnabled, sliceCeilingY)) {
        putMeshVertexLocked(buf, s00)
        putMeshVertexLocked(buf, s10)
        putMeshVertexLocked(buf, s01)
        emitted = true
      }
    }
    if (s10 >= 0 && s01 >= 0 && s11 >= 0 && buf.remaining() >= 3 * MESH_FLOATS_PER_VERTEX) {
      if (withinEdgeAndSliceLocked(s10, s11, s01, maxEdgeSq, sliceEnabled, sliceCeilingY)) {
        putMeshVertexLocked(buf, s10)
        putMeshVertexLocked(buf, s11)
        putMeshVertexLocked(buf, s01)
        emitted = true
      }
    }
    return emitted
  }

  private fun withinEdgeAndSliceLocked(
    a: Int,
    b: Int,
    c: Int,
    maxSq: Float,
    sliceEnabled: Boolean,
    sliceY: Float
  ): Boolean {
    val ba = a * 9
    val bb = b * 9
    val bc = c * 9
    if (sliceEnabled && (structureData[bb + 1] > sliceY || structureData[bc + 1] > sliceY)) return false
    val d1 = distSqLocked(ba, bb)
    val d2 = distSqLocked(ba, bc)
    val d3 = distSqLocked(bb, bc)
    return d1 <= maxSq && d2 <= maxSq && d3 <= maxSq
  }

  private fun distSqLocked(b1: Int, b2: Int): Float {
    val dx = structureData[b1] - structureData[b2]
    val dy = structureData[b1 + 1] - structureData[b2 + 1]
    val dz = structureData[b1 + 2] - structureData[b2 + 2]
    return dx * dx + dy * dy + dz * dz
  }

  private fun putMeshVertexLocked(buf: FloatBuffer, slot: Int) {
    val b = slot * 9
    // Position
    buf.put(structureData[b]).put(structureData[b + 1]).put(structureData[b + 2])
    // Normal
    buf.put(structureData[b + 6]).put(structureData[b + 7]).put(structureData[b + 8])
    // RGB
    buf.put(structureData[b + 3]).put(structureData[b + 4]).put(structureData[b + 5])
  }

  private fun emitOrientedSurfelQuadLocked(buf: FloatBuffer, base: Int, halfSize: Float) {
    if (buf.remaining() < 6 * MESH_FLOATS_PER_VERTEX) return
    val px = structureData[base]
    val py = structureData[base + 1]
    val pz = structureData[base + 2]
    val r = structureData[base + 3]
    val g = structureData[base + 4]
    val b = structureData[base + 5]
    val nx = structureData[base + 6]
    val ny = structureData[base + 7]
    val nz = structureData[base + 8]

    // Build orthonormal tangent basis (tx,ty,tz) x (bx,by,bz) perpendicular to normal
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

    putCorner(c0x, c0y, c0z)
    putCorner(c1x, c1y, c1z)
    putCorner(c2x, c2y, c2z)

    putCorner(c0x, c0y, c0z)
    putCorner(c2x, c2y, c2z)
    putCorner(c3x, c3y, c3z)
  }

  /**
   * Builds either:
   * - RAW_READINGS: exact measured 22cm trajectory voxels
   * - IMPUTED_HEATMAP: room-wide continuous 3D / slab field extrapolated up to 2.0m around measured paths
   *   via Shepard-Gaussian Inverse Distance Weighting (IDW)!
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
      sensorDirty = false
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

    // Always build 3D EMF vector needles at measured points when viewing EMF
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
        val alpha = 0.52f + 0.38f * (voxel.samples.coerceAtMost(8) / 8f)
        pointBuffer.put(voxel.x).put(voxel.y).put(voxel.z)
          .put(rgbTmp[0]).put(rgbTmp[1]).put(rgbTmp[2]).put(alpha)
        ptCount++
      }
    } else {
      // IMPUTED_HEATMAP: Extrapolate continuous volumetric heatmap across 2.0m neighborhood of walked space!
      val cell = IMPUTED_GRID_METERS
      val invCell = 1f / cell
      val radiusCells = 6 // 6 * 0.28m = 1.68m continuous spatial reach around every walked trajectory point
      val maxRadiusSq = (radiusCells * cell) * (radiusCells * cell)

      // Collect candidate 3D field cells around anchor trajectory (waist/sensor slab + vertical variation)
      val candidateCells = HashSet<Long>(anchors.size * 24)
      // Subsample anchors slightly if huge so imputation stays < 8ms
      val step = (anchors.size / 350).coerceAtLeast(1)
      var idx = 0
      while (idx < anchors.size && candidateCells.size < MAX_IMPUTED_POINTS) {
        val a = anchors[idx]
        val cix = floor(a.x * invCell).toInt()
        val ciy = floor(a.y * invCell).toInt()
        val ciz = floor(a.z * invCell).toInt()
        for (dy in -1..1) {
          for (dx in -radiusCells..radiusCells) {
            for (dz in -radiusCells..radiusCells) {
              if (dx * dx + dz * dz + dy * dy * 3 <= radiusCells * radiusCells) {
                candidateCells.add(packVoxelKey(cix + dx, ciy + dy, ciz + dz))
              }
            }
          }
        }
        idx += step
      }

      // Bucket anchors into 1.2m coarse spatial hash cells for O(1) local neighbor lookup!
      val bucketInv = 1f / 1.2f
      val buckets = HashMap<Long, MutableList<Pair<FloatArray, Float>>>(256)
      for (a in anchors) {
        val v = a.readChannel(layer, selectedWifiBssid)
        if (!v.isFinite()) continue
        val bx = floor(a.x * bucketInv).toInt()
        val by = floor(a.y * bucketInv).toInt()
        val bz = floor(a.z * bucketInv).toInt()
        val bKey = packVoxelKey(bx, by, bz)
        buckets.getOrPut(bKey) { ArrayList(8) }.add(floatArrayOf(a.x, a.y, a.z) to v)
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
                val dy = (qy - pos[1]) * 1.4f // Slight vertical anisotropy keeps floor planes crisp
                val dz = qz - pos[2]
                val d2 = dx * dx + dy * dy + dz * dz
                if (d2 <= maxRadiusSq) {
                  if (d2 < minDistSq) minDistSq = d2
                  // Shepard-Gaussian hybrid kernel: exact at d=0, smooth spatial rolloff
                  val w = exp(-d2 * 1.1f) / (d2 + 0.035f)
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
          // Higher confidence opacity near walked path, smooth fade toward unexplored frontier
          val prox = (1f - sqrt(minDistSq / maxRadiusSq)).coerceIn(0.18f, 1f)
          val alpha = 0.22f + 0.46f * prox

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

  /**
   * Privacy-first binary snapshot writer (strips SSIDs/BSSIDs automatically; stores only physical fields).
   */
  fun writeBinarySnapshot(out: DataOutputStream) {
    synchronized(lock) {
      out.writeFloat(if (baselinePressureHpa.isFinite()) baselinePressureHpa else Float.NaN)

      // 1. Confirmed solid structural voxels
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

      // 2. Anonymized scalar/vector sensor voxels (NO BSSID/MAC strings written!)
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

      // 3. Trajectory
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
        structureIndexByKey[key] = slot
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
        sensorVoxels[packVoxelKey(ix, iy, iz)] = v
      }

      val trajTotal = inp.readInt().coerceIn(0, MAX_TRAJECTORY_POINTS)
      trajectoryCount = trajTotal
      for (i in 0 until trajTotal * 3) {
        trajectoryData[i] = inp.readFloat()
      }

      structureDirty = true
      meshNeedsRebuild = true
      sensorDirty = true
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
        out.write("comment Generated by Tricorder Android (Normals + RGB)\n")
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
        out.write("comment Generated by Tricorder Android (Anonymized Multi-Sensor Field)\n")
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
