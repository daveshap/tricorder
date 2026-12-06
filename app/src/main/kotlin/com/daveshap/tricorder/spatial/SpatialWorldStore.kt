package com.daveshap.tricorder.spatial

import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.ScientificColorMap
import com.daveshap.tricorder.model.SensorLayer
import java.io.BufferedWriter
import java.io.File
import java.io.FileWriter
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import java.util.Locale
import kotlin.math.floor
import kotlin.math.sqrt

/**
 * Thread-safe sparse 3D spatial store holding:
 * 1) True-color 3D structural RGB voxels (5 cm grid, up to 150,000 voxels)
 * 2) Multi-modal 3D volumetric sensor field voxels (20 cm grid, up to 25,000 voxels)
 * 3) Device 3D walk trajectory ribbon
 */
class SpatialWorldStore {

  companion object {
    const val STRUCTURE_VOXEL_METERS = 0.05f
    const val SENSOR_VOXEL_METERS = 0.20f
    const val MAX_STRUCTURE_VOXELS = 150_000
    const val MAX_SENSOR_VOXELS = 25_000
    const val MAX_TRAJECTORY_POINTS = 10_000

    const val STRUCT_FLOATS_PER_VERTEX = 6 // x, y, z, r, g, b
    const val SENSOR_FLOATS_PER_VERTEX = 7 // x, y, z, r, g, b, confidenceAlpha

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
  }

  private val lock = Any()

  // Structural map: voxelKey -> slot index in structureArray
  private val structureIndexByKey = HashMap<Long, Int>(32_768)
  private val structureData = FloatArray(MAX_STRUCTURE_VOXELS * STRUCT_FLOATS_PER_VERTEX)
  private var structureCount = 0
  private var structureWriteCursor = 0
  private val structureKeysBySlot = LongArray(MAX_STRUCTURE_VOXELS) { Long.MIN_VALUE }
  @Volatile var structureDirty = false
    private set

  // Sensor volumetric map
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

  fun getStructureCount(): Int = synchronized(lock) { structureCount }
  fun getSensorVoxelCount(): Int = synchronized(lock) { sensorVoxels.size }

  fun clear() {
    synchronized(lock) {
      structureIndexByKey.clear()
      structureKeysBySlot.fill(Long.MIN_VALUE)
      structureCount = 0
      structureWriteCursor = 0
      structureDirty = true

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
   * Batch insert unprojected 3D world points [x, y, z, r, g, b] (length = count * 6).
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
        idx += 6

        if (!wx.isFinite() || !wy.isFinite() || !wz.isFinite()) continue

        val ix = floor(wx * inv).toInt()
        val iy = floor(wy * inv).toInt()
        val iz = floor(wz * inv).toInt()
        val key = packVoxelKey(ix, iy, iz)

        val existingSlot = structureIndexByKey[key]
        if (existingSlot != null) {
          val base = existingSlot * STRUCT_FLOATS_PER_VERTEX
          structureData[base] = structureData[base] * 0.7f + wx * 0.3f
          structureData[base + 1] = structureData[base + 1] * 0.7f + wy * 0.3f
          structureData[base + 2] = structureData[base + 2] * 0.7f + wz * 0.3f
          structureData[base + 3] = structureData[base + 3] * 0.7f + r * 0.3f
          structureData[base + 4] = structureData[base + 4] * 0.7f + g * 0.3f
          structureData[base + 5] = structureData[base + 5] * 0.7f + b * 0.3f
        } else {
          val slot = if (structureCount < MAX_STRUCTURE_VOXELS) {
            structureCount++
          } else {
            val victim = structureWriteCursor
            structureWriteCursor = (structureWriteCursor + 1) % MAX_STRUCTURE_VOXELS
            val oldKey = structureKeysBySlot[victim]
            if (oldKey != Long.MIN_VALUE) {
              structureIndexByKey.remove(oldKey)
            }
            victim
          }
          structureKeysBySlot[slot] = key
          structureIndexByKey[key] = slot
          val base = slot * STRUCT_FLOATS_PER_VERTEX
          structureData[base] = wx
          structureData[base + 1] = wy
          structureData[base + 2] = wz
          structureData[base + 3] = r
          structureData[base + 4] = g
          structureData[base + 5] = b
        }
      }
      structureDirty = true
    }
  }

  /**
   * Fuse instantaneous sensor snapshot at the phone's exact 3D world pose + world-rotated EMF vector.
   */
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
      // Update trajectory breadcrumb every >= 6 cm of motion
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
   * Copies structural vertex data into a reusable direct FloatBuffer if dirty.
   * Returns current active point count.
   */
  fun syncStructureBuffer(
    buffer: FloatBuffer,
    sliceEnabled: Boolean,
    sliceCeilingY: Float
  ): Int {
    synchronized(lock) {
      buffer.clear()
      var written = 0
      for (i in 0 until structureCount) {
        val base = i * STRUCT_FLOATS_PER_VERTEX
        val y = structureData[base + 1]
        if (sliceEnabled && y > sliceCeilingY) continue
        buffer.put(structureData, base, STRUCT_FLOATS_PER_VERTEX)
        written++
      }
      buffer.flip()
      structureDirty = false
      return written
    }
  }

  /**
   * Builds colored volumetric sensor vertices + optional 3D EMF flux vector line segments.
   * Returns Pair(sensorPointCount, vectorVertexCount).
   */
  fun buildSensorBuffers(
    layer: SensorLayer,
    selectedWifiBssid: String?,
    sliceEnabled: Boolean,
    sliceCeilingY: Float,
    pointBuffer: FloatBuffer,
    vectorLineBuffer: FloatBuffer
  ): Pair<Int, Int> {
    val rgbTmp = FloatArray(3)
    synchronized(lock) {
      pointBuffer.clear()
      vectorLineBuffer.clear()
      val basePress = if (baselinePressureHpa.isFinite()) baselinePressureHpa else 1013.25f

      var ptCount = 0
      var vecVertices = 0

      for (voxel in sensorVoxels.values) {
        if (sliceEnabled && voxel.y > sliceCeilingY) continue

        val rawValue = when (layer) {
          SensorLayer.WIFI -> {
            if (selectedWifiBssid != null) {
              voxel.wifiPerBssid[selectedWifiBssid] ?: Float.NaN
            } else {
              voxel.wifiRssiDbm
            }
          }
          SensorLayer.BLE -> voxel.bleRssiDbm
          SensorLayer.EMF -> voxel.emfMagnitudeUt
          SensorLayer.LUX -> voxel.lux
          SensorLayer.PRESSURE -> voxel.pressureHpa
          SensorLayer.GNSS -> voxel.gnssCn0DbHz
        }

        if (!rawValue.isFinite()) continue

        val t = layer.normalize(rawValue, basePress)
        ScientificColorMap.turboRgb(t, rgbTmp, 0)
        val confidenceAlpha = (0.45f + 0.40f * (voxel.samples.coerceAtMost(8) / 8f))

        pointBuffer.put(voxel.x)
        pointBuffer.put(voxel.y)
        pointBuffer.put(voxel.z)
        pointBuffer.put(rgbTmp[0])
        pointBuffer.put(rgbTmp[1])
        pointBuffer.put(rgbTmp[2])
        pointBuffer.put(confidenceAlpha)
        ptCount++

        if (layer == SensorLayer.EMF) {
          val mag = sqrt(
            voxel.emfWx * voxel.emfWx +
              voxel.emfWy * voxel.emfWy +
              voxel.emfWz * voxel.emfWz
          )
          if (mag > 1e-3f) {
            val arrowLen = (0.08f + 0.14f * t)
            val nx = (voxel.emfWx / mag) * arrowLen
            val ny = (voxel.emfWy / mag) * arrowLen
            val nz = (voxel.emfWz / mag) * arrowLen
            // Line start
            vectorLineBuffer.put(voxel.x)
            vectorLineBuffer.put(voxel.y)
            vectorLineBuffer.put(voxel.z)
            vectorLineBuffer.put(rgbTmp[0])
            vectorLineBuffer.put(rgbTmp[1])
            vectorLineBuffer.put(rgbTmp[2])
            // Line tip (brighter white-tinted tip to show polarity!)
            vectorLineBuffer.put(voxel.x + nx)
            vectorLineBuffer.put(voxel.y + ny)
            vectorLineBuffer.put(voxel.z + nz)
            vectorLineBuffer.put((rgbTmp[0] * 0.5f + 0.5f).coerceAtMost(1f))
            vectorLineBuffer.put((rgbTmp[1] * 0.5f + 0.5f).coerceAtMost(1f))
            vectorLineBuffer.put((rgbTmp[2] * 0.5f + 0.5f).coerceAtMost(1f))
            vecVertices += 2
          }
        }
      }

      pointBuffer.flip()
      vectorLineBuffer.flip()
      sensorDirty = false
      return ptCount to vecVertices
    }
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
   * Exports two standard scientific PLY point cloud files in [exportDir]:
   * 1) tricorder_structure_rgb.ply (5cm world RGB geometry)
   * 2) tricorder_sensor_field.ply (20cm volumetric sensor field with all scalar & vector channels)
   */
  fun exportPlyBundle(exportDir: File, timestampTag: String): List<File> {
    exportDir.mkdirs()
    val structFile = File(exportDir, "tricorder_${timestampTag}_structure.ply")
    val fieldFile = File(exportDir, "tricorder_${timestampTag}_sensors.ply")

    synchronized(lock) {
      BufferedWriter(FileWriter(structFile)).use { out ->
        out.write("ply\n")
        out.write("format ascii 1.0\n")
        out.write("comment Generated by Tricorder Android\n")
        out.write("element vertex $structureCount\n")
        out.write("property float x\n")
        out.write("property float y\n")
        out.write("property float z\n")
        out.write("property uchar red\n")
        out.write("property uchar green\n")
        out.write("property uchar blue\n")
        out.write("end_header\n")
        for (i in 0 until structureCount) {
          val b = i * STRUCT_FLOATS_PER_VERTEX
          val x = structureData[b]
          val y = structureData[b + 1]
          val z = structureData[b + 2]
          val r = (structureData[b + 3] * 255f).toInt().coerceIn(0, 255)
          val g = (structureData[b + 4] * 255f).toInt().coerceIn(0, 255)
          val bl = (structureData[b + 5] * 255f).toInt().coerceIn(0, 255)
          out.write(String.format(Locale.US, "%.4f %.4f %.4f %d %d %d\n", x, y, z, r, g, bl))
        }
      }

      val voxelsSnapshot = sensorVoxels.values.toList()
      BufferedWriter(FileWriter(fieldFile)).use { out ->
        out.write("ply\n")
        out.write("format ascii 1.0\n")
        out.write("comment Generated by Tricorder Android (Multi-Sensor Volumetric Field)\n")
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
