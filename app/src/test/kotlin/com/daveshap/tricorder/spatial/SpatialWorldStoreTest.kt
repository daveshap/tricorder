package com.daveshap.tricorder.spatial

import com.daveshap.tricorder.ar.DepthPointExtractor
import com.daveshap.tricorder.ar.ParticleFilterRelocalizer
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.ScientificColorMap
import com.daveshap.tricorder.model.SensorFieldMode
import com.daveshap.tricorder.model.SensorLayer
import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.io.DataInputStream
import java.io.DataOutputStream
import kotlin.math.cos
import kotlin.math.sin
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SpatialWorldStoreTest {

  @Test
  fun `primitive long int map handles inserts updates and removals without boxing`() {
    val map = PrimitiveLongIntMap(16)
    for (i in 0 until 200) {
      map.put(i.toLong() * 1337L, i)
    }
    assertEquals(200, map.size)
    assertEquals(42, map.getOrDefault(42L * 1337L, -1))
    assertTrue(map.remove(42L * 1337L))
    assertEquals(-1, map.getOrDefault(42L * 1337L, -1))
    assertEquals(199, map.size)
  }

  @Test
  fun `lock free surface mesher builds solid triangles and point buffer`() {
    val store = SpatialWorldStore()
    val pt = floatArrayOf(0.50f, 0.20f, -1.50f, 0.8f, 0.4f, 0.2f, 0f, 0f, 1f)
    store.addStructurePoints(pt, 1)
    store.addStructurePoints(pt, 1)
    assertEquals(1, store.getStructureCount())

    val meshBuf = allocateDirectFloatBuffer(256)
    val ptBuf = allocateDirectFloatBuffer(64)
    val (meshVerts, ptCount) = store.buildStructureAndMeshLockFree(
      meshBuffer = meshBuf,
      pointBuffer = ptBuf,
      sliceEnabled = false,
      sliceCeilingY = 3f,
      lodStride = 1
    )
    assertEquals(6, meshVerts)
    assertEquals(1, ptCount)
  }

  @Test
  fun `projective ray carving decays transient moving obstacle`() {
    val store = SpatialWorldStore()
    val dogPt = floatArrayOf(0f, 0f, -1.2f, 0.6f, 0.5f, 0.4f, 0f, 0f, 1f)
    store.addStructurePoints(dogPt, 1)
    store.addStructurePoints(dogPt, 1)
    assertEquals(1, store.getStructureCount())

    val gridW = DepthPointExtractor.CARVE_GRID_W
    val gridH = DepthPointExtractor.CARVE_GRID_H
    val depthGrid = FloatArray(gridW * gridH) { 3.0f }
    val identity = floatArrayOf(
      1f, 0f, 0f, 0f,
      0f, 1f, 0f, 0f,
      0f, 0f, 1f, 0f,
      0f, 0f, 0f, 1f
    )
    store.carveDynamicObstacles(depthGrid, gridW, gridH, identity, 0.8f, 0.8f, 0.5f, 0.5f)
    store.carveDynamicObstacles(depthGrid, gridW, gridH, identity, 0.8f, 0.8f, 0.5f, 0.5f)
    assertEquals(0, store.getStructureCount())
  }

  @Test
  fun `particle filter relocalizer converges onto L-shaped room corner`() {
    val store = SpatialWorldStore()
    // Build an L-shaped corner wall in the saved map + trajectory seed near (1.0, 0.0, 1.0)
    val wallPoints = ArrayList<Float>()
    for (i in 0 until 20) {
      val step = i * 0.08f
      // Wall 1 along X at Z = -1.0
      wallPoints.addAll(listOf(step, 0f, -1.0f, 1f, 1f, 1f, 0f, 0f, 1f))
      // Wall 2 along Z at X = -0.5
      wallPoints.addAll(listOf(-0.5f, 0f, -1.0f + step, 1f, 1f, 1f, 1f, 0f, 0f))
    }
    val wallArr = wallPoints.toFloatArray()
    val count = wallArr.size / 9
    store.addStructurePoints(wallArr, count)
    store.addStructurePoints(wallArr, count)

    val snap = LiveSensorSnapshot(wifiRssiDbm = -48f, emfMagnitudeUt = 55f)
    store.recordSensorPoseSample(0.2f, 0f, 0.2f, 0f, 0f, 55f, snap)

    // Simulate new ARCore session started with offset: live origin is at (0.2, 0, 0.2) rotated by +0.4 rad!
    val trueYaw = 0.4f
    val trueTx = 0.2f
    val trueTz = 0.2f
    val c = cos(-trueYaw)
    val s = sin(-trueYaw)

    // Inverse-transform the saved L-wall into the new live session's frame
    val liveBatch = FloatArray(count * 9)
    for (i in 0 until count) {
      val b = i * 9
      val mx = wallArr[b] - trueTx
      val my = wallArr[b + 1]
      val mz = wallArr[b + 2] - trueTz
      liveBatch[b] = c * mx + s * mz
      liveBatch[b + 1] = my
      liveBatch[b + 2] = -s * mx + c * mz
    }

    val mcl = ParticleFilterRelocalizer()
    mcl.startRelocalization(store, 0f, 0f, 0f)

    var converged = false
    for (step in 0 until 25) {
      if (mcl.stepUpdate(store, 0f, 0f, 0f, liveBatch, count, snap)) {
        converged = true
        break
      }
    }
    assertTrue("Particle filter should converge onto saved L-corner", converged)
  }

  @Test
  fun `imputed single slab heatmap stays compact and bounded`() {
    val store = SpatialWorldStore()
    store.recordSensorPoseSample(0f, 0f, -1f, 0f, 0f, 40f, LiveSensorSnapshot(wifiRssiDbm = -55f))
    val ptBuf = allocateDirectFloatBuffer(4096 * SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX)
    val vecBuf = allocateDirectFloatBuffer(64)
    val (imputedPts, _) = store.buildSensorBuffers(
      layer = SensorLayer.WIFI,
      fieldMode = SensorFieldMode.IMPUTED_HEATMAP,
      selectedWifiBssid = null,
      sliceEnabled = false,
      sliceCeilingY = 3f,
      pointBuffer = ptBuf,
      vectorLineBuffer = vecBuf
    )
    assertTrue(imputedPts in 10..SpatialWorldStore.MAX_IMPUTED_POINTS)

    val baos = ByteArrayOutputStream()
    DataOutputStream(baos).use { store.writeBinarySnapshot(it) }
    val restored = SpatialWorldStore()
    DataInputStream(ByteArrayInputStream(baos.toByteArray())).use { restored.readBinarySnapshot(it) }
    assertEquals(1, restored.getSensorVoxelCount())

    val rgb = FloatArray(3)
    ScientificColorMap.turboRgb(0.7f, rgb, 0)
    assertTrue(rgb[0] in 0f..1f)
  }

  @Test
  fun `scan compiler generates 3D gaussian surface splats and channel hotspot stats`() {
    val store = SpatialWorldStore()
    val pts = floatArrayOf(
      0.00f, 0.0f, -1.5f, 0.7f, 0.6f, 0.5f, 0f, 0f, 1f,
      0.08f, 0.0f, -1.5f, 0.7f, 0.6f, 0.5f, 0f, 0f, 1f,
      0.00f, 0.08f, -1.5f, 0.7f, 0.6f, 0.5f, 0f, 0f, 1f
    )
    store.addStructurePoints(pts, 3)
    store.addStructurePoints(pts, 3)

    store.recordSensorPoseSample(-1f, 0f, -1f, 0f, 0f, 30f, LiveSensorSnapshot(wifiRssiDbm = -78f))
    store.recordSensorPoseSample(1f, 0f, -1f, 0f, 0f, 80f, LiveSensorSnapshot(wifiRssiDbm = -41f))

    val splatBuf = allocateDirectFloatBuffer(256 * ScanCompiler.SPLAT_FLOATS_PER_VERTEX)
    val compiled = ScanCompiler.compileIntoBuffer(store, splatBuf)

    assertEquals(3, compiled.report.splatCount)
    assertEquals(18, compiled.splatVertexCount)
    val wifiStats = compiled.report.channelStats[SensorLayer.WIFI]!!
    assertEquals(-78f, wifiStats.minVal, 0.1f)
    assertEquals(-41f, wifiStats.maxVal, 0.1f)
  }
}
