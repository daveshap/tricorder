package com.daveshap.tricorder.spatial

import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.ScientificColorMap
import com.daveshap.tricorder.model.SensorLayer
import java.nio.file.Files
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SpatialWorldStoreTest {

  @Test
  fun `voxel hashing merges nearby points in same 5cm cell`() {
    val store = SpatialWorldStore()
    val pts = floatArrayOf(
      1.01f, 0.51f, -2.01f, 1f, 0f, 0f,
      1.02f, 0.52f, -2.02f, 0f, 1f, 0f
    )
    store.addStructurePoints(pts, 2)
    assertEquals(1, store.getStructureCount())
  }

  @Test
  fun `sensor voxel fusion builds heatmap points and 3D EMF vectors`() {
    val store = SpatialWorldStore()
    val snap = LiveSensorSnapshot(
      wifiRssiDbm = -52f,
      wifiByBssid = mapOf("aa:bb:cc:dd:ee:ff" to -52f),
      bleStrongestDbm = -61f,
      emfMagnitudeUt = 68f,
      lux = 320f,
      pressureHpa = 1012.8f,
      gnssTop4Cn0DbHz = 34f
    )
    store.recordSensorPoseSample(
      wx = 0.25f,
      wy = 1.10f,
      wz = -0.80f,
      emfWorldX = 18f,
      emfWorldY = -42f,
      emfWorldZ = 50f,
      snapshot = snap
    )
    assertEquals(1, store.getSensorVoxelCount())

    val ptBuf = allocateDirectFloatBuffer(64)
    val vecBuf = allocateDirectFloatBuffer(64)
    val (pts, vecVerts) = store.buildSensorBuffers(
      layer = SensorLayer.EMF,
      selectedWifiBssid = null,
      sliceEnabled = false,
      sliceCeilingY = 3f,
      pointBuffer = ptBuf,
      vectorLineBuffer = vecBuf
    )
    assertEquals(1, pts)
    assertEquals(2, vecVerts)
  }

  @Test
  fun `ply bundle exports valid headers and vertex counts`() {
    val store = SpatialWorldStore()
    store.addStructurePoints(floatArrayOf(0f, 0f, -1f, 0.5f, 0.6f, 0.7f), 1)
    store.recordSensorPoseSample(
      wx = 0f,
      wy = 0f,
      wz = -1f,
      emfWorldX = 10f,
      emfWorldY = 20f,
      emfWorldZ = 30f,
      snapshot = LiveSensorSnapshot(wifiRssiDbm = -48f, emfMagnitudeUt = 45f)
    )
    val tempDir = Files.createTempDirectory("tricorder_ply_test").toFile()
    try {
      val files = store.exportPlyBundle(tempDir, "test")
      assertEquals(2, files.size)
      assertTrue(files[0].readText().contains("element vertex 1"))
      assertTrue(files[1].readText().contains("property float wifi_dbm"))
    } finally {
      tempDir.deleteRecursively()
    }
  }

  @Test
  fun `turbo colormap stays bounded in 0 to 1`() {
    val rgb = FloatArray(3)
    for (i in 0..100) {
      ScientificColorMap.turboRgb(i / 100f, rgb, 0)
      assertTrue(rgb[0] in 0f..1f)
      assertTrue(rgb[1] in 0f..1f)
      assertTrue(rgb[2] in 0f..1f)
    }
  }
}
