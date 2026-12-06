package com.daveshap.tricorder.spatial

import com.daveshap.tricorder.ar.DepthPointExtractor
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.ScientificColorMap
import com.daveshap.tricorder.model.SensorFieldMode
import com.daveshap.tricorder.model.SensorLayer
import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.io.DataInputStream
import java.io.DataOutputStream
import java.nio.file.Files
import org.junit.Assert.assertEquals
import org.junit.Assert.assertTrue
import org.junit.Test

class SpatialWorldStoreTest {

  @Test
  fun `log odds solidifies voxel on second observation and builds solid triangles`() {
    val store = SpatialWorldStore()
    val pt = floatArrayOf(0.50f, 0.20f, -1.50f, 0.8f, 0.4f, 0.2f, 0f, 0f, 1f)
    // First observation -> candidate (occupancy = 2)
    store.addStructurePoints(pt, 1)
    assertEquals(0, store.getStructureCount())

    // Second observation -> confirmed solid (occupancy = 4 >= 3)
    store.addStructurePoints(pt, 1)
    assertEquals(1, store.getStructureCount())

    val meshBuf = allocateDirectFloatBuffer(256)
    val verts = store.buildSolidSurfaceMesh(meshBuf, sliceEnabled = false, sliceCeilingY = 3f)
    assertEquals(6, verts) // 2 triangles = 6 vertices
  }

  @Test
  fun `projective ray carving decays transient moving obstacle when background wall is seen`() {
    val store = SpatialWorldStore()
    // Simulated moving dog at (0, 0, -1.2m) seen twice -> solid
    val dogPt = floatArrayOf(0f, 0f, -1.2f, 0.6f, 0.5f, 0.4f, 0f, 0f, 1f)
    store.addStructurePoints(dogPt, 1)
    store.addStructurePoints(dogPt, 1)
    assertEquals(1, store.getStructureCount())

    // Camera at origin (identity worldToCam) now sees 3.0m wall straight through where the dog stood!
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
  fun `imputed heatmap extrapolates continuous neighborhood beyond single raw point`() {
    val store = SpatialWorldStore()
    val snap = LiveSensorSnapshot(
      wifiRssiDbm = -52f,
      wifiByBssid = mapOf("aa:bb:cc:dd:ee:ff" to -52f),
      emfMagnitudeUt = 68f
    )
    store.recordSensorPoseSample(0.25f, 1.0f, -1.0f, 15f, -35f, 45f, snap)

    val ptBuf = allocateDirectFloatBuffer(8192 * SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX)
    val vecBuf = allocateDirectFloatBuffer(256)

    val (rawCount, _) = store.buildSensorBuffers(
      layer = SensorLayer.WIFI,
      fieldMode = SensorFieldMode.RAW_READINGS,
      selectedWifiBssid = null,
      sliceEnabled = false,
      sliceCeilingY = 3f,
      pointBuffer = ptBuf,
      vectorLineBuffer = vecBuf
    )
    assertEquals(1, rawCount)

    val (imputedCount, _) = store.buildSensorBuffers(
      layer = SensorLayer.WIFI,
      fieldMode = SensorFieldMode.IMPUTED_HEATMAP,
      selectedWifiBssid = null,
      sliceEnabled = false,
      sliceCeilingY = 3f,
      pointBuffer = ptBuf,
      vectorLineBuffer = vecBuf
    )
    assertTrue("Imputed heatmap should extrapolate across surrounding room grid", imputedCount > 25)
  }

  @Test
  fun `binary snapshot roundtrips structure and anonymized sensor field`() {
    val src = SpatialWorldStore()
    val pt = floatArrayOf(0.2f, 0.3f, -1.4f, 0.3f, 0.7f, 0.9f, 0f, 1f, 0f)
    src.addStructurePoints(pt, 1)
    src.addStructurePoints(pt, 1)
    src.recordSensorPoseSample(
      0.2f, 0.3f, -1.4f, 10f, 20f, 30f,
      LiveSensorSnapshot(
        wifiRssiDbm = -49f,
        wifiByBssid = mapOf("secret:mac" to -49f),
        lux = 450f
      )
    )

    val baos = ByteArrayOutputStream()
    DataOutputStream(baos).use { src.writeBinarySnapshot(it) }

    val dst = SpatialWorldStore()
    DataInputStream(ByteArrayInputStream(baos.toByteArray())).use { dst.readBinarySnapshot(it) }

    assertEquals(1, dst.getStructureCount())
    assertEquals(1, dst.getSensorVoxelCount())
  }

  @Test
  fun `ply bundle and turbo colormap remain valid`() {
    val store = SpatialWorldStore()
    val pt = floatArrayOf(0f, 0f, -1f, 0.5f, 0.6f, 0.7f, 0f, 0f, 1f)
    store.addStructurePoints(pt, 1)
    store.addStructurePoints(pt, 1)
    val tempDir = Files.createTempDirectory("tricorder_ply_v03").toFile()
    try {
      val files = store.exportPlyBundle(tempDir, "v03")
      assertEquals(2, files.size)
      assertTrue(files[0].readText().contains("property float nx"))
    } finally {
      tempDir.deleteRecursively()
    }

    val rgb = FloatArray(3)
    ScientificColorMap.turboRgb(0.5f, rgb, 0)
    assertTrue(rgb[0] in 0f..1f && rgb[1] in 0f..1f && rgb[2] in 0f..1f)
  }
}
