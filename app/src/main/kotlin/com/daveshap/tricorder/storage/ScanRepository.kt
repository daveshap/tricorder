package com.daveshap.tricorder.storage

import android.content.Context
import com.daveshap.tricorder.model.SavedScanSummary
import com.daveshap.tricorder.spatial.SpatialWorldStore
import java.io.BufferedInputStream
import java.io.BufferedOutputStream
import java.io.DataInputStream
import java.io.DataOutputStream
import java.io.File
import java.io.FileInputStream
import java.io.FileOutputStream
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import java.util.zip.GZIPInputStream
import java.util.zip.GZIPOutputStream

/**
 * Privacy-first on-device 3D scan persistence.
 * By default:
 * - Saves ONLY a timestamp ID (custom label optional)
 * - Does NOT store GPS lat/lon/elevation unless explicitly opted in per-save
 * - Strips all Wi-Fi SSIDs and MAC addresses
 */
class ScanRepository(context: Context) {

  companion object {
    private const val MAGIC = 0x54524933 // "TRI3"
    private const val FORMAT_VERSION = 1
  }

  private val scansDir = File(context.applicationContext.filesDir, "saved_scans").apply { mkdirs() }

  fun saveScan(
    worldStore: SpatialWorldStore,
    customLabel: String,
    includeGps: Boolean,
    latitude: Double,
    longitude: Double,
    elevationMeters: Double
  ): SavedScanSummary {
    val now = Date()
    val id = SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(now)
    val readableTs = SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(now)
    val cleanLabel = customLabel.trim().take(64)

    val saveLat = if (includeGps && latitude.isFinite()) latitude else Double.NaN
    val saveLon = if (includeGps && longitude.isFinite()) longitude else Double.NaN
    val saveElev = if (includeGps && elevationMeters.isFinite()) elevationMeters else Double.NaN
    val hasGps = saveLat.isFinite() && saveLon.isFinite()

    val structCount = worldStore.getStructureCount()
    val sensorCount = worldStore.getSensorVoxelCount()

    val file = File(scansDir, "$id.tscan")
    DataOutputStream(GZIPOutputStream(BufferedOutputStream(FileOutputStream(file)))).use { out ->
      out.writeInt(MAGIC)
      out.writeInt(FORMAT_VERSION)
      out.writeUTF(id)
      out.writeUTF(readableTs)
      out.writeUTF(cleanLabel)
      out.writeInt(structCount)
      out.writeInt(sensorCount)
      out.writeBoolean(hasGps)
      out.writeDouble(saveLat)
      out.writeDouble(saveLon)
      out.writeDouble(saveElev)
      worldStore.writeBinarySnapshot(out)
    }

    return SavedScanSummary(
      id = id,
      timestampLabel = readableTs,
      customLabel = cleanLabel,
      structureCount = structCount,
      sensorCount = sensorCount,
      hasGpsMetadata = hasGps,
      latitude = saveLat,
      longitude = saveLon,
      elevationMeters = saveElev,
      fileSizeBytes = file.length()
    )
  }

  fun listSavedScans(): List<SavedScanSummary> {
    val files = scansDir.listFiles { f -> f.isFile && f.name.endsWith(".tscan") }
      ?.sortedByDescending { it.name }
      ?: return emptyList()

    val out = ArrayList<SavedScanSummary>(files.size)
    for (file in files) {
      try {
        DataInputStream(GZIPInputStream(BufferedInputStream(FileInputStream(file)))).use { inp ->
          if (inp.readInt() != MAGIC) return@use
          inp.readInt() // version
          val id = inp.readUTF()
          val ts = inp.readUTF()
          val label = inp.readUTF()
          val sCount = inp.readInt()
          val vCount = inp.readInt()
          val hasGps = inp.readBoolean()
          val lat = inp.readDouble()
          val lon = inp.readDouble()
          val elev = inp.readDouble()
          out.add(
            SavedScanSummary(
              id = id,
              timestampLabel = ts,
              customLabel = label,
              structureCount = sCount,
              sensorCount = vCount,
              hasGpsMetadata = hasGps,
              latitude = lat,
              longitude = lon,
              elevationMeters = elev,
              fileSizeBytes = file.length()
            )
          )
        }
      } catch (_: Throwable) {
      }
    }
    return out
  }

  fun loadScanInto(id: String, worldStore: SpatialWorldStore): SavedScanSummary? {
    val file = File(scansDir, "$id.tscan")
    if (!file.exists()) return null
    DataInputStream(GZIPInputStream(BufferedInputStream(FileInputStream(file)))).use { inp ->
      if (inp.readInt() != MAGIC) return null
      inp.readInt()
      val readId = inp.readUTF()
      val ts = inp.readUTF()
      val label = inp.readUTF()
      val sCount = inp.readInt()
      val vCount = inp.readInt()
      val hasGps = inp.readBoolean()
      val lat = inp.readDouble()
      val lon = inp.readDouble()
      val elev = inp.readDouble()
      worldStore.readBinarySnapshot(inp)
      return SavedScanSummary(
        id = readId,
        timestampLabel = ts,
        customLabel = label,
        structureCount = sCount,
        sensorCount = vCount,
        hasGpsMetadata = hasGps,
        latitude = lat,
        longitude = lon,
        elevationMeters = elev,
        fileSizeBytes = file.length()
      )
    }
  }

  fun deleteScan(id: String) {
    File(scansDir, "$id.tscan").delete()
  }
}
