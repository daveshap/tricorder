package com.daveshap.tricorder.model

import kotlin.math.ln

enum class AppGlobalMode(val code: String, val title: String, val subtitle: String) {
  LAUNCH_DECK("DECK", "TRICORDER COMMAND DECK", "Select instrument division or open saved scan"),
  INTERIOR("INT", "INTERIOR SPATIAL", "6-DoF SLAM • 3D Mesh/Splat • Wi-Fi / BLE / EMF / Lux / Baro"),
  ANALYSIS("ANA", "SCAN ANALYSIS STUDIO", "Compiled 3D Gaussian Splats • 2D Blueprint • Hotspot Inspector"),
  ENVIRONMENTAL("ENV", "ENVIRONMENTAL & TERRAIN", "GPS+Baro 3D Topo • 5G/GNSS • Strike/Dip Geology • Hydro/Bio FFT"),
  MEDICAL("MED", "BIOMEDICAL PERIPHERALS", "Modular USB-C Ultrasound & BLE Biometric Telemetry Bus")
}

enum class ViewMode(val label: String) {
  SPLIT_DUAL("SPLIT"),
  AR_XRAY("CV FULL"),
  DOLLHOUSE_3D("3D FULL"),
  BLUEPRINT_2D("2D PLAN")
}

enum class CvVisualStyle(val label: String) {
  COLOR_HUD("CV RGB"),
  PHOSPHOR_GREEN("CV MONO")
}

enum class CameraDriveMode(val label: String) {
  CHASE_LAKITU("CHASE"),
  FREE_ORBIT("ORBIT")
}

enum class SurfaceRenderMode(val label: String) {
  COMPILED_SPLATS("SPLATS"),
  SOLID_MESH("SOLID"),
  POINT_CLOUD("DOTS")
}

enum class SensorFieldMode(val label: String) {
  IMPUTED_HEATMAP("HEATMAP"),
  RAW_READINGS("RAW PTS")
}

enum class ScanSessionMode {
  LIVE_SCANNING,
  READ_ONLY_REVIEW,
  RELOCALIZING_PARTICLES
}

enum class SensorLayer(
  val shortLabel: String,
  val fullTitle: String,
  val unit: String,
  val legendMin: String,
  val legendMax: String
) {
  WIFI("WI-FI", "Wi-Fi Signal Strength", "dBm", "-92 dBm", "-35 dBm"),
  BLE("BLE", "Bluetooth LE Field", "dBm", "-95 dBm", "-40 dBm"),
  EMF("EMF 3D", "Uncalibrated Magnetic Flux", "μT", "25 μT", "120+ μT"),
  LUX("LUX", "Ambient Illuminance", "lx", "1 lx", "1500+ lx"),
  PRESSURE("BARO", "Micro-Barometric Gradient", "hPa", "-0.6 hPa", "+0.6 hPa"),
  GNSS("GNSS", "Satellite / Cellular RF", "dB-Hz", "12 dB-Hz", "45 dB-Hz");

  fun normalize(value: Float, baselinePressureHpa: Float = 1013.25f): Float {
    if (!value.isFinite()) return 0f
    val raw = when (this) {
      WIFI -> (value - (-92f)) / ((-35f) - (-92f))
      BLE -> (value - (-95f)) / ((-40f) - (-95f))
      EMF -> (value - 25f) / (120f - 25f)
      LUX -> {
        val clamped = value.coerceAtLeast(1f)
        (ln(clamped) / ln(2000f))
      }
      PRESSURE -> {
        val delta = value - baselinePressureHpa
        (delta + 0.6f) / 1.2f
      }
      GNSS -> (value - 12f) / (45f - 12f)
    }
    return raw.coerceIn(0f, 1f)
  }
}

data class ChannelStatsReport(
  val layer: SensorLayer,
  val sampleCount: Int,
  val minVal: Float,
  val meanVal: Float,
  val maxVal: Float,
  val minPos: FloatArray,
  val maxPos: FloatArray
)

data class CompiledScanReport(
  val splatCount: Int,
  val compileDurationMs: Long,
  val boundsSpanMeters: FloatArray, // widthX, heightY, depthZ
  val channelStats: Map<SensorLayer, ChannelStatsReport>
)

data class WifiNetworkSummary(
  val ssid: String,
  val bssid: String,
  val rssiDbm: Int,
  val frequencyMhz: Int
) {
  val bandLabel: String
    get() = when {
      frequencyMhz >= 5925 -> "6G"
      frequencyMhz >= 4900 -> "5G"
      else -> "2.4G"
    }

  val displayLabel: String
    get() = if (ssid.isNotBlank()) "$ssid ($bandLabel)" else "$bssid ($bandLabel)"
}

data class SavedScanSummary(
  val id: String,
  val timestampLabel: String,
  val customLabel: String,
  val structureCount: Int,
  val sensorCount: Int,
  val hasGpsMetadata: Boolean,
  val latitude: Double = Double.NaN,
  val longitude: Double = Double.NaN,
  val elevationMeters: Double = Double.NaN,
  val fileSizeBytes: Long = 0L
) {
  val displayTitle: String
    get() = if (customLabel.isNotBlank()) "$customLabel ($timestampLabel)" else timestampLabel
}

data class LiveSensorSnapshot(
  val wifiConnectedSsid: String = "",
  val wifiRssiDbm: Float = Float.NaN,
  val wifiFrequencyMhz: Int = 0,
  val wifiApCount: Int = 0,
  val wifiScanAgeSec: Float = Float.NaN,
  val topWifiNetworks: List<WifiNetworkSummary> = emptyList(),
  val wifiByBssid: Map<String, Float> = emptyMap(),

  val bleStrongestDbm: Float = Float.NaN,
  val bleStrongestName: String = "",
  val bleActiveDevices: Int = 0,
  val blePacketsPerSec: Int = 0,

  val emfMagnitudeUt: Float = Float.NaN,
  val emfSensorBx: Float = 0f,
  val emfSensorBy: Float = 0f,
  val emfSensorBz: Float = 0f,

  val lux: Float = Float.NaN,
  val pressureHpa: Float = Float.NaN,
  val baselinePressureHpa: Float = Float.NaN,

  val gnssTop4Cn0DbHz: Float = Float.NaN,
  val gnssSatellitesUsed: Int = 0,
  val gnssSatellitesVisible: Int = 0,
  val latitude: Double = Double.NaN,
  val longitude: Double = Double.NaN,
  val altitudeMeters: Double = Double.NaN,
  val gpsAccuracyMeters: Float = Float.NaN,
  val cellularDbm: Float = Float.NaN
)

data class TricorderUiState(
  val globalMode: AppGlobalMode = AppGlobalMode.LAUNCH_DECK,
  val sessionMode: ScanSessionMode = ScanSessionMode.LIVE_SCANNING,
  val viewMode: ViewMode = ViewMode.SPLIT_DUAL,
  val cvStyle: CvVisualStyle = CvVisualStyle.COLOR_HUD,
  val cameraDriveMode: CameraDriveMode = CameraDriveMode.CHASE_LAKITU,
  val surfaceMode: SurfaceRenderMode = SurfaceRenderMode.SOLID_MESH,
  val sensorFieldMode: SensorFieldMode = SensorFieldMode.IMPUTED_HEATMAP,
  val activeLayer: SensorLayer = SensorLayer.WIFI,
  val isRecording: Boolean = true,
  val isCompilingScan: Boolean = false,
  val compiledReport: CompiledScanReport? = null,
  val activeScanTitle: String? = null,
  val relocalizeProgressPct: Int = 0,
  val showStructure: Boolean = true,
  val showSensors: Boolean = true,
  val sliceCeilingMeters: Float = 3.0f,
  val sliceFloorMeters: Float = -2.0f,
  val sliceEnabled: Boolean = false,
  val selectedWifiBssid: String? = null,
  val trackingStatus: String = "Initializing ARCore...",
  val isTracking: Boolean = false,
  val fastSweepActive: Boolean = false,
  val depthModeLabel: String = "Checking Depth...",
  val cvFeatureCount: Int = 0,
  val renderFps: Int = 0,
  val frameTimeMs: Float = 0f,
  val lodScalePct: Int = 100,
  val poseX: Float = 0f,
  val poseY: Float = 0f,
  val poseZ: Float = 0f,
  val structuralPointCount: Int = 0,
  val surfaceTriangleCount: Int = 0,
  val sensorVoxelCount: Int = 0,
  val savedScans: List<SavedScanSummary> = emptyList(),
  val sensors: LiveSensorSnapshot = LiveSensorSnapshot(),
  val exportMessage: String? = null
)

object ScientificColorMap {
  fun turboRgb(tIn: Float, out: FloatArray, offset: Int = 0) {
    val x = tIn.coerceIn(0f, 1f)
    val x2 = x * x
    val x3 = x2 * x
    val x4 = x3 * x
    val x5 = x4 * x

    val r = (0.13572138f + 4.61539260f * x - 42.66032258f * x2 +
      132.13108234f * x3 - 152.94239396f * x4 + 59.28637943f * x5).coerceIn(0f, 1f)
    val g = (0.09140261f + 2.19418839f * x + 4.84296658f * x2 -
      14.18503333f * x3 + 4.27729857f * x4 + 2.82956604f * x5).coerceIn(0f, 1f)
    val b = (0.10667330f + 12.64194608f * x - 60.58204836f * x2 +
      110.36276771f * x3 - 89.90310912f * x4 + 27.34824973f * x5).coerceIn(0f, 1f)

    out[offset] = r
    out[offset + 1] = g
    out[offset + 2] = b
  }
}
