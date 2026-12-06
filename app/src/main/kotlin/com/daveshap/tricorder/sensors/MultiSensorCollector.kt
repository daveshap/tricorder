package com.daveshap.tricorder.sensors

import android.Manifest
import android.annotation.SuppressLint
import android.bluetooth.BluetoothManager
import android.bluetooth.le.ScanCallback
import android.bluetooth.le.ScanResult
import android.bluetooth.le.ScanSettings
import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.content.IntentFilter
import android.content.pm.PackageManager
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.GnssStatus
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.net.wifi.WifiManager
import android.os.Build
import android.os.SystemClock
import android.telephony.SignalStrength
import android.telephony.TelephonyCallback
import android.telephony.TelephonyManager
import androidx.core.content.ContextCompat
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.WifiNetworkSummary
import java.util.concurrent.ConcurrentHashMap
import java.util.concurrent.atomic.AtomicInteger
import kotlin.math.sqrt
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

/**
 * Unified hardware & radio telemetry collector for Tricorder:
 * - Uncalibrated 3D Magnetometer (μT vector + magnitude)
 * - Ambient Light (Lux)
 * - Barometric Pressure (hPa, low-pass filtered)
 * - Wi-Fi Connected RSSI + Continuous Multi-AP Scan (2.4 / 5 / 6 GHz)
 * - Bluetooth LE Low-Latency RSSI firehose
 * - Raw GNSS C/N0 satellite signal + GPS fix + Cellular dBm
 */
class MultiSensorCollector(
  private val appContext: Context,
  private val scope: CoroutineScope
) : SensorEventListener {

  private val sensorManager = appContext.getSystemService(Context.SENSOR_SERVICE) as SensorManager
  private val wifiManager = appContext.applicationContext.getSystemService(Context.WIFI_SERVICE) as? WifiManager
  private val bluetoothManager = appContext.getSystemService(Context.BLUETOOTH_SERVICE) as? BluetoothManager
  private val locationManager = appContext.getSystemService(Context.LOCATION_SERVICE) as? LocationManager
  private val telephonyManager = appContext.getSystemService(Context.TELEPHONY_SERVICE) as? TelephonyManager

  private val _snapshot = MutableStateFlow(LiveSensorSnapshot())
  val snapshot: StateFlow<LiveSensorSnapshot> = _snapshot.asStateFlow()

  @Volatile var latestSnapshot: LiveSensorSnapshot = LiveSensorSnapshot()
    private set

  private var running = false
  private var tickerJob: Job? = null

  // Hardware sensor values
  @Volatile private var emfBx = 0f
  @Volatile private var emfBy = 0f
  @Volatile private var emfBz = 0f
  @Volatile private var emfMag = Float.NaN
  @Volatile private var luxVal = Float.NaN
  @Volatile private var pressureFiltered = Float.NaN
  @Volatile private var baselinePressure = Float.NaN

  // Wi-Fi values
  @Volatile private var lastWifiScanElapsedMs = 0L
  @Volatile private var scannedWifiList: List<WifiNetworkSummary> = emptyList()
  @Volatile private var scannedWifiMap: Map<String, Float> = emptyMap()
  private var wifiReceiverRegistered = false

  // BLE sightings (MAC -> RSSI + timestamp)
  private data class BleSighting(
    val rssi: Int,
    val name: String,
    val elapsedRealtimeMs: Long
  )
  private val bleSightings = ConcurrentHashMap<String, BleSighting>()
  private val blePacketCounter = AtomicInteger(0)
  private var bleScanning = false

  // GNSS & Cellular
  @Volatile private var gnssTop4Cn0 = Float.NaN
  @Volatile private var gnssUsed = 0
  @Volatile private var gnssVisible = 0
  @Volatile private var gpsLat = Double.NaN
  @Volatile private var gpsLon = Double.NaN
  @Volatile private var gpsAlt = Double.NaN
  @Volatile private var gpsAcc = Float.NaN
  @Volatile private var cellDbm = Float.NaN
  private var gnssRegistered = false
  private var telephonyRegistered = false

  private val wifiScanReceiver = object : BroadcastReceiver() {
    override fun onReceive(context: Context?, intent: Intent?) {
      refreshWifiScanResults()
    }
  }

  private val bleScanCallback = object : ScanCallback() {
    @SuppressLint("MissingPermission")
    override fun onScanResult(callbackType: Int, result: ScanResult) {
      val addr = result.device?.address ?: return
      val devName = try {
        result.scanRecord?.deviceName?.takeIf { it.isNotBlank() }
          ?: result.device?.name?.takeIf { it.isNotBlank() }
          ?: ""
      } catch (_: SecurityException) {
        ""
      }
      bleSightings[addr] = BleSighting(
        rssi = result.rssi,
        name = devName,
        elapsedRealtimeMs = SystemClock.elapsedRealtime()
      )
      blePacketCounter.incrementAndGet()
    }
  }

  private val gnssCallback = object : GnssStatus.Callback() {
    override fun onSatelliteStatusChanged(status: GnssStatus) {
      val count = status.satelliteCount
      gnssVisible = count
      var used = 0
      val cn0List = ArrayList<Float>(count)
      for (i in 0 until count) {
        if (status.usedInFix(i)) used++
        val cn0 = status.getCn0DbHz(i)
        if (cn0 > 0f) cn0List.add(cn0)
      }
      gnssUsed = used
      if (cn0List.isNotEmpty()) {
        cn0List.sortDescending()
        val topN = cn0List.take(4)
        gnssTop4Cn0 = topN.sum() / topN.size.toFloat()
      }
    }
  }

  private val locationListener = LocationListener { loc: Location ->
    gpsLat = loc.latitude
    gpsLon = loc.longitude
    gpsAlt = if (loc.hasAltitude()) loc.altitude else Double.NaN
    gpsAcc = if (loc.hasAccuracy()) loc.accuracy else Float.NaN
  }

  private var telephonyCallback31: Any? = null

  fun start() {
    if (running) return
    running = true

    // 1. Hardware MEMS / Optical sensors (no runtime permission needed)
    val uncalMag = sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED)
      ?: sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)
    uncalMag?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME) }

    sensorManager.getDefaultSensor(Sensor.TYPE_LIGHT)?.let {
      sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_UI)
    }
    sensorManager.getDefaultSensor(Sensor.TYPE_PRESSURE)?.let {
      sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
    }

    // 2. Radio & GNSS listeners (respect granted runtime permissions)
    startRadioAndLocationCollectors()

    // 3. Periodic fusion & scan trigger loop (5 Hz UI telemetry + 0.5 Hz active Wi-Fi scan)
    tickerJob = scope.launch(Dispatchers.Default) {
      var ticks = 0
      var blePacketsSnapshotTime = SystemClock.elapsedRealtime()
      var blePps = 0
      while (isActive) {
        val nowMs = SystemClock.elapsedRealtime()
        if (nowMs - blePacketsSnapshotTime >= 1000L) {
          blePps = blePacketCounter.getAndSet(0)
          blePacketsSnapshotTime = nowMs
        }

        // Trigger active multi-AP Wi-Fi scan every 2 seconds (unthrottled when Dev Option is enabled!)
        if (ticks % 10 == 0) {
          triggerWifiScanSafely()
        }
        ticks++

        publishSnapshot(nowMs, blePps)
        delay(200L)
      }
    }
  }

  fun refreshPermissions() {
    if (running) {
      startRadioAndLocationCollectors()
    }
  }

  fun resetBaseline() {
    baselinePressure = pressureFiltered
  }

  @SuppressLint("MissingPermission")
  private fun startRadioAndLocationCollectors() {
    // Wi-Fi broadcast receiver
    if (!wifiReceiverRegistered && wifiManager != null) {
      try {
        val filter = IntentFilter(WifiManager.SCAN_RESULTS_AVAILABLE_ACTION)
        ContextCompat.registerReceiver(
          appContext,
          wifiScanReceiver,
          filter,
          ContextCompat.RECEIVER_EXPORTED
        )
        wifiReceiverRegistered = true
        refreshWifiScanResults()
      } catch (_: Throwable) {
      }
    }

    // BLE Low-Latency Scanner
    if (!bleScanning && hasBleScanPermission()) {
      try {
        val scanner = bluetoothManager?.adapter?.bluetoothLeScanner
        if (scanner != null && bluetoothManager.adapter.isEnabled) {
          val settings = ScanSettings.Builder()
            .setScanMode(ScanSettings.SCAN_MODE_LOW_LATENCY)
            .setReportDelay(0L)
            .build()
          scanner.startScan(null, settings, bleScanCallback)
          bleScanning = true
        }
      } catch (_: Throwable) {
      }
    }

    // GNSS & GPS
    if (!gnssRegistered && hasFineLocationPermission() && locationManager != null) {
      try {
        locationManager.registerGnssStatusCallback(appContext.mainExecutor, gnssCallback)
        if (locationManager.isProviderEnabled(LocationManager.GPS_PROVIDER)) {
          locationManager.requestLocationUpdates(
            LocationManager.GPS_PROVIDER,
            1000L,
            0f,
            locationListener,
            appContext.mainLooper
          )
        }
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S &&
          locationManager.isProviderEnabled(LocationManager.FUSED_PROVIDER)
        ) {
          locationManager.requestLocationUpdates(
            LocationManager.FUSED_PROVIDER,
            1000L,
            0f,
            locationListener,
            appContext.mainLooper
          )
        }
        gnssRegistered = true
      } catch (_: Throwable) {
      }
    }

    // Cellular Signal Strength (Android 12+ TelephonyCallback)
    if (!telephonyRegistered && Build.VERSION.SDK_INT >= Build.VERSION_CODES.S && telephonyManager != null) {
      try {
        val cb = object : TelephonyCallback(), TelephonyCallback.SignalStrengthsListener {
          override fun onSignalStrengthsChanged(signalStrength: SignalStrength) {
            val bestDbm = signalStrength.cellSignalStrengths
              .map { it.dbm }
              .filter { it in -140..-40 }
              .maxOrNull()
            if (bestDbm != null) {
              cellDbm = bestDbm.toFloat()
            }
          }
        }
        telephonyManager.registerTelephonyCallback(appContext.mainExecutor, cb)
        telephonyCallback31 = cb
        telephonyRegistered = true
      } catch (_: Throwable) {
      }
    }
  }

  @Suppress("DEPRECATION")
  private fun triggerWifiScanSafely() {
    if (!hasFineLocationPermission()) return
    try {
      wifiManager?.startScan()
    } catch (_: Throwable) {
    }
  }

  @SuppressLint("MissingPermission")
  @Suppress("DEPRECATION")
  private fun refreshWifiScanResults() {
    if (!hasFineLocationPermission() || wifiManager == null) return
    try {
      val results = wifiManager.scanResults ?: return
      if (results.isEmpty()) return
      lastWifiScanElapsedMs = SystemClock.elapsedRealtime()

      val map = HashMap<String, Float>(results.size)
      val summaries = results
        .filter { it.BSSID != null && it.level in -100..-15 }
        .sortedByDescending { it.level }
        .map { sr ->
          val cleanSsid = (sr.SSID ?: "").removePrefix("\"").removeSuffix("\"")
          map[sr.BSSID] = sr.level.toFloat()
          WifiNetworkSummary(
            ssid = cleanSsid,
            bssid = sr.BSSID,
            rssiDbm = sr.level,
            frequencyMhz = sr.frequency
          )
        }

      scannedWifiMap = map
      scannedWifiList = summaries.take(12)
    } catch (_: Throwable) {
    }
  }

  @SuppressLint("MissingPermission")
  @Suppress("DEPRECATION")
  private fun publishSnapshot(nowElapsedMs: Long, blePps: Int) {
    // Live connected Wi-Fi RSSI (updates continuously even between multi-AP scans!)
    var connectedRssi = Float.NaN
    var connectedSsid = ""
    var connectedFreq = 0
    var connectedBssid: String? = null
    try {
      val info = wifiManager?.connectionInfo
      if (info != null && info.rssi in -100..-15) {
        connectedRssi = info.rssi.toFloat()
        connectedSsid = (info.ssid ?: "").removePrefix("\"").removeSuffix("\"")
          .takeUnless { it == "<unknown ssid>" } ?: ""
        connectedFreq = info.frequency
        connectedBssid = info.bssid
      }
    } catch (_: Throwable) {
    }

    val mergedWifiMap = HashMap(scannedWifiMap)
    if (connectedBssid != null && connectedRssi.isFinite()) {
      mergedWifiMap[connectedBssid] = connectedRssi
    }

    val bestScanRssi = scannedWifiList.firstOrNull()?.rssiDbm?.toFloat() ?: Float.NaN
    val primaryWifiRssi = when {
      connectedRssi.isFinite() -> connectedRssi
      bestScanRssi.isFinite() -> bestScanRssi
      else -> Float.NaN
    }

    val wifiAgeSec = if (lastWifiScanElapsedMs > 0L) {
      (nowElapsedMs - lastWifiScanElapsedMs) / 1000f
    } else {
      Float.NaN
    }

    // Prune BLE devices older than 4.0 seconds so spatial walk reflects live local proximity
    val cutoff = nowElapsedMs - 4_000L
    var strongestBle = Float.NEGATIVE_INFINITY
    var strongestBleName = ""
    var activeBleCount = 0
    val iter = bleSightings.entries.iterator()
    while (iter.hasNext()) {
      val entry = iter.next()
      if (entry.value.elapsedRealtimeMs < cutoff) {
        iter.remove()
      } else {
        activeBleCount++
        if (entry.value.rssi > strongestBle) {
          strongestBle = entry.value.rssi.toFloat()
          strongestBleName = entry.value.name.ifBlank { entry.key.takeLast(8) }
        }
      }
    }

    val snap = LiveSensorSnapshot(
      wifiConnectedSsid = connectedSsid,
      wifiRssiDbm = primaryWifiRssi,
      wifiFrequencyMhz = connectedFreq,
      wifiApCount = mergedWifiMap.size,
      wifiScanAgeSec = wifiAgeSec,
      topWifiNetworks = scannedWifiList,
      wifiByBssid = mergedWifiMap,

      bleStrongestDbm = if (strongestBle.isFinite()) strongestBle else Float.NaN,
      bleStrongestName = strongestBleName,
      bleActiveDevices = activeBleCount,
      blePacketsPerSec = blePps,

      emfMagnitudeUt = emfMag,
      emfSensorBx = emfBx,
      emfSensorBy = emfBy,
      emfSensorBz = emfBz,

      lux = luxVal,
      pressureHpa = pressureFiltered,
      baselinePressureHpa = baselinePressure,

      gnssTop4Cn0DbHz = gnssTop4Cn0,
      gnssSatellitesUsed = gnssUsed,
      gnssSatellitesVisible = gnssVisible,
      latitude = gpsLat,
      longitude = gpsLon,
      altitudeMeters = gpsAlt,
      gpsAccuracyMeters = gpsAcc,
      cellularDbm = cellDbm
    )

    latestSnapshot = snap
    _snapshot.value = snap
  }

  @SuppressLint("MissingPermission")
  fun stop() {
    if (!running) return
    running = false
    tickerJob?.cancel()
    tickerJob = null

    sensorManager.unregisterListener(this)

    if (wifiReceiverRegistered) {
      try {
        appContext.unregisterReceiver(wifiScanReceiver)
      } catch (_: Throwable) {
      }
      wifiReceiverRegistered = false
    }

    if (bleScanning) {
      try {
        bluetoothManager?.adapter?.bluetoothLeScanner?.stopScan(bleScanCallback)
      } catch (_: Throwable) {
      }
      bleScanning = false
    }

    if (gnssRegistered && locationManager != null) {
      try {
        locationManager.unregisterGnssStatusCallback(gnssCallback)
        locationManager.removeUpdates(locationListener)
      } catch (_: Throwable) {
      }
      gnssRegistered = false
    }

    if (telephonyRegistered && Build.VERSION.SDK_INT >= Build.VERSION_CODES.S && telephonyManager != null) {
      try {
        (telephonyCallback31 as? TelephonyCallback)?.let {
          telephonyManager.unregisterTelephonyCallback(it)
        }
      } catch (_: Throwable) {
      }
      telephonyRegistered = false
    }
  }

  override fun onSensorChanged(event: SensorEvent) {
    when (event.sensor.type) {
      Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED,
      Sensor.TYPE_MAGNETIC_FIELD -> {
        val bx = event.values[0]
        val by = event.values[1]
        val bz = event.values[2]
        emfBx = bx
        emfBy = by
        emfBz = bz
        emfMag = sqrt(bx * bx + by * by + bz * bz)
      }
      Sensor.TYPE_LIGHT -> {
        luxVal = event.values[0]
      }
      Sensor.TYPE_PRESSURE -> {
        val raw = event.values[0]
        pressureFiltered = if (pressureFiltered.isNaN()) raw else (pressureFiltered * 0.85f + raw * 0.15f)
        if (baselinePressure.isNaN()) {
          baselinePressure = pressureFiltered
        }
      }
    }
  }

  override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

  private fun hasFineLocationPermission(): Boolean =
    ContextCompat.checkSelfPermission(
      appContext,
      Manifest.permission.ACCESS_FINE_LOCATION
    ) == PackageManager.PERMISSION_GRANTED

  private fun hasBleScanPermission(): Boolean =
    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
      ContextCompat.checkSelfPermission(
        appContext,
        Manifest.permission.BLUETOOTH_SCAN
      ) == PackageManager.PERMISSION_GRANTED
    } else {
      hasFineLocationPermission()
    }
}
