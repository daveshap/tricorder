package com.daveshap.tricorder.env

import android.Manifest
import android.annotation.SuppressLint
import android.content.Context
import android.content.Intent
import android.content.pm.PackageManager
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.location.GnssStatus
import android.location.Location
import android.location.LocationListener
import android.location.LocationManager
import android.media.AudioFormat
import android.media.AudioRecord
import android.media.MediaRecorder
import android.os.Build
import android.telephony.SignalStrength
import android.telephony.TelephonyCallback
import android.telephony.TelephonyManager
import androidx.core.content.ContextCompat
import androidx.core.content.FileProvider
import com.daveshap.tricorder.diagnostics.TricorderDiagnostics
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.ln
import kotlin.math.log10
import kotlin.math.sin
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
import kotlinx.coroutines.withContext
import org.json.JSONArray
import org.json.JSONObject

enum class EnvColorChannel(val label: String, val unit: String) {
  ELEVATION("ELEVATION", "m"),
  CELL_5G("5G / CELL", "dBm"),
  GNSS_SKY("GNSS C/N0", "dBHz"),
  GEOMAG("GEOMAG", "μT"),
  HYDRO_BIO("HYDRO/BIO", "%")
}

enum class EnvPinCategory(val tag: String, val title: String) {
  FLORA("FLORA", "Plant / Canopy"),
  FAUNA("BIO", "Bird / Wildlife"),
  GEOLOGY("GEO", "Rock Strike/Dip"),
  HYDRO("HYDRO", "Stream / Water"),
  RF_ZONE("RF", "Signal Marker")
}

data class EnvTrailPoint(
  val eastMeters: Float,
  val upMeters: Float,
  val northMeters: Float,
  val latitude: Double,
  val longitude: Double,
  val fusedElevationMeters: Float,
  val cellDbm: Float,
  val gnssCn0: Float,
  val geomagUt: Float,
  val hydroBioScore: Float,
  val timestampMs: Long
)

data class EnvObservationPin(
  val id: Int,
  val category: EnvPinCategory,
  val note: String,
  val timestampLabel: String,
  val eastMeters: Float,
  val upMeters: Float,
  val northMeters: Float,
  val latitude: Double,
  val longitude: Double,
  val elevationMeters: Float,
  val strikeDeg: Int,
  val dipDeg: Int,
  val geomagUt: Float,
  val cellDbm: Float,
  val dominantAcoustic: String
)

data class SavedEnvSurveySummary(
  val id: String,
  val timestampLabel: String,
  val customLabel: String,
  val trailPointCount: Int,
  val pinCount: Int,
  val distanceMeters: Float
) {
  val displayTitle: String
    get() = if (customLabel.isNotBlank()) "$customLabel ($timestampLabel)" else timestampLabel
}

data class EnvTelemetryState(
  val isRecording: Boolean = true,
  val activeColorChannel: EnvColorChannel = EnvColorChannel.ELEVATION,
  val hasGpsFix: Boolean = false,
  val latitude: Double = Double.NaN,
  val longitude: Double = Double.NaN,
  val gpsAccuracyMeters: Float = Float.NaN,
  val fusedElevationMeters: Float = Float.NaN,
  val relativeElevationGainM: Float = 0f,
  val totalDistanceWalkedM: Float = 0f,
  val pressureHpa: Float = Float.NaN,
  val lux: Float = Float.NaN,

  // GNSS & 5G Radio
  val gnssUsedSats: Int = 0,
  val gnssVisibleSats: Int = 0,
  val gnssTop4Cn0: Float = Float.NaN,
  val cellNetworkType: String = "CELL",
  val cellDbm: Float = Float.NaN,

  // Digital Brunton Geological Compass & Geomagnetism
  val compassAzimuthDeg: Int = 0,
  val cardinalHeading: String = "N",
  val rockStrikeDeg: Int = 0,
  val rockDipDeg: Int = 0,
  val geomagTotalUt: Float = Float.NaN,
  val geomagInclinationDeg: Float = Float.NaN,

  // Real-Time Acoustic Hydrology / Wind / Bio-Frequency FFT
  val splDbFs: Float = -60f,
  val windBuffetingPct: Int = 0,
  val hydroFlowPct: Int = 0,
  val bioAvianPct: Int = 0,
  val acousticClassification: String = "QUIET",
  val fftBars16: List<Float> = List(16) { 0f },

  val trailPoints: List<EnvTrailPoint> = emptyList(),
  val pins: List<EnvObservationPin> = emptyList(),
  val savedSurveys: List<SavedEnvSurveySummary> = emptyList(),
  val statusBanner: String? = null
)

/**
 * Environmental & Outdoor Tricorder Engine:
 * - GPS + MEMS Barometer Kalman/Complementary Elevation Fusion -> Local East-North-Up (ENU) 3D Topo Trail
 * - Digital Brunton Geological Transit (Right-Hand-Rule Strike & Dip + Geomagnetic Inclination)
 * - 1024-pt Radix-2 Acoustic FFT classifying Wind (<250Hz), Hydrological Turbulent Flow (500-4800Hz broadband),
 *   and Avian/Insect Bioacoustics (2200-7600Hz high-crest narrowband)
 * - GPX & CSV Trail/Pin Exporter + On-Device Survey Persistence
 */
class EnvironmentalEngine(
  private val appContext: Context,
  private val scope: CoroutineScope
) : SensorEventListener {

  private val sensorManager = appContext.getSystemService(Context.SENSOR_SERVICE) as SensorManager
  private val locationManager = appContext.getSystemService(Context.LOCATION_SERVICE) as? LocationManager
  private val telephonyManager = appContext.getSystemService(Context.TELEPHONY_SERVICE) as? TelephonyManager
  private val surveysDir = File(appContext.filesDir, "env_surveys").apply { mkdirs() }

  private val _state = MutableStateFlow(EnvTelemetryState())
  val state: StateFlow<EnvTelemetryState> = _state.asStateFlow()

  private var running = false
  private var fusionJob: Job? = null
  private var audioJob: Job? = null

  // Origin anchor for metric East-North-Up (ENU) coordinates
  private var anchorLat = Double.NaN
  private var anchorLon = Double.NaN
  private var anchorElevM = Float.NaN
  private var baroToGpsOffsetM = Float.NaN

  @Volatile private var curLat = Double.NaN
  @Volatile private var curLon = Double.NaN
  @Volatile private var curGpsAlt = Double.NaN
  @Volatile private var curGpsAcc = Float.NaN

  @Volatile private var pressureFiltered = Float.NaN
  @Volatile private var luxVal = Float.NaN
  private val gravityVec = FloatArray(3)
  private val magCalVec = FloatArray(3)
  private val magUncalVec = FloatArray(3)
  private var hasGravity = false
  private var hasMag = false

  @Volatile private var gnssUsed = 0
  @Volatile private var gnssVisible = 0
  @Volatile private var gnssTop4Cn0 = Float.NaN
  @Volatile private var cellDbm = Float.NaN
  @Volatile private var cellNetLabel = "5G/LTE"

  @Volatile private var splDb = -60f
  @Volatile private var windPct = 0
  @Volatile private var hydroPct = 0
  @Volatile private var bioPct = 0
  @Volatile private var acousticLabel = "QUIET"
  @Volatile private var latestFft16: List<Float> = List(16) { 0f }

  private val trail = ArrayList<EnvTrailPoint>(4096)
  private val pins = ArrayList<EnvObservationPin>(256)
  private var totalDistM = 0f
  private var nextPinId = 1
  private var gnssRegistered = false
  private var telephonyCallback: Any? = null

  private val gnssCallback = object : GnssStatus.Callback() {
    override fun onSatelliteStatusChanged(status: GnssStatus) {
      val n = status.satelliteCount
      gnssVisible = n
      var used = 0
      val cn0s = ArrayList<Float>(n)
      for (i in 0 until n) {
        if (status.usedInFix(i)) used++
        val c = status.getCn0DbHz(i)
        if (c > 0f) cn0s.add(c)
      }
      gnssUsed = used
      if (cn0s.isNotEmpty()) {
        cn0s.sortDescending()
        val top = cn0s.take(4)
        gnssTop4Cn0 = top.sum() / top.size
      }
    }
  }

  private val locationListener = LocationListener { loc: Location ->
    curLat = loc.latitude
    curLon = loc.longitude
    if (loc.hasAccuracy()) curGpsAcc = loc.accuracy
    if (loc.hasAltitude()) {
      curGpsAlt = loc.altitude
      // Calibrate barometer offset gently against high-accuracy GPS elevation fixes
      if (pressureFiltered.isFinite()) {
        val rawBaroAlt = SensorManager.getAltitude(SensorManager.PRESSURE_STANDARD_ATMOSPHERE, pressureFiltered)
        val targetOffset = loc.altitude.toFloat() - rawBaroAlt
        baroToGpsOffsetM = if (baroToGpsOffsetM.isNaN()) {
          targetOffset
        } else {
          baroToGpsOffsetM * 0.92f + targetOffset * 0.08f
        }
      }
    }
    if (anchorLat.isNaN()) {
      anchorLat = loc.latitude
      anchorLon = loc.longitude
    }
  }

  init {
    refreshSavedSurveys()
  }

  @SuppressLint("MissingPermission")
  fun start() {
    if (running) return
    running = true

    sensorManager.getDefaultSensor(Sensor.TYPE_GRAVITY)?.let {
      sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_UI)
    } ?: sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)?.let {
      sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_UI)
    }

    sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)?.let {
      sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_UI)
    }
    sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED)?.let {
      sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_UI)
    }
    sensorManager.getDefaultSensor(Sensor.TYPE_PRESSURE)?.let {
      sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
    }
    sensorManager.getDefaultSensor(Sensor.TYPE_LIGHT)?.let {
      sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_UI)
    }

    if (hasLocationPermission() && locationManager != null) {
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

    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S && telephonyManager != null) {
      try {
        val cb = object : TelephonyCallback(), TelephonyCallback.SignalStrengthsListener {
          override fun onSignalStrengthsChanged(signalStrength: SignalStrength) {
            val strengths = signalStrength.cellSignalStrengths
            val best = strengths.map { it.dbm }.filter { it in -140..-40 }.maxOrNull()
            if (best != null) cellDbm = best.toFloat()
            val hasNr = strengths.any { it.javaClass.simpleName.contains("Nr", ignoreCase = true) }
            cellNetLabel = if (hasNr) "5G NR" else "LTE"
          }
        }
        telephonyManager.registerTelephonyCallback(appContext.mainExecutor, cb)
        telephonyCallback = cb
      } catch (_: Throwable) {
      }
    }

    startAcousticFftLoop()

    fusionJob = scope.launch(Dispatchers.Default) {
      val rotMat = FloatArray(9)
      val incMat = FloatArray(9)
      val orient = FloatArray(3)

      while (isActive) {
        // Compute Fused Baro + GPS Elevation
        val fusedElev = when {
          pressureFiltered.isFinite() -> {
            val rawBaro = SensorManager.getAltitude(SensorManager.PRESSURE_STANDARD_ATMOSPHERE, pressureFiltered)
            if (baroToGpsOffsetM.isFinite()) rawBaro + baroToGpsOffsetM else rawBaro
          }
          curGpsAlt.isFinite() -> curGpsAlt.toFloat()
          else -> Float.NaN
        }
        if (anchorElevM.isNaN() && fusedElev.isFinite()) {
          anchorElevM = fusedElev
        }

        // Compute Digital Brunton Compass (Azimuth + Geological Strike & Dip + Geomagnetic Inclination)
        var azimuthDeg = 0
        var strikeDeg = 0
        var dipDeg = 0
        var inclinationDeg = Float.NaN

        if (hasGravity && hasMag && SensorManager.getRotationMatrix(rotMat, incMat, gravityVec, magCalVec)) {
          SensorManager.getOrientation(rotMat, orient)
          azimuthDeg = (((Math.toDegrees(orient[0].toDouble()).toInt()) % 360) + 360) % 360
          inclinationDeg = Math.toDegrees(SensorManager.getInclination(incMat).toDouble()).toFloat()

          // Phone screen/back normal in ENU world coordinates is column 2 of R: (R[2], R[5], R[8]) = (East, North, Up)
          var nx = rotMat[2]
          var ny = rotMat[5]
          var nz = rotMat[8]
          if (nz < 0f) {
            nx = -nx; ny = -ny; nz = -nz
          }
          dipDeg = Math.toDegrees(acos(nz.coerceIn(-1f, 1f)).toDouble()).toInt().coerceIn(0, 90)
          // Dip azimuth = atan2(East=nx, North=ny); Right-Hand-Rule Strike = DipAzimuth - 90 deg!
          val dipAzimuth = Math.toDegrees(atan2(nx.toDouble(), ny.toDouble()))
          strikeDeg = (((dipAzimuth.toInt() - 90) % 360) + 360) % 360
        }

        val geomagUt = sqrt(
          magUncalVec[0] * magUncalVec[0] +
            magUncalVec[1] * magUncalVec[1] +
            magUncalVec[2] * magUncalVec[2]
        ).takeIf { it > 0.1f } ?: Float.NaN

        // Convert GPS (lat, lon, fusedElev) -> Local ENU meters & record trail point if moved >= 1.5m
        val curState = _state.value
        val hasFix = curLat.isFinite() && curLon.isFinite() && !anchorLat.isNaN()
        if (curState.isRecording && hasFix) {
          val dNorth = ((curLat - anchorLat) * 111_132.0).toFloat()
          val dEast = ((curLon - anchorLon) * 111_320.0 * cos(Math.toRadians(anchorLat))).toFloat()
          val dUp = if (fusedElev.isFinite() && anchorElevM.isFinite()) (fusedElev - anchorElevM) else 0f

          val lastPt = synchronized(trail) { trail.lastOrNull() }
          val distFromLast = if (lastPt == null) Float.POSITIVE_INFINITY else {
            val dx = dEast - lastPt.eastMeters
            val dy = dUp - lastPt.upMeters
            val dz = dNorth - lastPt.northMeters
            sqrt(dx * dx + dy * dy + dz * dz)
          }

          if (distFromLast >= 1.5f) {
            if (lastPt != null && distFromLast.isFinite()) {
              totalDistM += distFromLast
            }
            val pt = EnvTrailPoint(
              eastMeters = dEast,
              upMeters = dUp,
              northMeters = dNorth,
              latitude = curLat,
              longitude = curLon,
              fusedElevationMeters = if (fusedElev.isFinite()) fusedElev else 0f,
              cellDbm = cellDbm,
              gnssCn0 = gnssTop4Cn0,
              geomagUt = geomagUt,
              hydroBioScore = maxOf(hydroPct, bioPct).toFloat(),
              timestampMs = System.currentTimeMillis()
            )
            synchronized(trail) {
              if (trail.size >= 4096) trail.removeAt(0)
              trail.add(pt)
            }
          }
        }

        val relGain = if (fusedElev.isFinite() && anchorElevM.isFinite()) (fusedElev - anchorElevM) else 0f
        val trailCopy = synchronized(trail) { trail.toList() }
        val pinsCopy = synchronized(pins) { pins.toList() }

        _state.value = _state.value.copy(
          hasGpsFix = hasFix,
          latitude = curLat,
          longitude = curLon,
          gpsAccuracyMeters = curGpsAcc,
          fusedElevationMeters = fusedElev,
          relativeElevationGainM = relGain,
          totalDistanceWalkedM = totalDistM,
          pressureHpa = pressureFiltered,
          lux = luxVal,
          gnssUsedSats = gnssUsed,
          gnssVisibleSats = gnssVisible,
          gnssTop4Cn0 = gnssTop4Cn0,
          cellNetworkType = cellNetLabel,
          cellDbm = cellDbm,
          compassAzimuthDeg = azimuthDeg,
          cardinalHeading = azimuthToCardinal(azimuthDeg),
          rockStrikeDeg = strikeDeg,
          rockDipDeg = dipDeg,
          geomagTotalUt = geomagUt,
          geomagInclinationDeg = inclinationDeg,
          splDbFs = splDb,
          windBuffetingPct = windPct,
          hydroFlowPct = hydroPct,
          bioAvianPct = bioPct,
          acousticClassification = acousticLabel,
          fftBars16 = latestFft16,
          trailPoints = trailCopy,
          pins = pinsCopy
        )

        delay(250L)
      }
    }
  }

  @SuppressLint("MissingPermission")
  private fun startAcousticFftLoop() {
    if (!hasAudioPermission()) return
    audioJob = scope.launch(Dispatchers.Default) {
      val sampleRate = 16_000
      val fftN = 1024
      val minBuf = AudioRecord.getMinBufferSize(
        sampleRate,
        AudioFormat.CHANNEL_IN_MONO,
        AudioFormat.ENCODING_PCM_16BIT
      ).coerceAtLeast(fftN * 2)

      var recorder: AudioRecord? = null
      try {
        recorder = AudioRecord(
          MediaRecorder.AudioSource.MIC,
          sampleRate,
          AudioFormat.CHANNEL_IN_MONO,
          AudioFormat.ENCODING_PCM_16BIT,
          minBuf * 2
        )
        if (recorder.state != AudioRecord.STATE_INITIALIZED) return@launch
        recorder.startRecording()

        val pcm = ShortArray(fftN)
        val real = FloatArray(fftN)
        val imag = FloatArray(fftN)
        val mags = FloatArray(fftN / 2)

        while (isActive) {
          val read = recorder.read(pcm, 0, fftN)
          if (read == fftN) {
            var sumSq = 0.0
            for (i in 0 until fftN) {
              val s = pcm[i] / 32768f
              sumSq += s * s
              // Hann window
              val w = 0.5f * (1f - cos((2.0 * PI * i / (fftN - 1)).toFloat()))
              real[i] = s * w
              imag[i] = 0f
            }
            val rms = sqrt(sumSq / fftN).toFloat().coerceAtLeast(1e-6f)
            splDb = (20f * log10(rms)).coerceIn(-75f, 0f)

            fftRadix2(real, imag, fftN)

            for (k in 1 until fftN / 2) {
              mags[k] = sqrt(real[k] * real[k] + imag[k] * imag[k])
            }

            // Frequency resolution = 16000 / 1024 = 15.625 Hz per bin!
            // 1) Wind buffeting band: bins 2..16 (~31 - 250 Hz)
            var windEnergy = 0f
            for (k in 2..16) windEnergy += mags[k]
            windEnergy /= 15f

            // 2) Hydrological turbulent flow band: bins 32..300 (~500 - 4680 Hz) + spectral flatness!
            var hydroArith = 0f
            var hydroLogSum = 0f
            var hydroCount = 0
            for (k in 32..300) {
              val m = mags[k].coerceAtLeast(1e-6f)
              hydroArith += m
              hydroLogSum += ln(m)
              hydroCount++
            }
            hydroArith /= hydroCount
            val hydroGeom = kotlin.math.exp(hydroLogSum / hydroCount)
            val flatness = (hydroGeom / hydroArith.coerceAtLeast(1e-6f)).coerceIn(0f, 1f)

            // 3) Bio / Avian tonal call band: bins 140..480 (~2180 - 7500 Hz) peak-to-mean crest!
            var bioSum = 0f
            var bioPeak = 0f
            var bioCount = 0
            for (k in 140..480) {
              val m = mags[k]
              bioSum += m
              if (m > bioPeak) bioPeak = m
              bioCount++
            }
            val bioMean = (bioSum / bioCount).coerceAtLeast(1e-6f)
            val bioCrest = (bioPeak / bioMean)

            windPct = ((windEnergy * 18f) * 100f).toInt().coerceIn(0, 100)
            hydroPct = ((flatness * (hydroArith * 32f).coerceIn(0f, 1.4f)) * 100f).toInt().coerceIn(0, 100)
            bioPct = (((bioCrest - 2.6f) / 6.5f) * (bioPeak * 28f).coerceIn(0f, 1.5f) * 100f).toInt().coerceIn(0, 100)

            acousticLabel = when {
              splDb < -52f -> "QUIET AMBIENT"
              bioPct >= 45 && bioPct >= hydroPct -> "BIO / AVIAN CALL"
              hydroPct >= 42 && flatness > 0.52f -> "HYDRO / STREAM FLOW"
              windPct >= 48 -> "WIND BUFFETING"
              else -> "BROADBAND AMBIENT"
            }

            // Build 16 log-spaced visual spectrum bars
            val bars = ArrayList<Float>(16)
            var binStart = 2
            for (b in 0 until 16) {
              val binEnd = (2.0 * Math.pow(240.0, (b + 1) / 16.0)).toInt().coerceIn(binStart + 1, 511)
              var avg = 0f
              for (k in binStart until binEnd) avg += mags[k]
              avg /= (binEnd - binStart).coerceAtLeast(1)
              val dbNorm = ((20f * log10(avg.coerceAtLeast(1e-5f)) + 52f) / 48f).coerceIn(0.04f, 1f)
              bars.add(dbNorm)
              binStart = binEnd
            }
            latestFft16 = bars
          }
          delay(140L)
        }
      } catch (_: Throwable) {
      } finally {
        try {
          recorder?.stop()
          recorder?.release()
        } catch (_: Throwable) {
        }
      }
    }
  }

  private fun fftRadix2(real: FloatArray, imag: FloatArray, n: Int) {
    var j = 0
    for (i in 0 until n) {
      if (i < j) {
        val tr = real[i]; real[i] = real[j]; real[j] = tr
        val ti = imag[i]; imag[i] = imag[j]; imag[j] = ti
      }
      var m = n shr 1
      while (m >= 1 && j >= m) {
        j -= m
        m = m shr 1
      }
      j += m
    }
    var len = 2
    while (len <= n) {
      val ang = (-2.0 * PI / len).toFloat()
      val wlenR = cos(ang)
      val wlenI = sin(ang)
      var i = 0
      while (i < n) {
        var wR = 1f
        var wI = 0f
        for (k in 0 until len / 2) {
          val uR = real[i + k]
          val uI = imag[i + k]
          val vIdx = i + k + len / 2
          val vR = real[vIdx] * wR - imag[vIdx] * wI
          val vI = real[vIdx] * wI + imag[vIdx] * wR
          real[i + k] = uR + vR
          imag[i + k] = uI + vI
          real[vIdx] = uR - vR
          imag[vIdx] = uI - vI
          val nextWR = wR * wlenR - wI * wlenI
          wI = wR * wlenI + wI * wlenR
          wR = nextWR
        }
        i += len
      }
      len = len shl 1
    }
  }

  fun setColorChannel(channel: EnvColorChannel) {
    _state.value = _state.value.copy(activeColorChannel = channel)
  }

  fun toggleRecording() {
    _state.value = _state.value.copy(isRecording = !_state.value.isRecording)
  }

  fun dropObservationPin(category: EnvPinCategory, customNote: String = "") {
    val s = _state.value
    val lastTrail = synchronized(trail) { trail.lastOrNull() }
    val east = lastTrail?.eastMeters ?: 0f
    val up = lastTrail?.upMeters ?: s.relativeElevationGainM
    val north = lastTrail?.northMeters ?: 0f
    val ts = SimpleDateFormat("HH:mm:ss", Locale.US).format(Date())

    val pin = EnvObservationPin(
      id = nextPinId++,
      category = category,
      note = customNote.ifBlank {
        if (category == EnvPinCategory.GEOLOGY) {
          "Strike ${s.rockStrikeDeg}° / Dip ${s.rockDipDeg}°"
        } else {
          s.acousticClassification
        }
      },
      timestampLabel = ts,
      eastMeters = east,
      upMeters = up,
      northMeters = north,
      latitude = s.latitude,
      longitude = s.longitude,
      elevationMeters = if (s.fusedElevationMeters.isFinite()) s.fusedElevationMeters else 0f,
      strikeDeg = s.rockStrikeDeg,
      dipDeg = s.rockDipDeg,
      geomagUt = s.geomagTotalUt,
      cellDbm = s.cellDbm,
      dominantAcoustic = s.acousticClassification
    )
    synchronized(pins) {
      pins.add(pin)
    }
    // Also ensure at least one anchor point in trail so 3D canvas displays immediately even if standing still
    synchronized(trail) {
      if (trail.isEmpty()) {
        trail.add(
          EnvTrailPoint(
            eastMeters = east,
            upMeters = up,
            northMeters = north,
            latitude = s.latitude,
            longitude = s.longitude,
            fusedElevationMeters = if (s.fusedElevationMeters.isFinite()) s.fusedElevationMeters else 0f,
            cellDbm = s.cellDbm,
            gnssCn0 = s.gnssTop4Cn0,
            geomagUt = s.geomagTotalUt,
            hydroBioScore = maxOf(s.hydroFlowPct, s.bioAvianPct).toFloat(),
            timestampMs = System.currentTimeMillis()
          )
        )
      }
    }
    _state.value = s.copy(
      pins = synchronized(pins) { pins.toList() },
      trailPoints = synchronized(trail) { trail.toList() },
      statusBanner = "Pinned ${category.tag}: ${pin.note}"
    )
  }

  fun resetTrail() {
    synchronized(trail) { trail.clear() }
    synchronized(pins) { pins.clear() }
    anchorLat = curLat
    anchorLon = curLon
    anchorElevM = Float.NaN
    totalDistM = 0f
    _state.value = _state.value.copy(
      trailPoints = emptyList(),
      pins = emptyList(),
      totalDistanceWalkedM = 0f,
      relativeElevationGainM = 0f,
      statusBanner = "Reset outdoor trail & elevation origin"
    )
  }

  fun clearBanner() {
    _state.value = _state.value.copy(statusBanner = null)
  }

  fun saveSurvey(customLabel: String) {
    scope.launch(Dispatchers.IO) {
      try {
        val now = Date()
        val id = SimpleDateFormat("yyyy-MM-dd_HH-mm-ss", Locale.US).format(now)
        val ts = SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(now)
        val trailCopy = synchronized(trail) { trail.toList() }
        val pinsCopy = synchronized(pins) { pins.toList() }

        val root = JSONObject().apply {
          put("id", id)
          put("timestamp", ts)
          put("label", customLabel.trim().take(64))
          put("distanceM", totalDistM)
          put("trailCount", trailCopy.size)
          put("pinCount", pinsCopy.size)
          val arrPts = JSONArray()
          for (p in trailCopy) {
            arrPts.put(
              JSONObject().apply {
                put("e", p.eastMeters); put("u", p.upMeters); put("n", p.northMeters)
                put("lat", p.latitude); put("lon", p.longitude); put("elev", p.fusedElevationMeters)
                put("cell", if (p.cellDbm.isFinite()) p.cellDbm else -999f)
                put("gnss", if (p.gnssCn0.isFinite()) p.gnssCn0 else -999f)
                put("mag", if (p.geomagUt.isFinite()) p.geomagUt else -999f)
                put("hb", p.hydroBioScore)
              }
            )
          }
          put("trail", arrPts)
        }
        File(surveysDir, "$id.json").writeText(root.toString())
        refreshSavedSurveys()
        _state.value = _state.value.copy(statusBanner = "Saved ENV survey ($id)")
      } catch (t: Throwable) {
        TricorderDiagnostics.error("EnvSave", "Failed saving ENV survey", t)
      }
    }
  }

  private fun refreshSavedSurveys() {
    scope.launch(Dispatchers.IO) {
      val list = surveysDir.listFiles { f -> f.name.endsWith(".json") }
        ?.sortedByDescending { it.name }
        ?.mapNotNull { f ->
          try {
            val j = JSONObject(f.readText())
            SavedEnvSurveySummary(
              id = j.getString("id"),
              timestampLabel = j.getString("timestamp"),
              customLabel = j.optString("label", ""),
              trailPointCount = j.optInt("trailCount", 0),
              pinCount = j.optInt("pinCount", 0),
              distanceMeters = j.optDouble("distanceM", 0.0).toFloat()
            )
          } catch (_: Throwable) {
            null
          }
        } ?: emptyList()
      _state.value = _state.value.copy(savedSurveys = list)
    }
  }

  fun exportGpxAndCsv(activityContext: Context) {
    scope.launch {
      try {
        val files = withContext(Dispatchers.IO) {
          val tag = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
          val exportDir = File(activityContext.cacheDir, "exports").apply { mkdirs() }
          val gpxFile = File(exportDir, "tricorder_env_$tag.gpx")
          val csvFile = File(exportDir, "tricorder_env_$tag.csv")

          val trailSnap = synchronized(trail) { trail.toList() }
          val pinSnap = synchronized(pins) { pins.toList() }

          gpxFile.writeText(
            buildString {
              appendLine("""<?xml version="1.0" encoding="UTF-8"?>""")
              appendLine("""<gpx version="1.1" creator="Tricorder Environmental">""")
              for (p in pinSnap) {
                if (p.latitude.isFinite() && p.longitude.isFinite()) {
                  appendLine("""  <wpt lat="${p.latitude}" lon="${p.longitude}">""")
                  appendLine("""    <ele>${p.elevationMeters}</ele>""")
                  appendLine("""    <name>${p.category.tag}: ${p.note}</name>""")
                  appendLine("""  </wpt>""")
                }
              }
              appendLine("  <trk><name>Tricorder Environmental Survey</name><trkseg>")
              for (t in trailSnap) {
                if (t.latitude.isFinite() && t.longitude.isFinite()) {
                  appendLine("""    <trkpt lat="${t.latitude}" lon="${t.longitude}"><ele>${t.fusedElevationMeters}</ele></trkpt>""")
                }
              }
              appendLine("  </trkseg></trk></gpx>")
            }
          )

          csvFile.writeText(
            buildString {
              appendLine("east_m,north_m,up_m,lat,lon,fused_elev_m,cell_dbm,gnss_cn0,geomag_ut,hydro_bio_pct")
              for (t in trailSnap) {
                appendLine(
                  String.format(
                    Locale.US,
                    "%.2f,%.2f,%.2f,%.6f,%.6f,%.2f,%.1f,%.1f,%.1f,%.0f",
                    t.eastMeters,
                    t.northMeters,
                    t.upMeters,
                    t.latitude,
                    t.longitude,
                    t.fusedElevationMeters,
                    t.cellDbm,
                    t.gnssCn0,
                    t.geomagUt,
                    t.hydroBioScore
                  )
                )
              }
            }
          )
          listOf(gpxFile, csvFile)
        }

        val uris = ArrayList(
          files.map {
            FileProvider.getUriForFile(activityContext, "${activityContext.packageName}.fileprovider", it)
          }
        )
        val share = Intent(Intent.ACTION_SEND_MULTIPLE).apply {
          type = "text/plain"
          putParcelableArrayListExtra(Intent.EXTRA_STREAM, uris)
          addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
        }
        activityContext.startActivity(Intent.createChooser(share, "Export GPX & CSV Trail"))
      } catch (t: Throwable) {
        _state.value = _state.value.copy(statusBanner = "Export error: ${t.message}")
      }
    }
  }

  @SuppressLint("MissingPermission")
  fun stop() {
    if (!running) return
    running = false
    fusionJob?.cancel(); fusionJob = null
    audioJob?.cancel(); audioJob = null
    sensorManager.unregisterListener(this)
    if (gnssRegistered && locationManager != null) {
      try {
        locationManager.unregisterGnssStatusCallback(gnssCallback)
        locationManager.removeUpdates(locationListener)
      } catch (_: Throwable) {
      }
      gnssRegistered = false
    }
    if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S && telephonyManager != null) {
      try {
        (telephonyCallback as? TelephonyCallback)?.let {
          telephonyManager.unregisterTelephonyCallback(it)
        }
      } catch (_: Throwable) {
      }
      telephonyCallback = null
    }
  }

  override fun onSensorChanged(event: SensorEvent) {
    when (event.sensor.type) {
      Sensor.TYPE_GRAVITY, Sensor.TYPE_ACCELEROMETER -> {
        gravityVec[0] = event.values[0]
        gravityVec[1] = event.values[1]
        gravityVec[2] = event.values[2]
        hasGravity = true
      }
      Sensor.TYPE_MAGNETIC_FIELD -> {
        magCalVec[0] = event.values[0]
        magCalVec[1] = event.values[1]
        magCalVec[2] = event.values[2]
        if (magUncalVec[0] == 0f && magUncalVec[1] == 0f) {
          System.arraycopy(magCalVec, 0, magUncalVec, 0, 3)
        }
        hasMag = true
      }
      Sensor.TYPE_MAGNETIC_FIELD_UNCALIBRATED -> {
        magUncalVec[0] = event.values[0]
        magUncalVec[1] = event.values[1]
        magUncalVec[2] = event.values[2]
      }
      Sensor.TYPE_PRESSURE -> {
        val raw = event.values[0]
        pressureFiltered = if (pressureFiltered.isNaN()) raw else (pressureFiltered * 0.85f + raw * 0.15f)
      }
      Sensor.TYPE_LIGHT -> {
        luxVal = event.values[0]
      }
    }
  }

  override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

  private fun azimuthToCardinal(deg: Int): String = when (((deg + 22) % 360) / 45) {
    0 -> "N"; 1 -> "NE"; 2 -> "E"; 3 -> "SE"
    4 -> "S"; 5 -> "SW"; 6 -> "W"; else -> "NW"
  }

  private fun hasLocationPermission(): Boolean =
    ContextCompat.checkSelfPermission(appContext, Manifest.permission.ACCESS_FINE_LOCATION) ==
      PackageManager.PERMISSION_GRANTED

  private fun hasAudioPermission(): Boolean =
    ContextCompat.checkSelfPermission(appContext, Manifest.permission.RECORD_AUDIO) ==
      PackageManager.PERMISSION_GRANTED
}
