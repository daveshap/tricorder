package com.daveshap.tricorder.ui

import android.annotation.SuppressLint
import android.opengl.GLSurfaceView
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Slider
import androidx.compose.material3.SliderDefaults
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import com.daveshap.tricorder.ar.TricorderGlRenderer
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.ScientificColorMap
import com.daveshap.tricorder.model.SensorLayer
import com.daveshap.tricorder.model.TricorderUiState
import com.daveshap.tricorder.model.ViewMode
import java.util.Locale
import kotlinx.coroutines.delay

private val HudBg = Color(0xCC070C14)
private val HudBorder = Color(0x5529D9FF)
private val AccentCyan = Color(0xFF29D9FF)
private val AccentAmber = Color(0xFFFFB74D)
private val AccentGreen = Color(0xFF4ADE80)
private val AccentRed = Color(0xFFFF5252)
private val TextPrimary = Color(0xFFEBF6FF)
private val TextDim = Color(0xFF8AA4BC)

@SuppressLint("ClickableViewAccessibility")
@Composable
fun TricorderScreen(
  state: TricorderUiState,
  renderer: TricorderGlRenderer,
  onGlSurfaceCreated: (GLSurfaceView) -> Unit,
  onSetViewMode: (ViewMode) -> Unit,
  onSetLayer: (SensorLayer) -> Unit,
  onSelectWifiBssid: (String?) -> Unit,
  onToggleRecord: () -> Unit,
  onToggleStructure: () -> Unit,
  onToggleSensors: () -> Unit,
  onToggleSlice: () -> Unit,
  onSetSliceCeiling: (Float) -> Unit,
  onRecenterDollhouse: () -> Unit,
  onClearMap: () -> Unit,
  onExportPly: () -> Unit,
  onDismissMessage: () -> Unit
) {
  var showWifiPicker by remember { mutableStateOf(false) }

  // Keep renderer flags synced with Compose state
  LaunchedEffect(
    state.viewMode,
    state.activeLayer,
    state.selectedWifiBssid,
    state.isRecording,
    state.showStructure,
    state.showSensors,
    state.sliceEnabled,
    state.sliceCeilingMeters
  ) {
    renderer.viewMode = state.viewMode
    renderer.activeLayer = state.activeLayer
    renderer.selectedWifiBssid = state.selectedWifiBssid
    renderer.isRecording = state.isRecording
    renderer.showStructure = state.showStructure
    renderer.showSensors = state.showSensors
    renderer.sliceEnabled = state.sliceEnabled
    renderer.sliceCeilingMeters = state.sliceCeilingMeters
  }

  LaunchedEffect(state.exportMessage) {
    if (state.exportMessage != null) {
      delay(3500L)
      onDismissMessage()
    }
  }

  Box(modifier = Modifier.fillMaxSize().background(Color(0xFF05080F))) {
    // 1. Fullscreen 60 FPS OpenGL ES 3.0 AR / 3D Dollhouse Viewport
    AndroidView(
      modifier = Modifier.fillMaxSize(),
      factory = { context ->
        GLSurfaceView(context).apply {
          preserveEGLContextOnPause = true
          setEGLContextClientVersion(3)
          setEGLConfigChooser(8, 8, 8, 8, 16, 0)
          setRenderer(renderer)
          renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY

          var prevX = 0f
          var prevY = 0f
          var prevFocusX = 0f
          var prevFocusY = 0f

          val scaleDetector = ScaleGestureDetector(
            context,
            object : ScaleGestureDetector.SimpleOnScaleGestureListener() {
              override fun onScaleBegin(detector: ScaleGestureDetector): Boolean {
                prevFocusX = detector.focusX
                prevFocusY = detector.focusY
                return true
              }

              override fun onScale(detector: ScaleGestureDetector): Boolean {
                val dx = detector.focusX - prevFocusX
                val dy = detector.focusY - prevFocusY
                prevFocusX = detector.focusX
                prevFocusY = detector.focusY
                renderer.orbitCamera.onPinchAndPan(detector.scaleFactor, dx, dy)
                return true
              }
            }
          )

          setOnTouchListener { _, event ->
            if (renderer.viewMode != ViewMode.DOLLHOUSE_3D) return@setOnTouchListener false
            scaleDetector.onTouchEvent(event)
            if (!scaleDetector.isInProgress && event.pointerCount == 1) {
              when (event.actionMasked) {
                MotionEvent.ACTION_DOWN -> {
                  prevX = event.x
                  prevY = event.y
                }
                MotionEvent.ACTION_MOVE -> {
                  val dx = event.x - prevX
                  val dy = event.y - prevY
                  prevX = event.x
                  prevY = event.y
                  renderer.orbitCamera.onOrbitDrag(dx, dy)
                }
              }
            }
            true
          }

          onGlSurfaceCreated(this)
        }
      }
    )

    // 2. Top Telemetry Header (Pose, Voxel Counts, 6-Channel Live Instrument Readout)
    Column(
      modifier = Modifier
        .align(Alignment.TopCenter)
        .fillMaxWidth()
        .statusBarsPadding()
        .padding(horizontal = 10.dp, vertical = 6.dp)
    ) {
      TopStatusCard(state = state)

      Spacer(modifier = Modifier.height(6.dp))

      LiveSensorReadoutGrid(
        sensors = state.sensors,
        activeLayer = state.activeLayer,
        selectedWifiBssid = state.selectedWifiBssid,
        onTapLayer = { layer ->
          onSetLayer(layer)
          if (layer == SensorLayer.WIFI) {
            showWifiPicker = !showWifiPicker
          } else {
            showWifiPicker = false
          }
        }
      )

      if (showWifiPicker && state.activeLayer == SensorLayer.WIFI && state.sensors.topWifiNetworks.isNotEmpty()) {
        Spacer(modifier = Modifier.height(6.dp))
        WifiBssidFilterBar(
          networks = state.sensors.topWifiNetworks,
          selectedBssid = state.selectedWifiBssid,
          onSelect = {
            onSelectWifiBssid(it)
            showWifiPicker = false
          }
        )
      }

      if (state.exportMessage != null) {
        Spacer(modifier = Modifier.height(6.dp))
        Box(
          modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(8.dp))
            .background(Color(0xDD10263A))
            .border(1.dp, AccentCyan, RoundedCornerShape(8.dp))
            .padding(horizontal = 12.dp, vertical = 8.dp)
        ) {
          Text(
            text = state.exportMessage,
            color = TextPrimary,
            fontSize = 12.sp,
            fontFamily = FontFamily.Monospace
          )
        }
      }
    }

    // 3. Bottom Control Deck (Colorbar Legend, Height Slice Slider, Mode & Export Controls)
    Column(
      modifier = Modifier
        .align(Alignment.BottomCenter)
        .fillMaxWidth()
        .navigationBarsPadding()
        .padding(horizontal = 10.dp, vertical = 8.dp)
    ) {
      if (state.sliceEnabled) {
        SliceControlBar(
          sliceMeters = state.sliceCeilingMeters,
          onChange = onSetSliceCeiling
        )
        Spacer(modifier = Modifier.height(6.dp))
      }

      TurboColorScaleLegend(layer = state.activeLayer)

      Spacer(modifier = Modifier.height(6.dp))

      // Layer Selector Strip
      Row(
        modifier = Modifier
          .fillMaxWidth()
          .horizontalScroll(rememberScrollState()),
        horizontalArrangement = Arrangement.spacedBy(6.dp)
      ) {
        SensorLayer.entries.forEach { layer ->
          val active = state.activeLayer == layer
          HudChip(
            label = layer.shortLabel,
            active = active,
            accent = AccentCyan,
            onClick = { onSetLayer(layer) }
          )
        }
      }

      Spacer(modifier = Modifier.height(6.dp))

      // Primary Action Row
      Row(
        modifier = Modifier
          .fillMaxWidth()
          .clip(RoundedCornerShape(12.dp))
          .background(HudBg)
          .border(1.dp, HudBorder, RoundedCornerShape(12.dp))
          .padding(horizontal = 8.dp, vertical = 8.dp),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically
      ) {
        HudChip(
          label = if (state.viewMode == ViewMode.AR_XRAY) "3D MAP" else "AR LIVE",
          active = state.viewMode == ViewMode.DOLLHOUSE_3D,
          accent = AccentAmber,
          onClick = {
            onSetViewMode(
              if (state.viewMode == ViewMode.AR_XRAY) ViewMode.DOLLHOUSE_3D else ViewMode.AR_XRAY
            )
          }
        )

        HudChip(
          label = if (state.isRecording) "REC ●" else "PAUSED",
          active = state.isRecording,
          accent = if (state.isRecording) AccentGreen else AccentRed,
          onClick = onToggleRecord
        )

        HudChip(
          label = "WALLS",
          active = state.showStructure,
          accent = AccentCyan,
          onClick = onToggleStructure
        )

        HudChip(
          label = "SLICE",
          active = state.sliceEnabled,
          accent = AccentAmber,
          onClick = onToggleSlice
        )

        if (state.viewMode == ViewMode.DOLLHOUSE_3D) {
          HudChip(
            label = "CENTER",
            active = false,
            accent = AccentCyan,
            onClick = onRecenterDollhouse
          )
        }

        HudChip(
          label = "PLY ↗",
          active = false,
          accent = AccentCyan,
          onClick = onExportPly
        )

        HudChip(
          label = "CLR",
          active = false,
          accent = AccentRed,
          onClick = onClearMap
        )
      }
    }
  }
}

@Composable
private fun TopStatusCard(state: TricorderUiState) {
  Row(
    modifier = Modifier
      .fillMaxWidth()
      .clip(RoundedCornerShape(10.dp))
      .background(HudBg)
      .border(1.dp, HudBorder, RoundedCornerShape(10.dp))
      .padding(horizontal = 10.dp, vertical = 7.dp),
    horizontalArrangement = Arrangement.SpaceBetween,
    verticalAlignment = Alignment.CenterVertically
  ) {
    Column {
      Row(verticalAlignment = Alignment.CenterVertically) {
        Box(
          modifier = Modifier
            .width(8.dp)
            .height(8.dp)
            .clip(RoundedCornerShape(4.dp))
            .background(if (state.isTracking) AccentGreen else AccentAmber)
        )
        Spacer(modifier = Modifier.width(6.dp))
        Text(
          text = "TRICORDER // ${state.trackingStatus}",
          color = TextPrimary,
          fontSize = 11.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace
        )
      }
      Text(
        text = String.format(
          Locale.US,
          "XYZ: (%+.2f, %+.2f, %+.2f)m  •  %s",
          state.poseX,
          state.poseY,
          state.poseZ,
          state.depthModeLabel
        ),
        color = TextDim,
        fontSize = 10.sp,
        fontFamily = FontFamily.Monospace
      )
    }

    Column(horizontalAlignment = Alignment.End) {
      Text(
        text = "${state.structuralPointCount / 1000}.${(state.structuralPointCount % 1000) / 100}k pts",
        color = AccentCyan,
        fontSize = 11.sp,
        fontWeight = FontWeight.Bold,
        fontFamily = FontFamily.Monospace
      )
      Text(
        text = "${state.sensorVoxelCount} vox",
        color = AccentAmber,
        fontSize = 10.sp,
        fontFamily = FontFamily.Monospace
      )
    }
  }
}

@Composable
private fun LiveSensorReadoutGrid(
  sensors: LiveSensorSnapshot,
  activeLayer: SensorLayer,
  selectedWifiBssid: String?,
  onTapLayer: (SensorLayer) -> Unit
) {
  val wifiVal = if (selectedWifiBssid != null) {
    sensors.wifiByBssid[selectedWifiBssid]?.let { "${it.toInt()} dBm" } ?: "-- dBm"
  } else if (sensors.wifiRssiDbm.isFinite()) {
    "${sensors.wifiRssiDbm.toInt()} dBm"
  } else {
    "-- dBm"
  }
  val wifiSub = when {
    selectedWifiBssid != null -> "Filter ${selectedWifiBssid.takeLast(8)}"
    sensors.wifiConnectedSsid.isNotBlank() -> "${sensors.wifiConnectedSsid} (${sensors.wifiApCount} APs)"
    else -> "${sensors.wifiApCount} APs (tap filter)"
  }

  val bleVal = if (sensors.bleStrongestDbm.isFinite()) "${sensors.bleStrongestDbm.toInt()} dBm" else "-- dBm"
  val bleSub = "${sensors.bleActiveDevices} dev • ${sensors.blePacketsPerSec} pkt/s"

  val emfVal = if (sensors.emfMagnitudeUt.isFinite()) {
    String.format(Locale.US, "%.1f μT", sensors.emfMagnitudeUt)
  } else {
    "-- μT"
  }
  val emfSub = String.format(
    Locale.US,
    "B(%+.0f,%+.0f,%+.0f)",
    sensors.emfSensorBx,
    sensors.emfSensorBy,
    sensors.emfSensorBz
  )

  val luxVal = if (sensors.lux.isFinite()) String.format(Locale.US, "%.0f lx", sensors.lux) else "-- lx"
  val luxSub = "Front Photometer"

  val baroVal = if (sensors.pressureHpa.isFinite()) {
    String.format(Locale.US, "%.2f hPa", sensors.pressureHpa)
  } else {
    "-- hPa"
  }
  val baroDelta = if (sensors.pressureHpa.isFinite() && sensors.baselinePressureHpa.isFinite()) {
    String.format(Locale.US, "Δ %+.2f hPa", sensors.pressureHpa - sensors.baselinePressureHpa)
  } else {
    "MEMS Baro"
  }

  val gnssVal = when {
    sensors.gnssTop4Cn0DbHz.isFinite() -> String.format(Locale.US, "%.1f dBHz", sensors.gnssTop4Cn0DbHz)
    sensors.cellularDbm.isFinite() -> "${sensors.cellularDbm.toInt()} dBm"
    else -> "-- dBHz"
  }
  val gnssSub = if (sensors.gnssSatellitesVisible > 0) {
    "GNSS ${sensors.gnssSatellitesUsed}/${sensors.gnssSatellitesVisible} sats"
  } else if (sensors.cellularDbm.isFinite()) {
    "5G/LTE RSRP"
  } else {
    "Searching sky..."
  }

  Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(4.dp)) {
      TelemetryCell(Modifier.weight(1f), "WI-FI", wifiVal, wifiSub, activeLayer == SensorLayer.WIFI) {
        onTapLayer(SensorLayer.WIFI)
      }
      TelemetryCell(Modifier.weight(1f), "BLE", bleVal, bleSub, activeLayer == SensorLayer.BLE) {
        onTapLayer(SensorLayer.BLE)
      }
      TelemetryCell(Modifier.weight(1f), "EMF 3D", emfVal, emfSub, activeLayer == SensorLayer.EMF) {
        onTapLayer(SensorLayer.EMF)
      }
    }
    Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(4.dp)) {
      TelemetryCell(Modifier.weight(1f), "LUX", luxVal, luxSub, activeLayer == SensorLayer.LUX) {
        onTapLayer(SensorLayer.LUX)
      }
      TelemetryCell(Modifier.weight(1f), "BARO", baroVal, baroDelta, activeLayer == SensorLayer.PRESSURE) {
        onTapLayer(SensorLayer.PRESSURE)
      }
      TelemetryCell(Modifier.weight(1f), "GNSS/RF", gnssVal, gnssSub, activeLayer == SensorLayer.GNSS) {
        onTapLayer(SensorLayer.GNSS)
      }
    }
  }
}

@Composable
private fun TelemetryCell(
  modifier: Modifier,
  title: String,
  value: String,
  subtitle: String,
  selected: Boolean,
  onClick: () -> Unit
) {
  Column(
    modifier = modifier
      .clip(RoundedCornerShape(8.dp))
      .background(if (selected) Color(0xDD0E2538) else HudBg)
      .border(
        width = if (selected) 1.5.dp else 1.dp,
        color = if (selected) AccentCyan else Color(0x3329D9FF),
        shape = RoundedCornerShape(8.dp)
      )
      .clickable(onClick = onClick)
      .padding(horizontal = 7.dp, vertical = 5.dp)
  ) {
    Text(
      text = title,
      color = if (selected) AccentCyan else TextDim,
      fontSize = 9.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace
    )
    Text(
      text = value,
      color = TextPrimary,
      fontSize = 12.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace,
      maxLines = 1
    )
    Text(
      text = subtitle,
      color = TextDim,
      fontSize = 8.5.sp,
      fontFamily = FontFamily.Monospace,
      maxLines = 1
    )
  }
}

@Composable
private fun WifiBssidFilterBar(
  networks: List<com.daveshap.tricorder.model.WifiNetworkSummary>,
  selectedBssid: String?,
  onSelect: (String?) -> Unit
) {
  Row(
    modifier = Modifier
      .fillMaxWidth()
      .clip(RoundedCornerShape(8.dp))
      .background(HudBg)
      .border(1.dp, AccentCyan, RoundedCornerShape(8.dp))
      .padding(6.dp)
      .horizontalScroll(rememberScrollState()),
    horizontalArrangement = Arrangement.spacedBy(6.dp)
  ) {
    HudChip(
      label = "ALL APs",
      active = selectedBssid == null,
      accent = AccentCyan,
      onClick = { onSelect(null) }
    )
    networks.forEach { net ->
      HudChip(
        label = "${net.displayLabel} ${net.rssiDbm}",
        active = selectedBssid == net.bssid,
        accent = AccentCyan,
        onClick = { onSelect(net.bssid) }
      )
    }
  }
}

@Composable
private fun TurboColorScaleLegend(layer: SensorLayer) {
  val stops = remember {
    val tmp = FloatArray(3)
    (0..12).map { i ->
      ScientificColorMap.turboRgb(i / 12f, tmp, 0)
      Color(tmp[0], tmp[1], tmp[2], 1f)
    }
  }

  Column(
    modifier = Modifier
      .fillMaxWidth()
      .clip(RoundedCornerShape(8.dp))
      .background(HudBg)
      .border(1.dp, Color(0x3329D9FF), RoundedCornerShape(8.dp))
      .padding(horizontal = 10.dp, vertical = 5.dp)
  ) {
    Row(
      modifier = Modifier.fillMaxWidth(),
      horizontalArrangement = Arrangement.SpaceBetween
    ) {
      Text(
        text = layer.legendMin,
        color = TextDim,
        fontSize = 9.sp,
        fontFamily = FontFamily.Monospace
      )
      Text(
        text = "${layer.fullTitle} (${layer.unit})",
        color = TextPrimary,
        fontSize = 9.5.sp,
        fontWeight = FontWeight.SemiBold,
        fontFamily = FontFamily.Monospace
      )
      Text(
        text = layer.legendMax,
        color = TextDim,
        fontSize = 9.sp,
        fontFamily = FontFamily.Monospace
      )
    }
    Spacer(modifier = Modifier.height(3.dp))
    Box(
      modifier = Modifier
        .fillMaxWidth()
        .height(6.dp)
        .clip(RoundedCornerShape(3.dp))
        .background(Brush.horizontalGradient(stops))
    )
  }
}

@Composable
private fun SliceControlBar(sliceMeters: Float, onChange: (Float) -> Unit) {
  Row(
    modifier = Modifier
      .fillMaxWidth()
      .clip(RoundedCornerShape(8.dp))
      .background(HudBg)
      .border(1.dp, AccentAmber, RoundedCornerShape(8.dp))
      .padding(horizontal = 10.dp, vertical = 2.dp),
    verticalAlignment = Alignment.CenterVertically
  ) {
    Text(
      text = String.format(Locale.US, "CEIL %+.2fm", sliceMeters),
      color = AccentAmber,
      fontSize = 10.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace
    )
    Spacer(modifier = Modifier.width(8.dp))
    Slider(
      value = sliceMeters,
      onValueChange = onChange,
      valueRange = -1.5f..3.5f,
      modifier = Modifier.weight(1f),
      colors = SliderDefaults.colors(
        thumbColor = AccentAmber,
        activeTrackColor = AccentAmber
      )
    )
  }
}

@Composable
private fun HudChip(
  label: String,
  active: Boolean,
  accent: Color,
  onClick: () -> Unit
) {
  Box(
    modifier = Modifier
      .clip(RoundedCornerShape(7.dp))
      .background(if (active) accent.copy(alpha = 0.24f) else Color(0x88101A28))
      .border(
        width = 1.dp,
        color = if (active) accent else Color(0x4456728C),
        shape = RoundedCornerShape(7.dp)
      )
      .clickable(onClick = onClick)
      .padding(horizontal = 9.dp, vertical = 6.dp),
    contentAlignment = Alignment.Center
  ) {
    Text(
      text = label,
      color = if (active) accent else TextPrimary,
      fontSize = 10.5.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace
    )
  }
}
