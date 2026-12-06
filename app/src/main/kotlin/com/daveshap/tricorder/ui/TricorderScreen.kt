package com.daveshap.tricorder.ui

import android.annotation.SuppressLint
import android.opengl.GLSurfaceView
import android.os.SystemClock
import android.view.MotionEvent
import android.view.ScaleGestureDetector
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.offset
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Checkbox
import androidx.compose.material3.CheckboxDefaults
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.OutlinedTextFieldDefaults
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
import com.daveshap.tricorder.diagnostics.DiagEntry
import com.daveshap.tricorder.model.CameraDriveMode
import com.daveshap.tricorder.model.CvVisualStyle
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.SavedScanSummary
import com.daveshap.tricorder.model.ScanSessionMode
import com.daveshap.tricorder.model.ScientificColorMap
import com.daveshap.tricorder.model.SensorFieldMode
import com.daveshap.tricorder.model.SensorLayer
import com.daveshap.tricorder.model.SurfaceRenderMode
import com.daveshap.tricorder.model.TricorderUiState
import com.daveshap.tricorder.model.ViewMode
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlinx.coroutines.delay

private val HudBg = Color(0xD8060B13)
private val HudBorder = Color(0x6629D9FF)
private val AccentCyan = Color(0xFF29D9FF)
private val AccentAmber = Color(0xFFFFB74D)
private val AccentGreen = Color(0xFF4ADE80)
private val AccentRed = Color(0xFFFF5252)
private val TextPrimary = Color(0xFFEBF6FF)
private val TextDim = Color(0xFF8AA4BC)

@SuppressLint("ClickableViewAccessibility", "UnusedBoxWithConstraintsScope")
@Composable
fun TricorderScreen(
  state: TricorderUiState,
  diagLogs: List<DiagEntry>,
  diagErrorCount: Int,
  renderer: TricorderGlRenderer,
  onGlSurfaceCreated: (GLSurfaceView) -> Unit,
  onSetViewMode: (ViewMode) -> Unit,
  onResetView: () -> Unit,
  onToggleCameraDriveMode: () -> Unit,
  onToggleSurfaceMode: () -> Unit,
  onToggleSensorFieldMode: () -> Unit,
  onToggleCvStyle: () -> Unit,
  onSetLayer: (SensorLayer) -> Unit,
  onSelectWifiBssid: (String?) -> Unit,
  onToggleRecord: () -> Unit,
  onStartFreshLiveScan: () -> Unit,
  onManualLockRelocalize: () -> Unit,
  onToggleStructure: () -> Unit,
  onToggleSlice: () -> Unit,
  onSetSliceCeiling: (Float) -> Unit,
  onClearMap: () -> Unit,
  onSaveScan: (label: String, includeGps: Boolean) -> Unit,
  onOpenScanReadOnly: (scanId: String) -> Unit,
  onOpenScanAndContinue: (scanId: String) -> Unit,
  onDeleteScan: (scanId: String) -> Unit,
  onExportPly: () -> Unit,
  onCopyLogs: () -> Unit,
  onShareLogs: () -> Unit,
  onClearLogs: () -> Unit,
  onDismissMessage: () -> Unit
) {
  var showWifiPicker by remember { mutableStateOf(false) }
  var showLogsDrawer by remember { mutableStateOf(false) }
  var showScansDrawer by remember { mutableStateOf(false) }

  LaunchedEffect(
    state.sessionMode,
    state.viewMode,
    state.cvStyle,
    state.surfaceMode,
    state.sensorFieldMode,
    state.activeLayer,
    state.selectedWifiBssid,
    state.isRecording,
    state.showStructure,
    state.showSensors,
    state.sliceEnabled,
    state.sliceCeilingMeters
  ) {
    renderer.sessionMode = state.sessionMode
    renderer.viewMode = state.viewMode
    renderer.cvStyle = state.cvStyle
    renderer.surfaceMode = state.surfaceMode
    renderer.sensorFieldMode = state.sensorFieldMode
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

  BoxWithConstraints(modifier = Modifier.fillMaxSize().background(Color(0xFF060911))) {
    val fullW = maxWidth
    val fullH = maxHeight

    // 1. OpenGL ES 3.0 Surface (GPU VBOs + 30 FPS Pacer + Pointer-Safe Multi-Touch)
    AndroidView(
      modifier = Modifier.fillMaxSize(),
      factory = { context ->
        GLSurfaceView(context).apply {
          preserveEGLContextOnPause = true
          setEGLContextClientVersion(3)
          setEGLConfigChooser(8, 8, 8, 8, 16, 0)
          setRenderer(renderer)
          renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY

          var activePointerId = MotionEvent.INVALID_POINTER_ID
          var prevX = 0f
          var prevY = 0f
          var prevMoveMs = 0L
          var prevFocusX = 0f
          var prevFocusY = 0f
          var gestureInMapZone = false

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

          setOnTouchListener { view, event ->
            val effectiveMode = if (renderer.sessionMode == ScanSessionMode.READ_ONLY_REVIEW) {
              ViewMode.DOLLHOUSE_3D
            } else {
              renderer.viewMode
            }
            if (effectiveMode == ViewMode.AR_XRAY) return@setOnTouchListener false

            when (event.actionMasked) {
              MotionEvent.ACTION_DOWN -> {
                val yFracFromTop = event.y / view.height.coerceAtLeast(1).toFloat()
                val mapTopFromTop = 1f - TricorderGlRenderer.SPLIT_MAP_TOP_FRAC
                val mapBotFromTop = 1f - TricorderGlRenderer.SPLIT_MAP_BOTTOM_FRAC
                gestureInMapZone = (effectiveMode == ViewMode.DOLLHOUSE_3D) ||
                  (yFracFromTop in mapTopFromTop..mapBotFromTop)
                if (gestureInMapZone) {
                  activePointerId = event.getPointerId(0)
                  prevX = event.x
                  prevY = event.y
                  prevMoveMs = SystemClock.elapsedRealtime()
                  renderer.orbitCamera.onTouchBegin()
                }
              }

              MotionEvent.ACTION_POINTER_DOWN -> {
                if (gestureInMapZone && event.pointerCount > 0) {
                  activePointerId = event.getPointerId(0)
                  prevX = event.getX(0)
                  prevY = event.getY(0)
                  prevMoveMs = SystemClock.elapsedRealtime()
                }
              }

              MotionEvent.ACTION_POINTER_UP -> {
                if (gestureInMapZone) {
                  val liftedIdx = event.actionIndex
                  val liftedId = event.getPointerId(liftedIdx)
                  if (liftedId == activePointerId) {
                    val newIdx = if (liftedIdx == 0) 1 else 0
                    if (newIdx < event.pointerCount) {
                      activePointerId = event.getPointerId(newIdx)
                      prevX = event.getX(newIdx)
                      prevY = event.getY(newIdx)
                      prevMoveMs = SystemClock.elapsedRealtime()
                    }
                  } else {
                    val idx = event.findPointerIndex(activePointerId)
                    if (idx >= 0) {
                      prevX = event.getX(idx)
                      prevY = event.getY(idx)
                      prevMoveMs = SystemClock.elapsedRealtime()
                    }
                  }
                }
              }

              MotionEvent.ACTION_MOVE -> {
                if (gestureInMapZone) {
                  scaleDetector.onTouchEvent(event)
                  if (!scaleDetector.isInProgress && event.pointerCount == 1) {
                    val idx = event.findPointerIndex(activePointerId)
                    if (idx >= 0) {
                      val x = event.getX(idx)
                      val y = event.getY(idx)
                      val now = SystemClock.elapsedRealtime()
                      val dt = ((now - prevMoveMs) * 0.001f).coerceIn(0.005f, 0.08f)
                      val dx = x - prevX
                      val dy = y - prevY
                      prevX = x
                      prevY = y
                      prevMoveMs = now
                      renderer.orbitCamera.onOrbitDrag(dx, dy, dt)
                    }
                  }
                }
              }

              MotionEvent.ACTION_UP, MotionEvent.ACTION_CANCEL -> {
                if (gestureInMapZone) {
                  renderer.orbitCamera.onTouchEnd()
                }
                activePointerId = MotionEvent.INVALID_POINTER_ID
                gestureInMapZone = false
              }
            }

            if (gestureInMapZone && event.actionMasked != MotionEvent.ACTION_MOVE) {
              scaleDetector.onTouchEvent(event)
            }
            gestureInMapZone
          }

          onGlSurfaceCreated(this)
        }
      }
    )

    // 2. Dual-Viewport Instrument Frames (when in SPLIT_DUAL and not Read-Only Review)
    if (state.viewMode == ViewMode.SPLIT_DUAL && state.sessionMode != ScanSessionMode.READ_ONLY_REVIEW) {
      val cvTop = fullH * (1f - TricorderGlRenderer.SPLIT_CV_TOP_FRAC)
      val cvHeight = fullH * (TricorderGlRenderer.SPLIT_CV_TOP_FRAC - TricorderGlRenderer.SPLIT_CV_BOTTOM_FRAC)
      val mapTop = fullH * (1f - TricorderGlRenderer.SPLIT_MAP_TOP_FRAC)
      val mapHeight = fullH * (TricorderGlRenderer.SPLIT_MAP_TOP_FRAC - TricorderGlRenderer.SPLIT_MAP_BOTTOM_FRAC)
      val sidePad = fullW * 0.025f

      Box(
        modifier = Modifier
          .offset(x = sidePad, y = cvTop)
          .width(fullW - sidePad * 2)
          .height(cvHeight)
          .border(1.dp, AccentGreen.copy(alpha = 0.55f), RoundedCornerShape(6.dp))
      ) {
        Row(
          modifier = Modifier
            .fillMaxWidth()
            .background(Color(0xA6040A0E))
            .padding(horizontal = 8.dp, vertical = 4.dp),
          horizontalArrangement = Arrangement.SpaceBetween,
          verticalAlignment = Alignment.CenterVertically
        ) {
          Text(
            text = String.format(
              Locale.US,
              "CV // %d CORNERS • %d FPS (%.1fms)",
              state.cvFeatureCount,
              state.renderFps,
              state.frameTimeMs
            ),
            color = AccentGreen,
            fontSize = 9.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace
          )
          Row(horizontalArrangement = Arrangement.spacedBy(5.dp)) {
            MiniPaneButton(
              label = if (state.cvStyle == CvVisualStyle.PHOSPHOR_GREEN) "PHOSPHOR" else "RGB",
              accent = AccentGreen,
              onClick = onToggleCvStyle
            )
            MiniPaneButton(
              label = "⤢ FULL",
              accent = AccentCyan,
              onClick = { onSetViewMode(ViewMode.AR_XRAY) }
            )
          }
        }
      }

      Box(
        modifier = Modifier
          .offset(x = sidePad, y = mapTop)
          .width(fullW - sidePad * 2)
          .height(mapHeight)
          .border(1.dp, AccentCyan.copy(alpha = 0.60f), RoundedCornerShape(6.dp))
      ) {
        Row(
          modifier = Modifier
            .fillMaxWidth()
            .background(Color(0xA6050B14))
            .padding(horizontal = 8.dp, vertical = 4.dp),
          horizontalArrangement = Arrangement.SpaceBetween,
          verticalAlignment = Alignment.CenterVertically
        ) {
          Text(
            text = "3D // ${state.structuralPointCount} VOX • LOD ${state.lodScalePct}%",
            color = AccentCyan,
            fontSize = 9.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace
          )
          Row(horizontalArrangement = Arrangement.spacedBy(4.dp)) {
            if (state.sessionMode == ScanSessionMode.LIVE_SCANNING) {
              MiniPaneButton(
                label = state.cameraDriveMode.label,
                accent = if (state.cameraDriveMode == CameraDriveMode.CHASE_LAKITU) AccentGreen else AccentAmber,
                onClick = onToggleCameraDriveMode
              )
            }
            MiniPaneButton(
              label = state.surfaceMode.label,
              accent = AccentCyan,
              onClick = onToggleSurfaceMode
            )
            MiniPaneButton(
              label = "⤢ FULL",
              accent = AccentAmber,
              onClick = { onSetViewMode(ViewMode.DOLLHOUSE_3D) }
            )
          }
        }
      }
    }

    // 3. Top Header + Read-Only / Relocalization Banner
    Column(
      modifier = Modifier
        .align(Alignment.TopCenter)
        .fillMaxWidth()
        .statusBarsPadding()
        .padding(horizontal = 10.dp, vertical = 4.dp)
    ) {
      TopStatusCard(
        state = state,
        diagErrorCount = diagErrorCount,
        onOpenScans = { showScansDrawer = true },
        onOpenLogs = { showLogsDrawer = true }
      )

      if (state.sessionMode == ScanSessionMode.READ_ONLY_REVIEW) {
        Spacer(modifier = Modifier.height(4.dp))
        Row(
          modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(8.dp))
            .background(Color(0xE60B2239))
            .border(1.dp, AccentCyan, RoundedCornerShape(8.dp))
            .padding(horizontal = 10.dp, vertical = 6.dp),
          horizontalArrangement = Arrangement.SpaceBetween,
          verticalAlignment = Alignment.CenterVertically
        ) {
          Column(modifier = Modifier.weight(1f)) {
            Text(
              text = "CLOSED SCAN (READ-ONLY) • ${state.renderFps} FPS",
              color = AccentCyan,
              fontSize = 10.sp,
              fontWeight = FontWeight.Bold,
              fontFamily = FontFamily.Monospace
            )
            Text(
              text = "${state.activeScanTitle ?: "Saved Scan"} • Camera & sensors off",
              color = TextDim,
              fontSize = 9.sp,
              fontFamily = FontFamily.Monospace,
              maxLines = 1
            )
          }
          HudChip("NEW LIVE SCAN ▶", true, AccentGreen, onStartFreshLiveScan)
        }
      } else if (state.sessionMode == ScanSessionMode.RELOCALIZING_PARTICLES) {
        Spacer(modifier = Modifier.height(4.dp))
        Row(
          modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(8.dp))
            .background(Color(0xE6291D06))
            .border(1.dp, AccentAmber, RoundedCornerShape(8.dp))
            .padding(horizontal = 10.dp, vertical = 6.dp),
          horizontalArrangement = Arrangement.SpaceBetween,
          verticalAlignment = Alignment.CenterVertically
        ) {
          Column(modifier = Modifier.weight(1f)) {
            Text(
              text = "PARTICLE FILTER RELOCALIZING (${state.relocalizeProgressPct}%)",
              color = AccentAmber,
              fontSize = 10.sp,
              fontWeight = FontWeight.Bold,
              fontFamily = FontFamily.Monospace
            )
            Text(
              text = "Walk 2-3 steps & aim at walls/corners until gold dots lock",
              color = TextPrimary,
              fontSize = 8.5.sp,
              fontFamily = FontFamily.Monospace
            )
          }
          HudChip("LOCK HERE", true, AccentAmber, onManualLockRelocalize)
        }
      } else {
        Spacer(modifier = Modifier.height(4.dp))
        LiveSensorReadoutGrid(
          sensors = state.sensors,
          activeLayer = state.activeLayer,
          selectedWifiBssid = state.selectedWifiBssid,
          onTapLayer = { layer ->
            onSetLayer(layer)
            showWifiPicker = if (layer == SensorLayer.WIFI) !showWifiPicker else false
          }
        )
      }

      if (showWifiPicker && state.activeLayer == SensorLayer.WIFI && state.sensors.topWifiNetworks.isNotEmpty()) {
        Spacer(modifier = Modifier.height(4.dp))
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
        Spacer(modifier = Modifier.height(4.dp))
        Box(
          modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(8.dp))
            .background(Color(0xEE10263A))
            .border(1.dp, AccentCyan, RoundedCornerShape(8.dp))
            .padding(horizontal = 12.dp, vertical = 6.dp)
        ) {
          Text(
            text = state.exportMessage,
            color = TextPrimary,
            fontSize = 11.sp,
            fontFamily = FontFamily.Monospace
          )
        }
      }
    }

    // 4. Bottom Control Deck
    Column(
      modifier = Modifier
        .align(Alignment.BottomCenter)
        .fillMaxWidth()
        .navigationBarsPadding()
        .padding(horizontal = 10.dp, vertical = 6.dp)
    ) {
      if (state.sliceEnabled) {
        SliceControlBar(
          sliceMeters = state.sliceCeilingMeters,
          onChange = onSetSliceCeiling
        )
        Spacer(modifier = Modifier.height(4.dp))
      }

      TurboColorScaleLegend(
        layer = state.activeLayer,
        fieldMode = state.sensorFieldMode,
        onToggleFieldMode = onToggleSensorFieldMode
      )

      Spacer(modifier = Modifier.height(5.dp))

      Row(
        modifier = Modifier
          .fillMaxWidth()
          .horizontalScroll(rememberScrollState()),
        horizontalArrangement = Arrangement.spacedBy(5.dp)
      ) {
        SensorLayer.entries.forEach { layer ->
          HudChip(
            label = layer.shortLabel,
            active = state.activeLayer == layer,
            accent = AccentCyan,
            onClick = { onSetLayer(layer) }
          )
        }
        HudChip(
          label = "SURF:${state.surfaceMode.label}",
          active = state.surfaceMode == SurfaceRenderMode.SOLID_MESH,
          accent = AccentGreen,
          onClick = onToggleSurfaceMode
        )
        HudChip(
          label = state.sensorFieldMode.label,
          active = state.sensorFieldMode == SensorFieldMode.IMPUTED_HEATMAP,
          accent = AccentAmber,
          onClick = onToggleSensorFieldMode
        )
      }

      Spacer(modifier = Modifier.height(5.dp))

      Row(
        modifier = Modifier
          .fillMaxWidth()
          .clip(RoundedCornerShape(10.dp))
          .background(HudBg)
          .border(1.dp, HudBorder, RoundedCornerShape(10.dp))
          .padding(horizontal = 6.dp, vertical = 6.dp)
          .horizontalScroll(rememberScrollState()),
        horizontalArrangement = Arrangement.spacedBy(5.dp),
        verticalAlignment = Alignment.CenterVertically
      ) {
        if (state.sessionMode != ScanSessionMode.READ_ONLY_REVIEW) {
          HudChip(
            label = state.viewMode.label,
            active = true,
            accent = AccentAmber,
            onClick = {
              val next = when (state.viewMode) {
                ViewMode.SPLIT_DUAL -> ViewMode.DOLLHOUSE_3D
                ViewMode.DOLLHOUSE_3D -> ViewMode.AR_XRAY
                ViewMode.AR_XRAY -> ViewMode.SPLIT_DUAL
              }
              onSetViewMode(next)
            }
          )
        }

        // Persistent Reset View Button!
        HudChip(
          label = "⟳ VIEW",
          active = false,
          accent = AccentCyan,
          onClick = onResetView
        )

        if (state.sessionMode == ScanSessionMode.LIVE_SCANNING) {
          HudChip(
            label = if (state.isRecording) "REC ●" else "PAUSED",
            active = state.isRecording,
            accent = if (state.isRecording) AccentGreen else AccentRed,
            onClick = onToggleRecord
          )
        } else if (state.sessionMode == ScanSessionMode.READ_ONLY_REVIEW) {
          HudChip(
            label = "NEW SCAN ▶",
            active = true,
            accent = AccentGreen,
            onClick = onStartFreshLiveScan
          )
        }

        HudChip(
          label = "SCANS",
          active = false,
          accent = AccentGreen,
          onClick = { showScansDrawer = true }
        )

        HudChip(
          label = "SLICE",
          active = state.sliceEnabled,
          accent = AccentAmber,
          onClick = onToggleSlice
        )

        HudChip(
          label = "WALLS",
          active = state.showStructure,
          accent = AccentCyan,
          onClick = onToggleStructure
        )

        HudChip(
          label = "PLY ↗",
          active = false,
          accent = AccentCyan,
          onClick = onExportPly
        )

        if (state.sessionMode == ScanSessionMode.LIVE_SCANNING) {
          HudChip(
            label = "CLR",
            active = false,
            accent = AccentRed,
            onClick = onClearMap
          )
        }
      }
    }

    if (showScansDrawer) {
      ScansManagerOverlay(
        savedScans = state.savedScans,
        isReadOnlyMode = state.sessionMode == ScanSessionMode.READ_ONLY_REVIEW,
        hasGpsFix = state.sensors.latitude.isFinite() && state.sensors.longitude.isFinite(),
        currentStructCount = state.structuralPointCount,
        currentSensorCount = state.sensorVoxelCount,
        onSave = onSaveScan,
        onOpenReadOnly = { id ->
          onOpenScanReadOnly(id)
          showScansDrawer = false
        },
        onOpenAndContinue = { id ->
          onOpenScanAndContinue(id)
          showScansDrawer = false
        },
        onDelete = onDeleteScan,
        onClose = { showScansDrawer = false }
      )
    }

    if (showLogsDrawer) {
      DiagnosticsDrawerOverlay(
        logs = diagLogs,
        onCopy = onCopyLogs,
        onShare = onShareLogs,
        onClear = onClearLogs,
        onClose = { showLogsDrawer = false }
      )
    }
  }
}

@Composable
private fun ScansManagerOverlay(
  savedScans: List<SavedScanSummary>,
  isReadOnlyMode: Boolean,
  hasGpsFix: Boolean,
  currentStructCount: Int,
  currentSensorCount: Int,
  onSave: (String, Boolean) -> Unit,
  onOpenReadOnly: (String) -> Unit,
  onOpenAndContinue: (String) -> Unit,
  onDelete: (String) -> Unit,
  onClose: () -> Unit
) {
  var customLabel by remember { mutableStateOf("") }
  var includeGps by remember { mutableStateOf(false) }
  val previewTimestamp = remember {
    SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(Date())
  }

  Box(
    modifier = Modifier
      .fillMaxSize()
      .background(Color(0xF2040810))
      .statusBarsPadding()
      .navigationBarsPadding()
      .padding(12.dp)
  ) {
    Column(modifier = Modifier.fillMaxSize()) {
      Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically
      ) {
        Text(
          text = "3D SCAN LIBRARY",
          color = AccentCyan,
          fontSize = 14.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace
        )
        HudChip("CLOSE ✕", true, AccentGreen, onClose)
      }

      Spacer(modifier = Modifier.height(10.dp))

      if (!isReadOnlyMode) {
        Column(
          modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(10.dp))
            .background(Color(0xFF0A1424))
            .border(1.dp, HudBorder, RoundedCornerShape(10.dp))
            .padding(10.dp)
        ) {
          Text(
            text = "SAVE CURRENT SCAN ($currentStructCount solid vox • $currentSensorCount field vox)",
            color = AccentGreen,
            fontSize = 11.sp,
            fontWeight = FontWeight.Bold,
            fontFamily = FontFamily.Monospace
          )
          Text(
            text = "Default ID: $previewTimestamp • Wi-Fi SSIDs & MACs are stripped.",
            color = TextDim,
            fontSize = 9.5.sp,
            fontFamily = FontFamily.Monospace
          )
          Spacer(modifier = Modifier.height(6.dp))

          OutlinedTextField(
            value = customLabel,
            onValueChange = { customLabel = it },
            modifier = Modifier.fillMaxWidth(),
            singleLine = true,
            placeholder = {
              Text("Optional label (e.g. Main Floor)", color = TextDim, fontSize = 11.sp)
            },
            colors = OutlinedTextFieldDefaults.colors(
              focusedTextColor = TextPrimary,
              unfocusedTextColor = TextPrimary,
              focusedBorderColor = AccentCyan,
              unfocusedBorderColor = Color(0x5556728C)
            )
          )

          Row(
            modifier = Modifier
              .fillMaxWidth()
              .clickable { includeGps = !includeGps }
              .padding(vertical = 2.dp),
            verticalAlignment = Alignment.CenterVertically
          ) {
            Checkbox(
              checked = includeGps,
              onCheckedChange = { includeGps = it },
              colors = CheckboxDefaults.colors(checkedColor = AccentAmber)
            )
            Text(
              text = if (hasGpsFix) {
                "Optional: Include GPS coordinates & elevation (off by default)"
              } else {
                "Optional: Include GPS & elevation (no current GPS fix)"
              },
              color = TextPrimary,
              fontSize = 10.sp,
              fontFamily = FontFamily.Monospace
            )
          }

          Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.End) {
            HudChip(
              label = "SAVE SCAN NOW",
              active = true,
              accent = AccentGreen,
              onClick = {
                onSave(customLabel, includeGps)
                customLabel = ""
              }
            )
          }
        }
        Spacer(modifier = Modifier.height(10.dp))
      }

      Text(
        text = "SAVED SCANS (${savedScans.size}) — DEFAULT OPEN IS READ-ONLY",
        color = TextDim,
        fontSize = 10.5.sp,
        fontWeight = FontWeight.Bold,
        fontFamily = FontFamily.Monospace
      )
      Spacer(modifier = Modifier.height(6.dp))

      LazyColumn(
        modifier = Modifier
          .fillMaxSize()
          .clip(RoundedCornerShape(8.dp))
          .background(Color(0xFF070F1C))
          .border(1.dp, Color(0x3329D9FF), RoundedCornerShape(8.dp))
          .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp)
      ) {
        if (savedScans.isEmpty()) {
          item {
            Text(
              text = "No saved scans yet.",
              color = TextDim,
              fontSize = 11.sp,
              fontFamily = FontFamily.Monospace
            )
          }
        } else {
          items(savedScans, key = { it.id }) { item ->
            Column(
              modifier = Modifier
                .fillMaxWidth()
                .clip(RoundedCornerShape(8.dp))
                .background(Color(0xFF0D182A))
                .padding(9.dp)
            ) {
              Text(
                text = item.displayTitle,
                color = TextPrimary,
                fontSize = 11.sp,
                fontWeight = FontWeight.Bold,
                fontFamily = FontFamily.Monospace
              )
              val gpsNote = if (item.hasGpsMetadata) {
                String.format(
                  Locale.US,
                  " • GPS(%.4f, %.4f, %.0fm)",
                  item.latitude,
                  item.longitude,
                  if (item.elevationMeters.isFinite()) item.elevationMeters else 0.0
                )
              } else {
                " • Private (No GPS)"
              }
              Text(
                text = "${item.structureCount} vox • ${item.sensorCount} sensors • ${item.fileSizeBytes / 1024} KB$gpsNote",
                color = TextDim,
                fontSize = 9.sp,
                fontFamily = FontFamily.Monospace
              )
              Spacer(modifier = Modifier.height(6.dp))
              Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp)
              ) {
                // Default primary button: Closed Read-Only Review!
                HudChip("VIEW (READ-ONLY)", true, AccentCyan) { onOpenReadOnly(item.id) }
                // Secondary option: Particle Filter Relocalize & Continue!
                HudChip("CONTINUE (+MCL)", false, AccentAmber) { onOpenAndContinue(item.id) }
                Spacer(modifier = Modifier.weight(1f))
                HudChip("DEL", false, AccentRed) { onDelete(item.id) }
              }
            }
          }
        }
      }
    }
  }
}

@Composable
private fun MiniPaneButton(label: String, accent: Color, onClick: () -> Unit) {
  Box(
    modifier = Modifier
      .clip(RoundedCornerShape(4.dp))
      .background(Color(0xB80D1B2A))
      .border(1.dp, accent.copy(alpha = 0.7f), RoundedCornerShape(4.dp))
      .clickable(onClick = onClick)
      .padding(horizontal = 6.dp, vertical = 2.dp)
  ) {
    Text(
      text = label,
      color = accent,
      fontSize = 8.5.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace
    )
  }
}

@Composable
private fun TopStatusCard(
  state: TricorderUiState,
  diagErrorCount: Int,
  onOpenScans: () -> Unit,
  onOpenLogs: () -> Unit
) {
  Row(
    modifier = Modifier
      .fillMaxWidth()
      .clip(RoundedCornerShape(9.dp))
      .background(HudBg)
      .border(
        1.dp,
        if (state.fastSweepActive) AccentAmber else HudBorder,
        RoundedCornerShape(9.dp)
      )
      .padding(horizontal = 8.dp, vertical = 5.dp),
    horizontalArrangement = Arrangement.SpaceBetween,
    verticalAlignment = Alignment.CenterVertically
  ) {
    Column(modifier = Modifier.weight(1f)) {
      Row(verticalAlignment = Alignment.CenterVertically) {
        Box(
          modifier = Modifier
            .width(7.dp)
            .height(7.dp)
            .clip(RoundedCornerShape(4.dp))
            .background(
              when {
                state.sessionMode == ScanSessionMode.READ_ONLY_REVIEW -> AccentCyan
                state.sessionMode == ScanSessionMode.RELOCALIZING_PARTICLES -> AccentAmber
                state.fastSweepActive -> AccentAmber
                state.isTracking -> AccentGreen
                else -> AccentAmber
              }
            )
        )
        Spacer(modifier = Modifier.width(6.dp))
        Text(
          text = state.trackingStatus,
          color = if (state.fastSweepActive) AccentAmber else TextPrimary,
          fontSize = 10.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace,
          maxLines = 1
        )
      }
      Text(
        text = String.format(
          Locale.US,
          "XYZ(%+.2f,%+.2f,%+.2f)m • %d FPS (%.1fms)",
          state.poseX,
          state.poseY,
          state.poseZ,
          state.renderFps,
          state.frameTimeMs
        ),
        color = TextDim,
        fontSize = 9.sp,
        fontFamily = FontFamily.Monospace,
        maxLines = 1
      )
    }

    Row(horizontalArrangement = Arrangement.spacedBy(5.dp)) {
      HudChip("SCANS (${state.savedScans.size})", false, AccentGreen, onOpenScans)
      HudChip(
        label = if (diagErrorCount > 0) "!$diagErrorCount" else "LOGS",
        active = diagErrorCount > 0,
        accent = if (diagErrorCount > 0) AccentRed else AccentCyan,
        onClick = onOpenLogs
      )
    }
  }
}

@Composable
private fun DiagnosticsDrawerOverlay(
  logs: List<DiagEntry>,
  onCopy: () -> Unit,
  onShare: () -> Unit,
  onClear: () -> Unit,
  onClose: () -> Unit
) {
  Box(
    modifier = Modifier
      .fillMaxSize()
      .background(Color(0xEB040810))
      .statusBarsPadding()
      .navigationBarsPadding()
      .padding(12.dp)
  ) {
    Column(modifier = Modifier.fillMaxSize()) {
      Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically
      ) {
        Text(
          text = "DIAGNOSTICS (${logs.size})",
          color = AccentCyan,
          fontSize = 13.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace
        )
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
          HudChip("COPY", false, AccentCyan, onCopy)
          HudChip("SHARE", false, AccentAmber, onShare)
          HudChip("CLEAR", false, AccentRed, onClear)
          HudChip("CLOSE ✕", true, AccentGreen, onClose)
        }
      }

      Spacer(modifier = Modifier.height(8.dp))

      LazyColumn(
        modifier = Modifier
          .fillMaxSize()
          .clip(RoundedCornerShape(8.dp))
          .background(Color(0xFF08101C))
          .border(1.dp, HudBorder, RoundedCornerShape(8.dp))
          .padding(8.dp),
        verticalArrangement = Arrangement.spacedBy(6.dp)
      ) {
        items(logs) { entry ->
          val col = when (entry.level) {
            "CRASH", "ERROR" -> AccentRed
            "WARN" -> AccentAmber
            else -> AccentGreen
          }
          Column(
            modifier = Modifier
              .fillMaxWidth()
              .clip(RoundedCornerShape(6.dp))
              .background(Color(0xFF0D1829))
              .padding(6.dp)
          ) {
            Text(
              text = "[${entry.timestamp}] ${entry.level} // ${entry.tag}",
              color = col,
              fontSize = 10.sp,
              fontWeight = FontWeight.Bold,
              fontFamily = FontFamily.Monospace
            )
            Text(
              text = entry.message,
              color = TextPrimary,
              fontSize = 10.sp,
              fontFamily = FontFamily.Monospace
            )
          }
        }
      }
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
    selectedWifiBssid != null -> "AP ${selectedWifiBssid.takeLast(8)}"
    sensors.wifiConnectedSsid.isNotBlank() -> "${sensors.wifiConnectedSsid} (${sensors.wifiApCount})"
    else -> "${sensors.wifiApCount} APs"
  }

  val bleVal = if (sensors.bleStrongestDbm.isFinite()) "${sensors.bleStrongestDbm.toInt()} dBm" else "-- dBm"
  val bleSub = "${sensors.bleActiveDevices} dev • ${sensors.blePacketsPerSec}/s"

  val emfVal = if (sensors.emfMagnitudeUt.isFinite()) {
    String.format(Locale.US, "%.1f μT", sensors.emfMagnitudeUt)
  } else {
    "-- μT"
  }
  val emfSub = String.format(
    Locale.US,
    "(%+.0f,%+.0f,%+.0f)",
    sensors.emfSensorBx,
    sensors.emfSensorBy,
    sensors.emfSensorBz
  )

  val luxVal = if (sensors.lux.isFinite()) String.format(Locale.US, "%.0f lx", sensors.lux) else "-- lx"
  val luxSub = "Photometer"

  val baroVal = if (sensors.pressureHpa.isFinite()) {
    String.format(Locale.US, "%.2f", sensors.pressureHpa)
  } else {
    "-- hPa"
  }
  val baroDelta = if (sensors.pressureHpa.isFinite() && sensors.baselinePressureHpa.isFinite()) {
    String.format(Locale.US, "Δ%+.2f hPa", sensors.pressureHpa - sensors.baselinePressureHpa)
  } else {
    "hPa"
  }

  val gnssVal = when {
    sensors.gnssTop4Cn0DbHz.isFinite() -> String.format(Locale.US, "%.1f dBHz", sensors.gnssTop4Cn0DbHz)
    sensors.cellularDbm.isFinite() -> "${sensors.cellularDbm.toInt()} dBm"
    else -> "-- dBHz"
  }
  val gnssSub = if (sensors.gnssSatellitesVisible > 0) {
    "${sensors.gnssSatellitesUsed}/${sensors.gnssSatellitesVisible} sats"
  } else if (sensors.cellularDbm.isFinite()) {
    "5G/LTE"
  } else {
    "GNSS"
  }

  Column(verticalArrangement = Arrangement.spacedBy(3.dp)) {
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
      .clip(RoundedCornerShape(7.dp))
      .background(if (selected) Color(0xE00E2538) else HudBg)
      .border(
        width = if (selected) 1.5.dp else 1.dp,
        color = if (selected) AccentCyan else Color(0x3329D9FF),
        shape = RoundedCornerShape(7.dp)
      )
      .clickable(onClick = onClick)
      .padding(horizontal = 6.dp, vertical = 3.dp)
  ) {
    Row(
      modifier = Modifier.fillMaxWidth(),
      horizontalArrangement = Arrangement.SpaceBetween,
      verticalAlignment = Alignment.CenterVertically
    ) {
      Text(
        text = title,
        color = if (selected) AccentCyan else TextDim,
        fontSize = 8.5.sp,
        fontWeight = FontWeight.Bold,
        fontFamily = FontFamily.Monospace
      )
      Text(
        text = subtitle,
        color = TextDim,
        fontSize = 7.5.sp,
        fontFamily = FontFamily.Monospace,
        maxLines = 1
      )
    }
    Text(
      text = value,
      color = TextPrimary,
      fontSize = 11.sp,
      fontWeight = FontWeight.Bold,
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
      .padding(5.dp)
      .horizontalScroll(rememberScrollState()),
    horizontalArrangement = Arrangement.spacedBy(5.dp)
  ) {
    HudChip("ALL APs", selectedBssid == null, AccentCyan) { onSelect(null) }
    networks.forEach { net ->
      HudChip("${net.displayLabel} ${net.rssiDbm}", selectedBssid == net.bssid, AccentCyan) {
        onSelect(net.bssid)
      }
    }
  }
}

@Composable
private fun TurboColorScaleLegend(
  layer: SensorLayer,
  fieldMode: SensorFieldMode,
  onToggleFieldMode: () -> Unit
) {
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
      .clip(RoundedCornerShape(7.dp))
      .background(HudBg)
      .border(1.dp, Color(0x3329D9FF), RoundedCornerShape(7.dp))
      .clickable(onClick = onToggleFieldMode)
      .padding(horizontal = 9.dp, vertical = 4.dp)
  ) {
    Row(
      modifier = Modifier.fillMaxWidth(),
      horizontalArrangement = Arrangement.SpaceBetween
    ) {
      Text(layer.legendMin, color = TextDim, fontSize = 8.5.sp, fontFamily = FontFamily.Monospace)
      Text(
        "${layer.fullTitle} [${fieldMode.label}]",
        color = TextPrimary,
        fontSize = 9.sp,
        fontWeight = FontWeight.SemiBold,
        fontFamily = FontFamily.Monospace
      )
      Text(layer.legendMax, color = TextDim, fontSize = 8.5.sp, fontFamily = FontFamily.Monospace)
    }
    Spacer(modifier = Modifier.height(2.dp))
    Box(
      modifier = Modifier
        .fillMaxWidth()
        .height(5.dp)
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
      .padding(horizontal = 10.dp, vertical = 1.dp),
    verticalAlignment = Alignment.CenterVertically
  ) {
    Text(
      text = String.format(Locale.US, "CEIL %+.2fm", sliceMeters),
      color = AccentAmber,
      fontSize = 9.5.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace
    )
    Spacer(modifier = Modifier.width(8.dp))
    Slider(
      value = sliceMeters,
      onValueChange = onChange,
      valueRange = -1.5f..3.5f,
      modifier = Modifier.weight(1f),
      colors = SliderDefaults.colors(thumbColor = AccentAmber, activeTrackColor = AccentAmber)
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
      .clip(RoundedCornerShape(6.dp))
      .background(if (active) accent.copy(alpha = 0.24f) else Color(0x88101A28))
      .border(
        width = 1.dp,
        color = if (active) accent else Color(0x4456728C),
        shape = RoundedCornerShape(6.dp)
      )
      .clickable(onClick = onClick)
      .padding(horizontal = 8.dp, vertical = 5.dp),
    contentAlignment = Alignment.Center
  ) {
    Text(
      text = label,
      color = if (active) accent else TextPrimary,
      fontSize = 10.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace
    )
  }
}
