package com.daveshap.tricorder

import android.Manifest
import android.content.pm.PackageManager
import android.opengl.GLSurfaceView
import android.os.Build
import android.os.Bundle
import android.view.WindowManager
import androidx.activity.BackEventCompat
import androidx.activity.ComponentActivity
import androidx.activity.OnBackPressedCallback
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.activity.result.contract.ActivityResultContracts
import androidx.activity.viewModels
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.core.content.ContextCompat
import com.daveshap.tricorder.ar.TricorderGlRenderer
import com.daveshap.tricorder.diagnostics.TricorderDiagnostics
import com.daveshap.tricorder.model.AppGlobalMode
import com.daveshap.tricorder.ui.DiagnosticsDrawerOverlay
import com.daveshap.tricorder.ui.EnvTricorderScreen
import com.daveshap.tricorder.ui.LaunchDeckScreen
import com.daveshap.tricorder.ui.TricorderScreen
import com.daveshap.tricorder.ui.TricorderViewModel
import com.daveshap.tricorder.ui.theme.TricorderTheme
import com.google.ar.core.ArCoreApk
import com.google.ar.core.Config
import com.google.ar.core.Session

class MainActivity : ComponentActivity() {

  private val viewModel: TricorderViewModel by viewModels()
  private lateinit var renderer: TricorderGlRenderer
  private var glSurfaceView: GLSurfaceView? = null
  private var arSession: Session? = null
  private var installRequested = false

  private val permissionLauncher = registerForActivityResult(
    ActivityResultContracts.RequestMultiplePermissions()
  ) {
    viewModel.onPermissionsUpdated()
    if (viewModel.uiState.value.globalMode == AppGlobalMode.INTERIOR) {
      ensureArSessionResumed()
    }
  }

  override fun onCreate(savedInstanceState: Bundle?) {
    TricorderDiagnostics.init(this)
    super.onCreate(savedInstanceState)
    enableEdgeToEdge()
    window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)

    renderer = TricorderGlRenderer(
      worldStore = viewModel.worldStore,
      orbitCamera = viewModel.orbitCamera,
      relocalizer = viewModel.relocalizer,
      latestSensorsProvider = { viewModel.sensorCollector.latestSnapshot },
      onRelocalizationConverged = { viewModel.onParticleFilterConverged() },
      onFrameTelemetry = { tracking, fastSweep, status, px, py, pz, cvFeat, fps, workMs, lodPct, relocPct ->
        viewModel.updateArTelemetry(
          tracking, fastSweep, status, px, py, pz, cvFeat, fps, workMs, lodPct, relocPct
        )
      }
    )

    viewModel.onRequestRendererRefresh = { renderer.forceImmediateRebuild() }
    viewModel.onRequestCompileScan = { cb -> renderer.compileCurrentScanAsync(cb) }
    viewModel.onClearCompiledSplats = { renderer.clearCompiledSplats() }
    viewModel.onUpdateHotspotBeacons = { maxP, minP ->
      renderer.hotspotMaxPos = maxP
      renderer.hotspotMinPos = minP
    }
    viewModel.livePoseSupplier = {
      floatArrayOf(
        renderer.latestLiveX,
        renderer.latestLiveY,
        renderer.latestLiveZ,
        renderer.latestLiveYaw
      )
    }
    viewModel.onArHardwareActiveChanged = { shouldRun ->
      runOnUiThread {
        if (shouldRun) {
          ensureArSessionResumed()
        } else {
          try {
            arSession?.pause()
          } catch (_: Throwable) {
          }
        }
      }
    }

    // System Back gesture returns cleanly to Launch Deck when inside INT / ANALYSIS / ENV!
    onBackPressedDispatcher.addCallback(
      this,
      object : OnBackPressedCallback(true) {
        override fun handleOnBackPressed() {
          if (viewModel.uiState.value.globalMode != AppGlobalMode.LAUNCH_DECK) {
            viewModel.returnToLaunchDeck()
          } else {
            finish()
          }
        }
      }
    )

    requestAllTricorderPermissionsIfNeeded()

    setContent {
      TricorderTheme(darkTheme = true, dynamicColor = false) {
        val state by viewModel.uiState.collectAsState()
        val envState by viewModel.envState.collectAsState()
        val diagLogs by viewModel.diagLogs.collectAsState()
        val diagErrorCount by viewModel.diagErrorCount.collectAsState()
        var showDeckDiagnostics by remember { mutableStateOf(false) }

        when (state.globalMode) {
          AppGlobalMode.LAUNCH_DECK, AppGlobalMode.MEDICAL -> {
            LaunchDeckScreen(
              savedInteriorScans = state.savedScans,
              savedEnvSurveys = envState.savedSurveys,
              diagErrorCount = diagErrorCount,
              onLaunchInterior = viewModel::launchInteriorMode,
              onLaunchEnvironmental = viewModel::launchEnvironmentalMode,
              onAnalyzeSavedScan = viewModel::openScanInAnalysisStudio,
              onContinueSavedScan = viewModel::openScanAndRelocalize,
              onDeleteSavedScan = viewModel::deleteSavedScan,
              onOpenDiagnostics = { showDeckDiagnostics = true }
            )
            if (showDeckDiagnostics) {
              DiagnosticsDrawerOverlay(
                logs = diagLogs,
                onCopy = { viewModel.copyLogsToClipboard(this) },
                onShare = { viewModel.shareLogs(this) },
                onClear = viewModel::clearDiagnostics,
                onClose = { showDeckDiagnostics = false }
              )
            }
          }

          AppGlobalMode.ENVIRONMENTAL -> {
            EnvTricorderScreen(
              state = envState,
              onReturnToDeck = viewModel::returnToLaunchDeck,
              onSetColorChannel = viewModel::setEnvColorChannel,
              onToggleRecording = viewModel::toggleEnvRecording,
              onDropPin = viewModel::dropEnvPin,
              onSaveSurvey = viewModel::saveEnvSurvey,
              onExportGpxCsv = { viewModel.exportEnvGpxCsv(this) },
              onResetTrail = viewModel::resetEnvTrail,
              onDismissBanner = viewModel::clearEnvBanner
            )
          }

          AppGlobalMode.INTERIOR, AppGlobalMode.ANALYSIS -> {
            TricorderScreen(
              state = state,
              diagLogs = diagLogs,
              diagErrorCount = diagErrorCount,
              renderer = renderer,
              onGlSurfaceCreated = { surface ->
                glSurfaceView = surface
                val rot = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
                  display?.rotation ?: 0
                } else {
                  @Suppress("DEPRECATION")
                  windowManager.defaultDisplay.rotation
                }
                renderer.notifyViewportChanged(rot, surface.width, surface.height)
              },
              onReturnToDeck = viewModel::returnToLaunchDeck,
              onEnterAnalysisStudio = viewModel::enterAnalysisModeForCurrentScan,
              onRecompileSplats = viewModel::compileCurrentScanIntoSplats,
              onFocusHotspot = viewModel::focusOnChannelHotspot,
              onSetViewMode = viewModel::setViewMode,
              onResetView = viewModel::resetAllViews,
              onToggleCameraDriveMode = viewModel::toggleCameraDriveMode,
              onCycleSurfaceMode = viewModel::cycleSurfaceMode,
              onToggleSensorFieldMode = viewModel::toggleSensorFieldMode,
              onToggleCvStyle = viewModel::toggleCvStyle,
              onSetLayer = viewModel::setActiveLayer,
              onSelectWifiBssid = viewModel::setSelectedWifiBssid,
              onToggleRecord = viewModel::toggleRecording,
              onStartFreshLiveScan = viewModel::launchInteriorMode,
              onManualLockRelocalize = viewModel::manualLockRelocalizationHere,
              onToggleStructure = viewModel::toggleStructure,
              onToggleSlice = viewModel::toggleSlice,
              onSetSliceCeiling = viewModel::setSliceCeiling,
              onClearMap = viewModel::clearMap,
              onSaveScan = viewModel::saveCurrentScan,
              onAnalyzeSavedScan = viewModel::openScanInAnalysisStudio,
              onContinueSavedScan = viewModel::openScanAndRelocalize,
              onDeleteScan = viewModel::deleteSavedScan,
              onExportPly = { viewModel.exportAndSharePly(this) },
              onCopyLogs = { viewModel.copyLogsToClipboard(this) },
              onShareLogs = { viewModel.shareLogs(this) },
              onClearLogs = viewModel::clearDiagnostics,
              onDismissMessage = viewModel::clearExportMessage
            )
          }
        }
      }
    }
  }

  override fun onResume() {
    super.onResume()
    viewModel.onActivityResume()
    glSurfaceView?.onResume()
  }

  override fun onPause() {
    glSurfaceView?.onPause()
    arSession?.pause()
    viewModel.onActivityPause()
    super.onPause()
  }

  override fun onDestroy() {
    renderer.session = null
    arSession?.close()
    arSession = null
    super.onDestroy()
  }

  private fun requestAllTricorderPermissionsIfNeeded() {
    val required = buildList {
      add(Manifest.permission.CAMERA)
      add(Manifest.permission.ACCESS_FINE_LOCATION)
      add(Manifest.permission.ACCESS_COARSE_LOCATION)
      add(Manifest.permission.RECORD_AUDIO)
      if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
        add(Manifest.permission.BLUETOOTH_SCAN)
        add(Manifest.permission.BLUETOOTH_CONNECT)
      }
    }
    val missing = required.filter {
      ContextCompat.checkSelfPermission(this, it) != PackageManager.PERMISSION_GRANTED
    }
    if (missing.isNotEmpty()) {
      permissionLauncher.launch(missing.toTypedArray())
    }
  }

  private fun ensureArSessionResumed() {
    if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA) !=
      PackageManager.PERMISSION_GRANTED
    ) {
      viewModel.updateArTelemetry(false, false, "Grant Camera permission", 0f, 0f, 0f, 0, 0, 0f, 100, 0)
      return
    }

    try {
      if (arSession == null) {
        val status = ArCoreApk.getInstance().requestInstall(this, !installRequested)
        if (status == ArCoreApk.InstallStatus.INSTALL_REQUESTED) {
          installRequested = true
          return
        }

        val session = Session(this)
        val config = Config(session).apply {
          focusMode = Config.FocusMode.AUTO
          updateMode = Config.UpdateMode.LATEST_CAMERA_IMAGE
          planeFindingMode = Config.PlaneFindingMode.HORIZONTAL_AND_VERTICAL
          lightEstimationMode = Config.LightEstimationMode.AMBIENT_INTENSITY

          if (session.isDepthModeSupported(Config.DepthMode.AUTOMATIC)) {
            depthMode = Config.DepthMode.AUTOMATIC
            renderer.useDepthApi = true
            viewModel.updateDepthModeLabel("Dense Depth")
          } else if (session.isDepthModeSupported(Config.DepthMode.RAW_DEPTH_ONLY)) {
            depthMode = Config.DepthMode.RAW_DEPTH_ONLY
            renderer.useDepthApi = true
            viewModel.updateDepthModeLabel("Raw Depth")
          } else {
            depthMode = Config.DepthMode.DISABLED
            renderer.useDepthApi = false
            viewModel.updateDepthModeLabel("SLAM Sparse")
          }
        }
        session.configure(config)
        arSession = session
        renderer.session = session
      }

      val rot = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
        display?.rotation ?: 0
      } else {
        @Suppress("DEPRECATION")
        windowManager.defaultDisplay.rotation
      }
      renderer.displayRotation = rot
      arSession?.resume()
    } catch (e: Throwable) {
      TricorderDiagnostics.error("ARCore", "Failed starting ARCore session", e)
      viewModel.updateArTelemetry(false, false, "ARCore error: ${e.javaClass.simpleName}", 0f, 0f, 0f, 0, 0, 0f, 100, 0)
    }
  }
}
