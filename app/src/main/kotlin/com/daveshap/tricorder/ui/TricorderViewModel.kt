package com.daveshap.tricorder.ui

import android.app.Application
import android.content.ClipData
import android.content.ClipboardManager
import android.content.Context
import android.content.Intent
import androidx.core.content.FileProvider
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.daveshap.tricorder.ar.OrbitCameraController
import com.daveshap.tricorder.ar.ParticleFilterRelocalizer
import com.daveshap.tricorder.diagnostics.DiagEntry
import com.daveshap.tricorder.diagnostics.TricorderDiagnostics
import com.daveshap.tricorder.model.CameraDriveMode
import com.daveshap.tricorder.model.CvVisualStyle
import com.daveshap.tricorder.model.ScanSessionMode
import com.daveshap.tricorder.model.SensorFieldMode
import com.daveshap.tricorder.model.SensorLayer
import com.daveshap.tricorder.model.SurfaceRenderMode
import com.daveshap.tricorder.model.TricorderUiState
import com.daveshap.tricorder.model.ViewMode
import com.daveshap.tricorder.sensors.MultiSensorCollector
import com.daveshap.tricorder.spatial.SpatialWorldStore
import com.daveshap.tricorder.storage.ScanRepository
import java.io.File
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext

class TricorderViewModel(application: Application) : AndroidViewModel(application) {

  val worldStore = SpatialWorldStore()
  val orbitCamera = OrbitCameraController()
  val relocalizer = ParticleFilterRelocalizer()
  val sensorCollector = MultiSensorCollector(application.applicationContext, viewModelScope)
  private val scanRepo = ScanRepository(application.applicationContext)

  private val _uiState = MutableStateFlow(TricorderUiState())
  val uiState: StateFlow<TricorderUiState> = _uiState.asStateFlow()

  val diagLogs: StateFlow<List<DiagEntry>> = TricorderDiagnostics.logsFlow
  val diagErrorCount: StateFlow<Int> = TricorderDiagnostics.errorCount

  var onRequestRendererRefresh: (() -> Unit)? = null
  var onArHardwareActiveChanged: ((Boolean) -> Unit)? = null
  var livePoseSupplier: (() -> FloatArray)? = null

  init {
    relocalizer.resetIdentity()
    refreshSavedScansList()
    viewModelScope.launch {
      sensorCollector.snapshot.collect { snap ->
        _uiState.update { state ->
          if (state.sessionMode == ScanSessionMode.READ_ONLY_REVIEW) {
            state
          } else {
            state.copy(
              sensors = snap,
              structuralPointCount = worldStore.getStructureCount(),
              surfaceTriangleCount = worldStore.surfaceTriangleCount,
              sensorVoxelCount = worldStore.getSensorVoxelCount(),
              cameraDriveMode = orbitCamera.driveMode
            )
          }
        }
      }
    }
  }

  fun onResumeSensors() {
    if (_uiState.value.sessionMode != ScanSessionMode.READ_ONLY_REVIEW) {
      sensorCollector.start()
    }
  }

  fun onPauseSensors() {
    sensorCollector.stop()
  }

  fun onPermissionsUpdated() {
    sensorCollector.refreshPermissions()
  }

  fun setViewMode(mode: ViewMode) {
    if (_uiState.value.sessionMode == ScanSessionMode.READ_ONLY_REVIEW) return
    _uiState.update { it.copy(viewMode = mode) }
  }

  fun resetAllViews() {
    val cur = _uiState.value
    if (cur.sessionMode != ScanSessionMode.LIVE_SCANNING) {
      val center = worldStore.computeScanCentroid()
      orbitCamera.resetView(liveScanning = false, customCenter = center)
      _uiState.update {
        it.copy(
          cameraDriveMode = orbitCamera.driveMode,
          sliceEnabled = false
        )
      }
    } else {
      orbitCamera.resetView(liveScanning = true, customCenter = null)
      _uiState.update {
        it.copy(
          viewMode = ViewMode.SPLIT_DUAL,
          cameraDriveMode = orbitCamera.driveMode,
          sliceEnabled = false
        )
      }
    }
    onRequestRendererRefresh?.invoke()
  }

  fun toggleCameraDriveMode() {
    if (_uiState.value.sessionMode != ScanSessionMode.LIVE_SCANNING) return
    val next = if (orbitCamera.driveMode == CameraDriveMode.CHASE_LAKITU) {
      CameraDriveMode.FREE_ORBIT
    } else {
      CameraDriveMode.CHASE_LAKITU
    }
    orbitCamera.setDriveMode(next)
    _uiState.update { it.copy(cameraDriveMode = next) }
  }

  fun toggleSurfaceMode() {
    _uiState.update {
      val next = if (it.surfaceMode == SurfaceRenderMode.SOLID_MESH) {
        SurfaceRenderMode.POINT_CLOUD
      } else {
        SurfaceRenderMode.SOLID_MESH
      }
      it.copy(surfaceMode = next)
    }
  }

  fun toggleSensorFieldMode() {
    _uiState.update {
      val next = if (it.sensorFieldMode == SensorFieldMode.IMPUTED_HEATMAP) {
        SensorFieldMode.RAW_READINGS
      } else {
        SensorFieldMode.IMPUTED_HEATMAP
      }
      it.copy(sensorFieldMode = next)
    }
    onRequestRendererRefresh?.invoke()
  }

  fun toggleCvStyle() {
    _uiState.update {
      val next = if (it.cvStyle == CvVisualStyle.COLOR_HUD) {
        CvVisualStyle.PHOSPHOR_GREEN
      } else {
        CvVisualStyle.COLOR_HUD
      }
      it.copy(cvStyle = next)
    }
  }

  fun setActiveLayer(layer: SensorLayer) {
    _uiState.update { it.copy(activeLayer = layer) }
    onRequestRendererRefresh?.invoke()
  }

  fun setSelectedWifiBssid(bssid: String?) {
    _uiState.update { it.copy(selectedWifiBssid = bssid) }
    onRequestRendererRefresh?.invoke()
  }

  fun toggleRecording() {
    val cur = _uiState.value
    if (cur.sessionMode == ScanSessionMode.READ_ONLY_REVIEW) {
      return // Read-only scans never record unless user explicitly starts New Scan or Continue!
    }
    _uiState.update { it.copy(isRecording = !it.isRecording) }
  }

  fun startFreshLiveScan() {
    worldStore.clear()
    relocalizer.resetIdentity()
    sensorCollector.resetBaseline()
    sensorCollector.start()
    onArHardwareActiveChanged?.invoke(true)
    orbitCamera.resetView(liveScanning = true, customCenter = null)
    _uiState.update {
      it.copy(
        sessionMode = ScanSessionMode.LIVE_SCANNING,
        activeScanTitle = null,
        isRecording = true,
        viewMode = ViewMode.SPLIT_DUAL,
        cameraDriveMode = CameraDriveMode.CHASE_LAKITU,
        structuralPointCount = 0,
        surfaceTriangleCount = 0,
        sensorVoxelCount = 0,
        exportMessage = "Started fresh live 3D scan"
      )
    }
    onRequestRendererRefresh?.invoke()
  }

  /**
   * Default OPEN action: Strict Read-Only Scan Review!
   * Stops ARCore camera & live sensor collectors completely so the saved scan is closed/immutable & silky smooth.
   */
  fun openScanReadOnly(scanId: String) {
    viewModelScope.launch {
      try {
        // Pause ARCore & live sensors immediately!
        onArHardwareActiveChanged?.invoke(false)
        sensorCollector.stop()

        val loaded = withContext(Dispatchers.IO) {
          scanRepo.loadScanInto(scanId, worldStore)
        }
        if (loaded != null) {
          val center = worldStore.computeScanCentroid()
          orbitCamera.resetView(liveScanning = false, customCenter = center)
          _uiState.update {
            it.copy(
              sessionMode = ScanSessionMode.READ_ONLY_REVIEW,
              activeScanTitle = loaded.displayTitle,
              isRecording = false,
              viewMode = ViewMode.DOLLHOUSE_3D,
              cameraDriveMode = CameraDriveMode.FREE_ORBIT,
              selectedWifiBssid = null,
              structuralPointCount = worldStore.getStructureCount(),
              sensorVoxelCount = worldStore.getSensorVoxelCount(),
              exportMessage = "Opened '${loaded.displayTitle}' (Read-Only Review)"
            )
          }
          onRequestRendererRefresh?.invoke()
        }
      } catch (t: Throwable) {
        TricorderDiagnostics.error("LoadScan", "Failed to open scan $scanId", t)
        _uiState.update { it.copy(exportMessage = "Open failed: ${t.message}") }
      }
    }
  }

  /**
   * Explicit "Continue Scan" action: Loads saved map, turns on ARCore + Sensors,
   * and launches the 4-DoF Monte Carlo Particle Filter to relocalize before resuming fusion!
   */
  fun openScanAndRelocalize(scanId: String) {
    viewModelScope.launch {
      try {
        val loaded = withContext(Dispatchers.IO) {
          scanRepo.loadScanInto(scanId, worldStore)
        }
        if (loaded != null) {
          sensorCollector.start()
          onArHardwareActiveChanged?.invoke(true)
          val livePose = livePoseSupplier?.invoke() ?: floatArrayOf(0f, 0f, 0f, 0f)
          relocalizer.startRelocalization(worldStore, livePose[0], livePose[1], livePose[2])

          val center = worldStore.computeScanCentroid()
          orbitCamera.resetView(liveScanning = false, customCenter = center)
          _uiState.update {
            it.copy(
              sessionMode = ScanSessionMode.RELOCALIZING_PARTICLES,
              activeScanTitle = loaded.displayTitle,
              relocalizeProgressPct = 8,
              isRecording = false,
              viewMode = ViewMode.SPLIT_DUAL,
              cameraDriveMode = CameraDriveMode.FREE_ORBIT,
              selectedWifiBssid = null,
              structuralPointCount = worldStore.getStructureCount(),
              sensorVoxelCount = worldStore.getSensorVoxelCount(),
              exportMessage = "Particle Filter active: pan across walls/corners to relocalize!"
            )
          }
          onRequestRendererRefresh?.invoke()
        }
      } catch (t: Throwable) {
        TricorderDiagnostics.error("ContinueScan", "Failed to relocalize scan $scanId", t)
        _uiState.update { it.copy(exportMessage = "Continue failed: ${t.message}") }
      }
    }
  }

  fun onParticleFilterConverged() {
    orbitCamera.setDriveMode(CameraDriveMode.CHASE_LAKITU)
    _uiState.update {
      it.copy(
        sessionMode = ScanSessionMode.LIVE_SCANNING,
        isRecording = true,
        relocalizeProgressPct = 100,
        cameraDriveMode = CameraDriveMode.CHASE_LAKITU,
        exportMessage = "Relocalized! Continuing scan seamlessly."
      )
    }
  }

  /**
   * Manual instant fallback if user stands at the saved scan's center/start and taps "LOCK HERE".
   */
  fun manualLockRelocalizationHere() {
    val live = livePoseSupplier?.invoke() ?: floatArrayOf(0f, 0f, 0f, 0f)
    val center = worldStore.computeScanCentroid()
    relocalizer.forceLockAtTarget(
      liveX = live[0],
      liveY = live[1],
      liveZ = live[2],
      liveYaw = live[3],
      targetMapX = center[0],
      targetMapY = center[1],
      targetMapZ = center[2]
    )
    onParticleFilterConverged()
  }

  fun toggleStructure() {
    _uiState.update { it.copy(showStructure = !it.showStructure) }
  }

  fun toggleSlice() {
    _uiState.update { state ->
      val enabling = !state.sliceEnabled
      state.copy(
        sliceEnabled = enabling,
        sliceCeilingMeters = if (enabling) (state.poseY + 0.35f) else state.sliceCeilingMeters
      )
    }
  }

  fun setSliceCeiling(meters: Float) {
    _uiState.update { it.copy(sliceCeilingMeters = meters) }
  }

  fun clearMap() {
    startFreshLiveScan()
  }

  fun clearExportMessage() {
    _uiState.update { it.copy(exportMessage = null) }
  }

  fun saveCurrentScan(customLabel: String, includeGpsAndElevation: Boolean) {
    viewModelScope.launch {
      try {
        val snap = _uiState.value.sensors
        val summary = withContext(Dispatchers.IO) {
          scanRepo.saveScan(
            worldStore = worldStore,
            customLabel = customLabel,
            includeGps = includeGpsAndElevation,
            latitude = snap.latitude,
            longitude = snap.longitude,
            elevationMeters = snap.altitudeMeters
          )
        }
        val list = withContext(Dispatchers.IO) { scanRepo.listSavedScans() }
        _uiState.update {
          it.copy(
            savedScans = list,
            exportMessage = "Saved '${summary.displayTitle}' (${summary.fileSizeBytes / 1024} KB)"
          )
        }
      } catch (t: Throwable) {
        TricorderDiagnostics.error("SaveScan", "Failed to save scan", t)
        _uiState.update { it.copy(exportMessage = "Save failed: ${t.message}") }
      }
    }
  }

  fun deleteSavedScan(scanId: String) {
    viewModelScope.launch {
      withContext(Dispatchers.IO) { scanRepo.deleteScan(scanId) }
      refreshSavedScansList()
    }
  }

  private fun refreshSavedScansList() {
    viewModelScope.launch {
      val list = withContext(Dispatchers.IO) { scanRepo.listSavedScans() }
      _uiState.update { it.copy(savedScans = list) }
    }
  }

  fun updateArTelemetry(
    isTracking: Boolean,
    fastSweep: Boolean,
    status: String,
    px: Float,
    py: Float,
    pz: Float,
    cvFeatures: Int,
    fps: Int,
    frameWorkMs: Float,
    lodPct: Int,
    relocPct: Int
  ) {
    _uiState.update {
      it.copy(
        isTracking = isTracking,
        fastSweepActive = fastSweep,
        trackingStatus = status,
        poseX = px,
        poseY = py,
        poseZ = pz,
        cvFeatureCount = cvFeatures,
        renderFps = fps,
        frameTimeMs = frameWorkMs,
        lodScalePct = lodPct,
        relocalizeProgressPct = relocPct,
        structuralPointCount = worldStore.getStructureCount(),
        surfaceTriangleCount = worldStore.surfaceTriangleCount,
        sensorVoxelCount = worldStore.getSensorVoxelCount(),
        cameraDriveMode = orbitCamera.driveMode
      )
    }
  }

  fun updateDepthModeLabel(label: String) {
    _uiState.update { it.copy(depthModeLabel = label) }
  }

  fun copyLogsToClipboard(context: Context) {
    val cm = context.getSystemService(Context.CLIPBOARD_SERVICE) as? ClipboardManager
    cm?.setPrimaryClip(ClipData.newPlainText("Tricorder Diagnostics", TricorderDiagnostics.exportAsText()))
    _uiState.update { it.copy(exportMessage = "Copied diagnostics log to clipboard") }
  }

  fun shareLogs(context: Context) {
    val intent = Intent(Intent.ACTION_SEND).apply {
      type = "text/plain"
      putExtra(Intent.EXTRA_SUBJECT, "Tricorder Diagnostics & Crash Log")
      putExtra(Intent.EXTRA_TEXT, TricorderDiagnostics.exportAsText())
    }
    context.startActivity(Intent.createChooser(intent, "Share Diagnostics Log"))
  }

  fun clearDiagnostics() {
    TricorderDiagnostics.clear()
  }

  fun exportAndSharePly(activityContext: Context) {
    viewModelScope.launch {
      try {
        val files = withContext(Dispatchers.IO) {
          val tag = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
          val exportDir = File(activityContext.cacheDir, "exports")
          worldStore.exportPlyBundle(exportDir, tag)
        }
        val uris = ArrayList(
          files.map { f ->
            FileProvider.getUriForFile(
              activityContext,
              "${activityContext.packageName}.fileprovider",
              f
            )
          }
        )
        val shareIntent = Intent(Intent.ACTION_SEND_MULTIPLE).apply {
          type = "application/octet-stream"
          putParcelableArrayListExtra(Intent.EXTRA_STREAM, uris)
          putExtra(Intent.EXTRA_SUBJECT, "Tricorder 3D Scan (.ply)")
          addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
        }
        activityContext.startActivity(Intent.createChooser(shareIntent, "Export 3D PLY Point Clouds"))
      } catch (e: Throwable) {
        TricorderDiagnostics.error("Export", "PLY export failed", e)
        _uiState.update { it.copy(exportMessage = "Export error: ${e.message}") }
      }
    }
  }
}
