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
import com.daveshap.tricorder.diagnostics.DiagEntry
import com.daveshap.tricorder.diagnostics.TricorderDiagnostics
import com.daveshap.tricorder.model.CameraDriveMode
import com.daveshap.tricorder.model.CvVisualStyle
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
  val sensorCollector = MultiSensorCollector(application.applicationContext, viewModelScope)
  private val scanRepo = ScanRepository(application.applicationContext)

  private val _uiState = MutableStateFlow(TricorderUiState())
  val uiState: StateFlow<TricorderUiState> = _uiState.asStateFlow()

  val diagLogs: StateFlow<List<DiagEntry>> = TricorderDiagnostics.logsFlow
  val diagErrorCount: StateFlow<Int> = TricorderDiagnostics.errorCount

  var onRequestRendererRefresh: (() -> Unit)? = null

  init {
    refreshSavedScansList()
    viewModelScope.launch {
      sensorCollector.snapshot.collect { snap ->
        _uiState.update { state ->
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

  fun onResumeSensors() {
    sensorCollector.start()
  }

  fun onPauseSensors() {
    sensorCollector.stop()
  }

  fun onPermissionsUpdated() {
    sensorCollector.refreshPermissions()
  }

  fun setViewMode(mode: ViewMode) {
    // Do NOT forcibly reset camera angle when switching SPLIT <-> FULL!
    _uiState.update { it.copy(viewMode = mode) }
  }

  /**
   * Persistent "Reset View" untangle button:
   * Restores clean default framing, disables accidental ceiling slice, and snaps back to Chase mode
   * (or centers on saved scan centroid if inspecting a loaded scan).
   */
  fun resetAllViews() {
    val cur = _uiState.value
    if (cur.viewingSavedScanTitle != null) {
      val center = worldStore.computeScanCentroid()
      orbitCamera.resetView(liveScanning = false, customCenter = center)
    } else {
      orbitCamera.resetView(liveScanning = true, customCenter = null)
    }
    _uiState.update {
      it.copy(
        viewMode = if (it.viewingSavedScanTitle != null) ViewMode.DOLLHOUSE_3D else ViewMode.SPLIT_DUAL,
        cameraDriveMode = orbitCamera.driveMode,
        sliceEnabled = false
      )
    }
    onRequestRendererRefresh?.invoke()
  }

  fun toggleCameraDriveMode() {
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
    if (cur.viewingSavedScanTitle != null) {
      resumeLiveScanning()
      return
    }
    _uiState.update { it.copy(isRecording = !it.isRecording) }
  }

  fun resumeLiveScanning() {
    worldStore.clear()
    sensorCollector.resetBaseline()
    orbitCamera.resetView(liveScanning = true, customCenter = null)
    _uiState.update {
      it.copy(
        viewingSavedScanTitle = null,
        isRecording = true,
        viewMode = ViewMode.SPLIT_DUAL,
        cameraDriveMode = CameraDriveMode.CHASE_LAKITU,
        structuralPointCount = 0,
        surfaceTriangleCount = 0,
        sensorVoxelCount = 0,
        exportMessage = "Resumed live 3D scanning"
      )
    }
    onRequestRendererRefresh?.invoke()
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
    worldStore.clear()
    sensorCollector.resetBaseline()
    _uiState.update {
      it.copy(
        viewingSavedScanTitle = null,
        structuralPointCount = 0,
        surfaceTriangleCount = 0,
        sensorVoxelCount = 0,
        exportMessage = "Cleared 3D map & reset barometer baseline"
      )
    }
    onRequestRendererRefresh?.invoke()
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

  fun loadSavedScan(scanId: String) {
    viewModelScope.launch {
      try {
        val loaded = withContext(Dispatchers.IO) {
          scanRepo.loadScanInto(scanId, worldStore)
        }
        if (loaded != null) {
          val center = worldStore.computeScanCentroid()
          orbitCamera.resetView(liveScanning = false, customCenter = center)
          _uiState.update {
            it.copy(
              viewingSavedScanTitle = loaded.displayTitle,
              isRecording = false,
              viewMode = ViewMode.DOLLHOUSE_3D,
              cameraDriveMode = CameraDriveMode.FREE_ORBIT,
              selectedWifiBssid = null,
              structuralPointCount = worldStore.getStructureCount(),
              sensorVoxelCount = worldStore.getSensorVoxelCount(),
              exportMessage = "Loaded '${loaded.displayTitle}'"
            )
          }
          onRequestRendererRefresh?.invoke()
        }
      } catch (t: Throwable) {
        TricorderDiagnostics.error("LoadScan", "Failed to load scan $scanId", t)
        _uiState.update { it.copy(exportMessage = "Load failed: ${t.message}") }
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
    fps: Int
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
        surfaceTriangleCount = worldStore.surfaceTriangleCount,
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
