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
import com.daveshap.tricorder.model.CvVisualStyle
import com.daveshap.tricorder.model.SensorLayer
import com.daveshap.tricorder.model.TricorderUiState
import com.daveshap.tricorder.model.ViewMode
import com.daveshap.tricorder.sensors.MultiSensorCollector
import com.daveshap.tricorder.spatial.SpatialWorldStore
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

  private val _uiState = MutableStateFlow(TricorderUiState())
  val uiState: StateFlow<TricorderUiState> = _uiState.asStateFlow()

  val diagLogs: StateFlow<List<DiagEntry>> = TricorderDiagnostics.logsFlow
  val diagErrorCount: StateFlow<Int> = TricorderDiagnostics.errorCount

  init {
    viewModelScope.launch {
      sensorCollector.snapshot.collect { snap ->
        _uiState.update { state ->
          state.copy(
            sensors = snap,
            structuralPointCount = worldStore.getStructureCount(),
            sensorVoxelCount = worldStore.getSensorVoxelCount(),
            followPhoneIn3d = orbitCamera.autoFollow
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
    val cur = _uiState.value
    if (mode == ViewMode.DOLLHOUSE_3D || mode == ViewMode.SPLIT_DUAL) {
      orbitCamera.recenterAndFollow(cur.poseX, cur.poseY, cur.poseZ)
    }
    _uiState.update { it.copy(viewMode = mode, followPhoneIn3d = orbitCamera.autoFollow) }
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

  fun toggleFollowPhone() {
    val cur = _uiState.value
    if (!orbitCamera.autoFollow) {
      orbitCamera.recenterAndFollow(cur.poseX, cur.poseY, cur.poseZ)
    } else {
      orbitCamera.autoFollow = false
    }
    _uiState.update { it.copy(followPhoneIn3d = orbitCamera.autoFollow) }
  }

  fun setActiveLayer(layer: SensorLayer) {
    _uiState.update { it.copy(activeLayer = layer) }
  }

  fun setSelectedWifiBssid(bssid: String?) {
    _uiState.update { it.copy(selectedWifiBssid = bssid) }
  }

  fun toggleRecording() {
    _uiState.update { it.copy(isRecording = !it.isRecording) }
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
        structuralPointCount = 0,
        sensorVoxelCount = 0,
        exportMessage = "Cleared 3D map & reset barometer baseline"
      )
    }
  }

  fun clearExportMessage() {
    _uiState.update { it.copy(exportMessage = null) }
  }

  fun updateArTelemetry(
    isTracking: Boolean,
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
        trackingStatus = status,
        poseX = px,
        poseY = py,
        poseZ = pz,
        cvFeatureCount = cvFeatures,
        renderFps = fps,
        followPhoneIn3d = orbitCamera.autoFollow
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
