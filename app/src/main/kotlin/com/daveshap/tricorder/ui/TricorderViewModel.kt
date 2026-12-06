package com.daveshap.tricorder.ui

import android.app.Application
import android.content.Context
import android.content.Intent
import androidx.core.content.FileProvider
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.daveshap.tricorder.ar.OrbitCameraController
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

  init {
    viewModelScope.launch {
      sensorCollector.snapshot.collect { snap ->
        _uiState.update { state ->
          state.copy(
            sensors = snap,
            structuralPointCount = worldStore.getStructureCount(),
            sensorVoxelCount = worldStore.getSensorVoxelCount()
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
    if (mode == ViewMode.DOLLHOUSE_3D) {
      orbitCamera.recenter(cur.poseX, cur.poseY, cur.poseZ)
    }
    _uiState.update { it.copy(viewMode = mode) }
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

  fun toggleSensors() {
    _uiState.update { it.copy(showSensors = !it.showSensors) }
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

  fun recenterDollhouse() {
    val s = _uiState.value
    orbitCamera.recenter(s.poseX, s.poseY, s.poseZ)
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
    pz: Float
  ) {
    _uiState.update {
      it.copy(
        isTracking = isTracking,
        trackingStatus = status,
        poseX = px,
        poseY = py,
        poseZ = pz
      )
    }
  }

  fun updateDepthModeLabel(label: String) {
    _uiState.update { it.copy(depthModeLabel = label) }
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
        _uiState.update { it.copy(exportMessage = "Export error: ${e.message}") }
      }
    }
  }
}
