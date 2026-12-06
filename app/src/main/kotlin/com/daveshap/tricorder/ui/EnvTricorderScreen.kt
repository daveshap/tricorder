package com.daveshap.tricorder.ui

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.gestures.detectTransformGestures
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.navigationBarsPadding
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.statusBarsPadding
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableFloatStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.daveshap.tricorder.env.EnvColorChannel
import com.daveshap.tricorder.env.EnvPinCategory
import com.daveshap.tricorder.env.EnvTelemetryState
import com.daveshap.tricorder.model.ScientificColorMap
import java.util.Locale
import kotlin.math.cos
import kotlin.math.sin
import kotlinx.coroutines.delay

private val EnvBg = Color(0xFF050B09)
private val EnvCard = Color(0xDD091612)
private val EnvBorder = Color(0x6634D399)
private val EnvGreen = Color(0xFF34D399)
private val EnvCyan = Color(0xFF29D9FF)
private val EnvAmber = Color(0xFFFFB74D)
private val EnvCoral = Color(0xFFFF6B6B)
private val EnvText = Color(0xFFECFDF5)
private val EnvDim = Color(0xFF86A89B)

@Composable
fun EnvTricorderScreen(
  state: EnvTelemetryState,
  onReturnToDeck: () -> Unit,
  onSetColorChannel: (EnvColorChannel) -> Unit,
  onToggleRecording: () -> Unit,
  onDropPin: (EnvPinCategory) -> Unit,
  onSaveSurvey: () -> Unit,
  onExportGpxCsv: () -> Unit,
  onResetTrail: () -> Unit,
  onDismissBanner: () -> Unit
) {
  var yawRad by remember { mutableFloatStateOf(0.45f) }
  var pitchRad by remember { mutableFloatStateOf(0.62f) }
  var zoomScale by remember { mutableFloatStateOf(1.0f) }

  LaunchedEffect(state.statusBanner) {
    if (state.statusBanner != null) {
      delay(3000L)
      onDismissBanner()
    }
  }

  Column(
    modifier = Modifier
      .fillMaxSize()
      .background(EnvBg)
      .statusBarsPadding()
      .navigationBarsPadding()
      .padding(horizontal = 10.dp, vertical = 6.dp),
    verticalArrangement = Arrangement.spacedBy(6.dp)
  ) {
    // 1. Top Header Bar
    Row(
      modifier = Modifier
        .fillMaxWidth()
        .clip(RoundedCornerShape(9.dp))
        .background(EnvCard)
        .border(1.dp, EnvBorder, RoundedCornerShape(9.dp))
        .padding(horizontal = 10.dp, vertical = 6.dp),
      horizontalArrangement = Arrangement.SpaceBetween,
      verticalAlignment = Alignment.CenterVertically
    ) {
      Column(modifier = Modifier.weight(1f)) {
        Text(
          text = "ENV // ENVIRONMENTAL & TERRAIN",
          color = EnvGreen,
          fontSize = 11.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace
        )
        val gpsText = if (state.hasGpsFix) {
          String.format(
            Locale.US,
            "GPS %.5f, %.5f (±%.0fm) • %.0fm walked",
            state.latitude,
            state.longitude,
            if (state.gpsAccuracyMeters.isFinite()) state.gpsAccuracyMeters else 0f,
            state.totalDistanceWalkedM
          )
        } else {
          "Acquiring outdoor GNSS lock (${state.gnssUsedSats}/${state.gnssVisibleSats} sats)..."
        }
        Text(
          text = gpsText,
          color = EnvDim,
          fontSize = 9.sp,
          fontFamily = FontFamily.Monospace,
          maxLines = 1
        )
      }
      EnvChip("⌂ DECK", true, EnvAmber, onReturnToDeck)
    }

    // 2. 6-Instrument Outdoor Sensor Matrix (Elevation, 5G/GNSS, Brunton Strike/Dip, Geomag, Lux, Acoustic)
    Column(verticalArrangement = Arrangement.spacedBy(4.dp)) {
      Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(4.dp)) {
        val elevTxt = if (state.fusedElevationMeters.isFinite()) {
          String.format(Locale.US, "%.1f m", state.fusedElevationMeters)
        } else "-- m"
        val elevSub = String.format(Locale.US, "Δ %+.1fm • %.1fhPa", state.relativeElevationGainM, if (state.pressureHpa.isFinite()) state.pressureHpa else 0f)
        EnvMetricCard(
          Modifier.weight(1f),
          "BARO+GPS ELEV",
          elevTxt,
          elevSub,
          state.activeColorChannel == EnvColorChannel.ELEVATION
        ) { onSetColorChannel(EnvColorChannel.ELEVATION) }

        val cellTxt = if (state.cellDbm.isFinite()) "${state.cellDbm.toInt()} dBm" else "-- dBm"
        val cellSub = "${state.cellNetworkType} • ${state.gnssUsedSats}/${state.gnssVisibleSats} sats"
        EnvMetricCard(
          Modifier.weight(1f),
          "5G / GNSS SKY",
          cellTxt,
          cellSub,
          state.activeColorChannel == EnvColorChannel.CELL_5G
        ) { onSetColorChannel(EnvColorChannel.CELL_5G) }

        EnvMetricCard(
          Modifier.weight(1f),
          "STRIKE / DIP",
          String.format(Locale.US, "%03d° / %02d°", state.rockStrikeDeg, state.rockDipDeg),
          "HDG ${state.compassAzimuthDeg}° ${state.cardinalHeading}",
          false
        ) { onDropPin(EnvPinCategory.GEOLOGY) }
      }

      Row(modifier = Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(4.dp)) {
        val magTxt = if (state.geomagTotalUt.isFinite()) String.format(Locale.US, "%.1f μT", state.geomagTotalUt) else "-- μT"
        val magSub = if (state.geomagInclinationDeg.isFinite()) String.format(Locale.US, "Dip %+.1f°", state.geomagInclinationDeg) else "Geomag"
        EnvMetricCard(
          Modifier.weight(1f),
          "GEOMAG FLUX",
          magTxt,
          magSub,
          state.activeColorChannel == EnvColorChannel.GEOMAG
        ) { onSetColorChannel(EnvColorChannel.GEOMAG) }

        val skyTxt = if (state.gnssTop4Cn0.isFinite()) String.format(Locale.US, "%.1f dBHz", state.gnssTop4Cn0) else "-- dBHz"
        val luxSub = if (state.lux.isFinite()) String.format(Locale.US, "Solar %.0f lx", state.lux) else "Canopy"
        EnvMetricCard(
          Modifier.weight(1f),
          "CANOPY / LUX",
          skyTxt,
          luxSub,
          state.activeColorChannel == EnvColorChannel.GNSS_SKY
        ) { onSetColorChannel(EnvColorChannel.GNSS_SKY) }

        EnvMetricCard(
          Modifier.weight(1f),
          "HYDRO / BIO",
          "H:${state.hydroFlowPct}% B:${state.bioAvianPct}%",
          "Wind:${state.windBuffetingPct}%",
          state.activeColorChannel == EnvColorChannel.HYDRO_BIO
        ) { onSetColorChannel(EnvColorChannel.HYDRO_BIO) }
      }
    }

    // 3. Interactive 3D East-North-Up (ENU) Topographic Trail & Waypoint Viewport
    Box(
      modifier = Modifier
        .weight(1f)
        .fillMaxWidth()
        .clip(RoundedCornerShape(10.dp))
        .background(Color(0xFF040D0B))
        .border(1.dp, EnvBorder, RoundedCornerShape(10.dp))
        .pointerInput(Unit) {
          detectTransformGestures { _, pan, zoom, _ ->
            yawRad -= pan.x * 0.007f
            pitchRad = (pitchRad + pan.y * 0.007f).coerceIn(0.12f, 1.45f)
            zoomScale = (zoomScale * zoom).coerceIn(0.25f, 8.0f)
          }
        }
    ) {
      Topo3dTrailCanvas(
        state = state,
        yawRad = yawRad,
        pitchRad = pitchRad,
        zoomScale = zoomScale
      )

      Row(
        modifier = Modifier
          .align(Alignment.TopStart)
          .fillMaxWidth()
          .background(Color(0x99040C0A))
          .padding(horizontal = 8.dp, vertical = 4.dp),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically
      ) {
        Text(
          text = "3D ENU TOPO TRAIL // ${state.trailPoints.size} PTS • ${state.pins.size} PINS (${state.activeColorChannel.label})",
          color = EnvGreen,
          fontSize = 9.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace
        )
        EnvChip("⟳ 3D", false, EnvCyan) {
          yawRad = 0.45f; pitchRad = 0.62f; zoomScale = 1.0f
        }
      }

      if (state.statusBanner != null) {
        Box(
          modifier = Modifier
            .align(Alignment.BottomCenter)
            .padding(8.dp)
            .clip(RoundedCornerShape(6.dp))
            .background(Color(0xEE0D2A20))
            .border(1.dp, EnvGreen, RoundedCornerShape(6.dp))
            .padding(horizontal = 10.dp, vertical = 5.dp)
        ) {
          Text(state.statusBanner, color = EnvText, fontSize = 10.5.sp, fontFamily = FontFamily.Monospace)
        }
      }
    }

    // 4. Live 16-Band Acoustic Spectrum Analyzer (Hydrology / Wind / Bioacoustics)
    Column(
      modifier = Modifier
        .fillMaxWidth()
        .clip(RoundedCornerShape(8.dp))
        .background(EnvCard)
        .border(1.dp, Color(0x4434D399), RoundedCornerShape(8.dp))
        .padding(horizontal = 8.dp, vertical = 5.dp)
    ) {
      Row(
        modifier = Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween
      ) {
        Text(
          text = "ACOUSTIC FFT // ${state.acousticClassification}",
          color = EnvGreen,
          fontSize = 9.sp,
          fontWeight = FontWeight.Bold,
          fontFamily = FontFamily.Monospace
        )
        Text(
          text = String.format(Locale.US, "%.0f dBFS  [30Hz ── 8kHz]", state.splDbFs),
          color = EnvDim,
          fontSize = 8.5.sp,
          fontFamily = FontFamily.Monospace
        )
      }
      Spacer(modifier = Modifier.height(3.dp))
      Row(
        modifier = Modifier
          .fillMaxWidth()
          .height(26.dp),
        horizontalArrangement = Arrangement.spacedBy(3.dp),
        verticalAlignment = Alignment.Bottom
      ) {
        state.fftBars16.forEachIndexed { idx, v ->
          val barCol = when {
            idx < 4 -> EnvAmber // Low-freq Wind band
            idx < 10 -> EnvCyan // Mid-freq Hydro stream band
            else -> EnvGreen    // High-freq Avian/Bio band
          }
          Box(
            modifier = Modifier
              .weight(1f)
              .fillMaxHeight(v.coerceIn(0.08f, 1f))
              .clip(RoundedCornerShape(2.dp))
              .background(barCol)
          )
        }
      }
    }

    // 5. One-Tap Geo-Timeline Observation Pin Strip
    Row(
      modifier = Modifier
        .fillMaxWidth()
        .horizontalScroll(rememberScrollState()),
      horizontalArrangement = Arrangement.spacedBy(5.dp)
    ) {
      EnvChip("+ FLORA", false, EnvGreen) { onDropPin(EnvPinCategory.FLORA) }
      EnvChip("+ BIRD/BIO", false, EnvGreen) { onDropPin(EnvPinCategory.FAUNA) }
      EnvChip("+ STRIKE/DIP", false, EnvAmber) { onDropPin(EnvPinCategory.GEOLOGY) }
      EnvChip("+ HYDRO/WATER", false, EnvCyan) { onDropPin(EnvPinCategory.HYDRO) }
      EnvChip("+ RF MARK", false, EnvCoral) { onDropPin(EnvPinCategory.RF_ZONE) }
    }

    // 6. Primary Environmental Control Bar
    Row(
      modifier = Modifier
        .fillMaxWidth()
        .clip(RoundedCornerShape(9.dp))
        .background(EnvCard)
        .border(1.dp, EnvBorder, RoundedCornerShape(9.dp))
        .padding(horizontal = 8.dp, vertical = 6.dp),
      horizontalArrangement = Arrangement.SpaceBetween,
      verticalAlignment = Alignment.CenterVertically
    ) {
      EnvChip(
        label = if (state.isRecording) "REC ●" else "PAUSED",
        active = state.isRecording,
        accent = if (state.isRecording) EnvGreen else EnvCoral,
        onClick = onToggleRecording
      )
      EnvChip("SAVE SURVEY", false, EnvGreen, onSaveSurvey)
      EnvChip("GPX/CSV ↗", false, EnvCyan, onExportGpxCsv)
      EnvChip("RESET", false, EnvCoral, onResetTrail)
    }
  }
}

@Composable
private fun Topo3dTrailCanvas(
  state: EnvTelemetryState,
  yawRad: Float,
  pitchRad: Float,
  zoomScale: Float
) {
  val rgbTmp = remember { FloatArray(3) }

  Canvas(modifier = Modifier.fillMaxSize()) {
    val cx = size.width * 0.5f
    val cy = size.height * 0.56f
    val pts = state.trailPoints
    val lastE = pts.lastOrNull()?.eastMeters ?: 0f
    val lastU = pts.lastOrNull()?.upMeters ?: 0f
    val lastN = pts.lastOrNull()?.northMeters ?: 0f

    val basePxPerMeter = (size.minDimension / 28f) * zoomScale
    val cosY = cos(yawRad); val sinY = sin(yawRad)
    val cosP = cos(pitchRad); val sinP = sin(pitchRad)

    fun projectEnu(e: Float, u: Float, n: Float): Offset {
      val dx = e - lastE
      val dy = (u - lastU) * 1.8f // Exaggerate vertical relief 1.8x so terrain contours pop!
      val dz = -(n - lastN) // North = -Z into screen
      val rx = dx * cosY - dz * sinY
      val rz = dx * sinY + dz * cosY
      val ry = dy * cosP - rz * sinP
      return Offset(cx + rx * basePxPerMeter, cy - ry * basePxPerMeter)
    }

    // 1. Draw 5-meter ENU Topographic Ground Grid + North Arrow
    val gridSpan = 25
    val step = 5
    var g = -gridSpan
    while (g <= gridSpan) {
      val gf = g.toFloat()
      val col = if (g == 0) Color(0x4434D399) else Color(0x1F34D399)
      drawLine(
        col,
        projectEnu(lastE + gf, lastU, lastN - gridSpan),
        projectEnu(lastE + gf, lastU, lastN + gridSpan),
        strokeWidth = 1.5f
      )
      drawLine(
        col,
        projectEnu(lastE - gridSpan, lastU, lastN + gf),
        projectEnu(lastE + gridSpan, lastU, lastN + gf),
        strokeWidth = 1.5f
      )
      g += step
    }

    // True North Vector Arrow from current position
    drawLine(
      color = EnvCoral,
      start = projectEnu(lastE, lastU, lastN),
      end = projectEnu(lastE, lastU, lastN + 6f),
      strokeWidth = 4f,
      cap = StrokeCap.Round
    )

    // 2. Draw 3D Color-Mapped Topographic Trail Ribbon + Vertical Curtain Drop Lines!
    if (pts.size >= 2) {
      val elevMin = pts.minOf { it.upMeters }
      val elevSpan = (pts.maxOf { it.upMeters } - elevMin).coerceAtLeast(2f)

      for (i in 1 until pts.size) {
        val p0 = pts[i - 1]
        val p1 = pts[i]
        val tNorm = when (state.activeColorChannel) {
          EnvColorChannel.ELEVATION -> (p1.upMeters - elevMin) / elevSpan
          EnvColorChannel.CELL_5G -> if (p1.cellDbm.isFinite()) (p1.cellDbm + 120f) / 55f else 0.3f
          EnvColorChannel.GNSS_SKY -> if (p1.gnssCn0.isFinite()) (p1.gnssCn0 - 15f) / 30f else 0.4f
          EnvColorChannel.GEOMAG -> if (p1.geomagUt.isFinite()) (p1.geomagUt - 25f) / 70f else 0.4f
          EnvColorChannel.HYDRO_BIO -> p1.hydroBioScore / 100f
        }.coerceIn(0f, 1f)

        ScientificColorMap.turboRgb(tNorm, rgbTmp, 0)
        val segCol = Color(rgbTmp[0], rgbTmp[1], rgbTmp[2], 1f)

        val s0 = projectEnu(p0.eastMeters, p0.upMeters, p0.northMeters)
        val s1 = projectEnu(p1.eastMeters, p1.upMeters, p1.northMeters)

        // Subtle elevation curtain stem to ground datum
        if (i % 3 == 0) {
          val basePt = projectEnu(p1.eastMeters, elevMin, p1.northMeters)
          drawLine(segCol.copy(alpha = 0.25f), basePt, s1, strokeWidth = 1.5f)
        }
        drawLine(segCol, s0, s1, strokeWidth = 6f, cap = StrokeCap.Round)
      }
    }

    // 3. Draw Pinned Geo-Timeline Beacons
    for (pin in state.pins) {
      val base = projectEnu(pin.eastMeters, pin.upMeters, pin.northMeters)
      val top = projectEnu(pin.eastMeters, pin.upMeters + 2.2f, pin.northMeters)
      val pCol = when (pin.category) {
        EnvPinCategory.FLORA, EnvPinCategory.FAUNA -> EnvGreen
        EnvPinCategory.GEOLOGY -> EnvAmber
        EnvPinCategory.HYDRO -> EnvCyan
        EnvPinCategory.RF_ZONE -> EnvCoral
      }
      drawLine(pCol, base, top, strokeWidth = 3.5f)
      drawCircle(pCol, radius = 7f, center = top)
    }

    // Current Explorer Heading Cursor
    val curCenter = projectEnu(lastE, lastU, lastN)
    val hdgRad = Math.toRadians(state.compassAzimuthDeg.toDouble()).toFloat()
    val hdgTip = projectEnu(lastE + sin(hdgRad) * 3.2f, lastU, lastN + cos(hdgRad) * 3.2f)
    drawLine(EnvAmber, curCenter, hdgTip, strokeWidth = 4.5f, cap = StrokeCap.Round)
    drawCircle(EnvGreen, radius = 8f, center = curCenter)
  }
}

@Composable
private fun EnvMetricCard(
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
      .background(if (selected) Color(0xE60E2B22) else EnvCard)
      .border(1.dp, if (selected) EnvGreen else Color(0x3334D399), RoundedCornerShape(7.dp))
      .clickable(onClick = onClick)
      .padding(horizontal = 6.dp, vertical = 4.dp)
  ) {
    Text(title, color = if (selected) EnvGreen else EnvDim, fontSize = 8.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace, maxLines = 1)
    Text(value, color = EnvText, fontSize = 11.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace, maxLines = 1)
    Text(subtitle, color = EnvDim, fontSize = 7.5.sp, fontFamily = FontFamily.Monospace, maxLines = 1)
  }
}

@Composable
private fun EnvChip(label: String, active: Boolean, accent: Color, onClick: () -> Unit) {
  Box(
    modifier = Modifier
      .clip(RoundedCornerShape(6.dp))
      .background(if (active) accent.copy(alpha = 0.24f) else Color(0x990B1A15))
      .border(1.dp, if (active) accent else Color(0x444A7566), RoundedCornerShape(6.dp))
      .clickable(onClick = onClick)
      .padding(horizontal = 8.dp, vertical = 5.dp),
    contentAlignment = Alignment.Center
  ) {
    Text(label, color = if (active) accent else EnvText, fontSize = 10.sp, fontWeight = FontWeight.Bold, fontFamily = FontFamily.Monospace)
  }
}
