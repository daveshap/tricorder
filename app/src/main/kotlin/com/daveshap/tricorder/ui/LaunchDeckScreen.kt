package com.daveshap.tricorder.ui

import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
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
import androidx.compose.foundation.lazy.LazyColumn
import androidx.compose.foundation.lazy.items
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.daveshap.tricorder.env.SavedEnvSurveySummary
import com.daveshap.tricorder.model.SavedScanSummary
import java.util.Locale

private val DeckBg = Color(0xFF040811)
private val CardBg = Color(0xFF0A1322)
private val Cyan = Color(0xFF29D9FF)
private val Green = Color(0xFF34D399)
private val Amber = Color(0xFFFFB74D)
private val Violet = Color(0xFFA78BFA)
private val Red = Color(0xFFFF5252)
private val TextMain = Color(0xFFEBF6FF)
private val TextMuted = Color(0xFF8AA4BC)

/**
 * Global Tricorder Launch Deck / Splash Screen:
 * - Select global instrument division: INT (Interior), ENV (Environmental), or MED (Biomedical Bus slot)
 * - Browse & manage saved scans: Open directly in Analysis & Splat Studio, Relocalize & Continue, or Delete
 */
@Composable
fun LaunchDeckScreen(
  savedInteriorScans: List<SavedScanSummary>,
  savedEnvSurveys: List<SavedEnvSurveySummary>,
  diagErrorCount: Int,
  onLaunchInterior: () -> Unit,
  onLaunchEnvironmental: () -> Unit,
  onAnalyzeSavedScan: (scanId: String) -> Unit,
  onContinueSavedScan: (scanId: String) -> Unit,
  onDeleteSavedScan: (scanId: String) -> Unit,
  onOpenDiagnostics: () -> Unit
) {
  Column(
    modifier = Modifier
      .fillMaxSize()
      .background(DeckBg)
      .statusBarsPadding()
      .navigationBarsPadding()
      .padding(14.dp)
  ) {
    // Header Banner
    Row(
      modifier = Modifier.fillMaxWidth(),
      horizontalArrangement = Arrangement.SpaceBetween,
      verticalAlignment = Alignment.CenterVertically
    ) {
      Column {
        Text(
          text = "TRICORDER // FIELD OS v0.5",
          color = Cyan,
          fontSize = 18.sp,
          fontWeight = FontWeight.ExtraBold,
          fontFamily = FontFamily.Monospace
        )
        Text(
          text = "MULTI-MODAL VISUOSPATIAL & ENVIRONMENTAL INSTRUMENT",
          color = TextMuted,
          fontSize = 9.5.sp,
          fontFamily = FontFamily.Monospace
        )
      }
      DeckChip(
        label = if (diagErrorCount > 0) "LOGS (!$diagErrorCount)" else "LOGS",
        accent = if (diagErrorCount > 0) Red else Cyan,
        active = diagErrorCount > 0,
        onClick = onOpenDiagnostics
      )
    }

    Spacer(modifier = Modifier.height(14.dp))

    // Global Division Selector Cards
    DivisionCard(
      badge = "INT",
      title = "INTERIOR SPATIAL TRICORDER",
      desc = "6-DoF ARCore SLAM • Dense 3D Surfaces & Gaussian Splats • Wi-Fi, BLE, 3D EMF, Lux & Micro-Barometer",
      accent = Cyan,
      actionLabel = "LAUNCH INT ▶",
      enabled = true,
      onClick = onLaunchInterior
    )

    Spacer(modifier = Modifier.height(8.dp))

    DivisionCard(
      badge = "ENV",
      title = "ENVIRONMENTAL & TERRAIN TRICORDER",
      desc = "GPS + Baro 3D ENU Topo Trail • 5G NR & GNSS Sky Survey • Brunton Strike/Dip Geology • Hydro/Bio Acoustic FFT",
      accent = Green,
      actionLabel = "LAUNCH ENV ▶",
      enabled = true,
      onClick = onLaunchEnvironmental
    )

    Spacer(modifier = Modifier.height(8.dp))

    DivisionCard(
      badge = "MED",
      title = "MEDICAL & PERIPHERAL BUS",
      desc = "Modular expansion slot reserved for handheld USB-C Sonogram, BLE PPG/ECG Vitals, and IR Thermography",
      accent = Violet,
      actionLabel = "STANDBY",
      enabled = false,
      onClick = {}
    )

    Spacer(modifier = Modifier.height(14.dp))

    Text(
      text = "SAVED SCANS & FIELD VAULT (${savedInteriorScans.size} INT • ${savedEnvSurveys.size} ENV)",
      color = Amber,
      fontSize = 11.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace
    )

    Spacer(modifier = Modifier.height(6.dp))

    LazyColumn(
      modifier = Modifier
        .weight(1f)
        .fillMaxWidth()
        .clip(RoundedCornerShape(10.dp))
        .background(Color(0xFF070E1A))
        .border(1.dp, Color(0x3329D9FF), RoundedCornerShape(10.dp))
        .padding(8.dp),
      verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
      if (savedInteriorScans.isEmpty() && savedEnvSurveys.isEmpty()) {
        item {
          Text(
            text = "Vault empty. Launch INT or ENV above to capture your first 3D scan or trail survey.",
            color = TextMuted,
            fontSize = 11.sp,
            fontFamily = FontFamily.Monospace,
            modifier = Modifier.padding(8.dp)
          )
        }
      }

      items(savedInteriorScans, key = { "int_${it.id}" }) { item ->
        Column(
          modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(8.dp))
            .background(CardBg)
            .border(1.dp, Cyan.copy(alpha = 0.35f), RoundedCornerShape(8.dp))
            .padding(10.dp)
        ) {
          Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically
          ) {
            Text(
              text = "[INT] ${item.displayTitle}",
              color = TextMain,
              fontSize = 11.5.sp,
              fontWeight = FontWeight.Bold,
              fontFamily = FontFamily.Monospace
            )
            Text(
              text = "${item.fileSizeBytes / 1024} KB",
              color = TextMuted,
              fontSize = 9.5.sp,
              fontFamily = FontFamily.Monospace
            )
          }
          val gpsInfo = if (item.hasGpsMetadata) {
            String.format(Locale.US, " • GPS(%.4f, %.4f)", item.latitude, item.longitude)
          } else {
            " • Private (No GPS)"
          }
          Text(
            text = "${item.structureCount} solid vox • ${item.sensorCount} sensor vox$gpsInfo",
            color = TextMuted,
            fontSize = 9.sp,
            fontFamily = FontFamily.Monospace
          )
          Spacer(modifier = Modifier.height(7.dp))
          Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            DeckChip("✦ ANALYZE / SPLAT", Cyan, true) { onAnalyzeSavedScan(item.id) }
            DeckChip("CONTINUE (+MCL)", Amber, false) { onContinueSavedScan(item.id) }
            Spacer(modifier = Modifier.weight(1f))
            DeckChip("DEL", Red, false) { onDeleteSavedScan(item.id) }
          }
        }
      }

      items(savedEnvSurveys, key = { "env_${it.id}" }) { envItem ->
        Row(
          modifier = Modifier
            .fillMaxWidth()
            .clip(RoundedCornerShape(8.dp))
            .background(Color(0xFF081612))
            .border(1.dp, Green.copy(alpha = 0.35f), RoundedCornerShape(8.dp))
            .padding(10.dp),
          horizontalArrangement = Arrangement.SpaceBetween,
          verticalAlignment = Alignment.CenterVertically
        ) {
          Column(modifier = Modifier.weight(1f)) {
            Text(
              text = "[ENV] ${envItem.displayTitle}",
              color = TextMain,
              fontSize = 11.sp,
              fontWeight = FontWeight.Bold,
              fontFamily = FontFamily.Monospace
            )
            Text(
              text = String.format(
                Locale.US,
                "%.0fm trail • %d topo pts • %d field pins",
                envItem.distanceMeters,
                envItem.trailPointCount,
                envItem.pinCount
              ),
              color = TextMuted,
              fontSize = 9.sp,
              fontFamily = FontFamily.Monospace
            )
          }
          DeckChip("OPEN ENV ▶", Green, false, onLaunchEnvironmental)
        }
      }
    }
  }
}

@Composable
private fun DivisionCard(
  badge: String,
  title: String,
  desc: String,
  accent: Color,
  actionLabel: String,
  enabled: Boolean,
  onClick: () -> Unit
) {
  Row(
    modifier = Modifier
      .fillMaxWidth()
      .clip(RoundedCornerShape(11.dp))
      .background(if (enabled) CardBg else Color(0xFF080D17))
      .border(1.dp, if (enabled) accent.copy(alpha = 0.65f) else Color(0x33666688), RoundedCornerShape(11.dp))
      .then(if (enabled) Modifier.clickable(onClick = onClick) else Modifier)
      .padding(11.dp),
    verticalAlignment = Alignment.CenterVertically
  ) {
    Box(
      modifier = Modifier
        .width(46.dp)
        .height(46.dp)
        .clip(RoundedCornerShape(8.dp))
        .background(accent.copy(alpha = if (enabled) 0.20f else 0.08f))
        .border(1.dp, accent.copy(alpha = if (enabled) 0.8f else 0.3f), RoundedCornerShape(8.dp)),
      contentAlignment = Alignment.Center
    ) {
      Text(
        text = badge,
        color = if (enabled) accent else TextMuted,
        fontSize = 14.sp,
        fontWeight = FontWeight.ExtraBold,
        fontFamily = FontFamily.Monospace
      )
    }

    Spacer(modifier = Modifier.width(10.dp))

    Column(modifier = Modifier.weight(1f)) {
      Text(
        text = title,
        color = if (enabled) TextMain else TextMuted,
        fontSize = 11.5.sp,
        fontWeight = FontWeight.Bold,
        fontFamily = FontFamily.Monospace
      )
      Text(
        text = desc,
        color = TextMuted,
        fontSize = 9.sp,
        fontFamily = FontFamily.Monospace,
        lineHeight = 12.sp
      )
    }

    Spacer(modifier = Modifier.width(8.dp))

    DeckChip(actionLabel, accent, enabled, onClick)
  }
}

@Composable
private fun DeckChip(label: String, accent: Color, active: Boolean, onClick: () -> Unit) {
  Box(
    modifier = Modifier
      .clip(RoundedCornerShape(6.dp))
      .background(if (active) accent.copy(alpha = 0.22f) else Color(0x88101B2D))
      .border(1.dp, if (active) accent else Color(0x4456728C), RoundedCornerShape(6.dp))
      .clickable(onClick = onClick)
      .padding(horizontal = 9.dp, vertical = 6.dp),
    contentAlignment = Alignment.Center
  ) {
    Text(
      text = label,
      color = if (active) accent else TextMain,
      fontSize = 9.5.sp,
      fontWeight = FontWeight.Bold,
      fontFamily = FontFamily.Monospace
    )
  }
}
