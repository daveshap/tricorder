package com.daveshap.tricorder.spatial

import com.daveshap.tricorder.model.ChannelStatsReport
import com.daveshap.tricorder.model.CompiledScanReport
import com.daveshap.tricorder.model.SensorLayer
import java.nio.FloatBuffer
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Offline Post-Scan Compiler ("COMPILE SCAN"):
 * Transforms noisy live SLAM voxels into a refined, high-aesthetic 3D Oriented Anisotropic Gaussian Splat
 * representation + computes full per-channel scientific analytics & hotspot coordinates!
 *
 * Stages:
 * 1) Normal-preserving bilateral tangent-plane vertex & RGB smoothing (2 passes: eliminates depth stepping while keeping crisp 90° corners)
 * 2) 3D Hemisphere Ambient Occlusion baking (darkens room corners, under-table cavities, and doorways realistically)
 * 3) Oriented 3D Elliptical Surface Splat quad emission (world-space foreshortened 2D Gaussians!)
 * 4) Full-channel Min / Mean / Max statistical & 3D hotspot extraction
 */
object ScanCompiler {

  // 8 floats per splat vertex: posX, posY, posZ, uvX, uvY, litR, litG, litB
  const val SPLAT_FLOATS_PER_VERTEX = 8
  const val MAX_COMPILED_SPLATS = 64_000
  const val MAX_SPLAT_VERTICES = MAX_COMPILED_SPLATS * 6 // 2 triangles per 3D oriented Gaussian quad

  data class CompileOutput(
    val splatVertexCount: Int,
    val report: CompiledScanReport
  )

  fun compileIntoBuffer(
    worldStore: SpatialWorldStore,
    outSplatBuffer: FloatBuffer
  ): CompileOutput {
    val t0 = System.nanoTime() / 1_000_000L
    val raw = worldStore.snapshotForCompiler()
    val n = raw.count

    outSplatBuffer.clear()

    if (n == 0 && raw.sensors.isEmpty()) {
      outSplatBuffer.flip()
      return CompileOutput(
        splatVertexCount = 0,
        report = CompiledScanReport(
          splatCount = 0,
          compileDurationMs = ((System.nanoTime() / 1_000_000L) - t0).coerceAtLeast(1L),
          boundsSpanMeters = floatArrayOf(0f, 0f, 0f),
          channelStats = emptyMap()
        )
      )
    }

    // Build fast neighbor index
    val map = PrimitiveLongIntMap((n * 2).coerceAtLeast(1024))
    for (i in 0 until n) {
      map.put(SpatialWorldStore.packVoxelKey(raw.ix[i], raw.iy[i], raw.iz[i]), i)
    }

    // Stage 1: Bilateral tangent-plane position, normal & color smoothing
    val smoothed = raw.data9.copyOf()
    val passTmp = FloatArray(n * 9)

    repeat(2) {
      for (i in 0 until n) {
        val b = i * 9
        val px = smoothed[b]
        val py = smoothed[b + 1]
        val pz = smoothed[b + 2]
        val r0 = smoothed[b + 3]
        val g0 = smoothed[b + 4]
        val bl0 = smoothed[b + 5]
        val nx0 = smoothed[b + 6]
        val ny0 = smoothed[b + 7]
        val nz0 = smoothed[b + 8]

        var wSum = 1.5f
        var sx = px * 1.5f
        var sy = py * 1.5f
        var sz = pz * 1.5f
        var sr = r0 * 1.5f
        var sg = g0 * 1.5f
        var sb = bl0 * 1.5f
        var snx = nx0 * 1.5f
        var sny = ny0 * 1.5f
        var snz = nz0 * 1.5f

        val ix = raw.ix[i]
        val iy = raw.iy[i]
        val iz = raw.iz[i]

        for (dx in -1..1) {
          for (dy in -1..1) {
            for (dz in -1..1) {
              if (dx == 0 && dy == 0 && dz == 0) continue
              val nb = map.getOrDefault(SpatialWorldStore.packVoxelKey(ix + dx, iy + dy, iz + dz), -1)
              if (nb < 0) continue
              val nbBase = nb * 9
              val nnx = smoothed[nbBase + 6]
              val nny = smoothed[nbBase + 7]
              val nnz = smoothed[nbBase + 8]
              // Edge-preserving bilateral weight: only blend across co-planar / gently curved surfaces!
              val nDot = nx0 * nnx + ny0 * nny + nz0 * nnz
              if (nDot > 0.55f) {
                val w = (nDot - 0.50f) * 1.6f
                // Project neighbor onto local tangent plane so walls flatten cleanly without shrinking corners!
                val qx = smoothed[nbBase]
                val qy = smoothed[nbBase + 1]
                val qz = smoothed[nbBase + 2]
                val planeDist = (qx - px) * nx0 + (qy - py) * ny0 + (qz - pz) * nz0
                sx += (qx - planeDist * nx0 * 0.65f) * w
                sy += (qy - planeDist * ny0 * 0.65f) * w
                sz += (qz - planeDist * nz0 * 0.65f) * w
                sr += smoothed[nbBase + 3] * w
                sg += smoothed[nbBase + 4] * w
                sb += smoothed[nbBase + 5] * w
                snx += nnx * w
                sny += nny * w
                snz += nnz * w
                wSum += w
              }
            }
          }
        }

        passTmp[b] = sx / wSum
        passTmp[b + 1] = sy / wSum
        passTmp[b + 2] = sz / wSum
        passTmp[b + 3] = sr / wSum
        passTmp[b + 4] = sg / wSum
        passTmp[b + 5] = sb / wSum
        val nLen = sqrt(snx * snx + sny * sny + snz * snz).coerceAtLeast(1e-4f)
        passTmp[b + 6] = snx / nLen
        passTmp[b + 7] = sny / nLen
        passTmp[b + 8] = snz / nLen
      }
      System.arraycopy(passTmp, 0, smoothed, 0, n * 9)
    }

    // Stage 2 & 3: Bake Hemisphere Ambient Occlusion + Emit Oriented 3D Gaussian Surface Splats!
    val splatLimit = min(n, MAX_COMPILED_SPLATS)
    val stride = (n / splatLimit.coerceAtLeast(1)).coerceAtLeast(1)
    // Overlapping 10.5cm radius Gaussians on an 8cm lattice fuse into silky, gap-free photoreal-like surfaces!
    val splatRadius = SpatialWorldStore.STRUCTURE_VOXEL_METERS * 1.18f * sqrt(stride.toFloat())

    var minX = Float.POSITIVE_INFINITY; var maxX = Float.NEGATIVE_INFINITY
    var minY = Float.POSITIVE_INFINITY; var maxY = Float.NEGATIVE_INFINITY
    var minZ = Float.POSITIVE_INFINITY; var maxZ = Float.NEGATIVE_INFINITY

    var emittedSplats = 0
    var i = 0
    while (i < n && emittedSplats < MAX_COMPILED_SPLATS) {
      if (outSplatBuffer.remaining() < 6 * SPLAT_FLOATS_PER_VERTEX) break
      val b = i * 9
      val px = smoothed[b]
      val py = smoothed[b + 1]
      val pz = smoothed[b + 2]
      val r = smoothed[b + 3]
      val g = smoothed[b + 4]
      val bl = smoothed[b + 5]
      val nx = smoothed[b + 6]
      val ny = smoothed[b + 7]
      val nz = smoothed[b + 8]

      if (px < minX) minX = px; if (px > maxX) maxX = px
      if (py < minY) minY = py; if (py > maxY) maxY = py
      if (pz < minZ) minZ = pz; if (pz > maxZ) maxZ = pz

      // Estimate 3D Ambient Occlusion: check neighbors slightly in front of normal hemisphere
      val ix = raw.ix[i]
      val iy = raw.iy[i]
      val iz = raw.iz[i]
      var occluders = 0
      var totalChecked = 0
      for (dx in -2..2 step 2) {
        for (dy in -2..2 step 2) {
          for (dz in -2..2 step 2) {
            if (dx == 0 && dy == 0 && dz == 0) continue
            val dotHemi = dx * nx + dy * ny + dz * nz
            if (dotHemi > 0.25f) {
              totalChecked++
              if (map.getOrDefault(SpatialWorldStore.packVoxelKey(ix + dx, iy + dy, iz + dz), -1) >= 0) {
                occluders++
              }
            }
          }
        }
      }
      val occRatio = if (totalChecked > 0) occluders.toFloat() / totalChecked.toFloat() else 0f
      val ao = (1.0f - occRatio * 0.52f).coerceIn(0.42f, 1.0f)

      // Bake warm sky + cool bounce directional lighting + AO right into vertex color
      val keyLight = abs(nx * 0.35f + ny * 0.84f + nz * 0.41f)
      val fillLight = abs(-nx * 0.55f + ny * 0.42f - nz * 0.72f) * 0.32f
      val shade = ((0.38f + 0.56f * keyLight + fillLight) * ao).coerceIn(0.24f, 1.12f)
      val lr = (r * shade).coerceIn(0f, 1f)
      val lg = (g * shade).coerceIn(0f, 1f)
      val lb = (bl * shade).coerceIn(0f, 1f)

      // Orthonormal tangent basis (u, v) on the surface plane
      val upX = if (abs(ny) < 0.9f) 0f else 1f
      val upY = if (abs(ny) < 0.9f) 1f else 0f
      var ux = upY * nz
      var uy = -upX * nz
      var uz = upX * ny - upY * nx
      val uLen = sqrt(ux * ux + uy * uy + uz * uz).coerceAtLeast(1e-4f)
      ux = (ux / uLen) * splatRadius
      uy = (uy / uLen) * splatRadius
      uz = (uz / uLen) * splatRadius

      val vx = ny * uz - nz * uy
      val vy = nz * ux - nx * uz
      val vz = nx * uy - ny * ux

      fun putSplatVert(wx: Float, wy: Float, wz: Float, u: Float, v: Float) {
        outSplatBuffer.put(wx).put(wy).put(wz).put(u).put(v).put(lr).put(lg).put(lb)
      }

      val c0x = px - ux - vx; val c0y = py - uy - vy; val c0z = pz - uz - vz
      val c1x = px + ux - vx; val c1y = py + uy - vy; val c1z = pz + uz - vz
      val c2x = px + ux + vx; val c2y = py + uy + vy; val c2z = pz + uz + vz
      val c3x = px - ux + vx; val c3y = py - uy + vy; val c3z = pz - uz + vz

      putSplatVert(c0x, c0y, c0z, -1f, -1f)
      putSplatVert(c1x, c1y, c1z, 1f, -1f)
      putSplatVert(c2x, c2y, c2z, 1f, 1f)

      putSplatVert(c0x, c0y, c0z, -1f, -1f)
      putSplatVert(c2x, c2y, c2z, 1f, 1f)
      putSplatVert(c3x, c3y, c3z, -1f, 1f)

      emittedSplats++
      i += stride
    }

    val totalVerts = emittedSplats * 6
    outSplatBuffer.flip()

    // Stage 4: Compute full multi-sensor statistical summary & 3D Peak / Min coordinates
    val statsMap = LinkedHashMap<SensorLayer, ChannelStatsReport>()
    for (layer in SensorLayer.entries) {
      var minVal = Float.POSITIVE_INFINITY
      var maxVal = Float.NEGATIVE_INFINITY
      var sum = 0.0
      var count = 0
      val minPos = floatArrayOf(0f, 0f, 0f)
      val maxPos = floatArrayOf(0f, 0f, 0f)

      for (sv in raw.sensors) {
        val v = sv.readChannel(layer, null)
        if (!v.isFinite()) continue
        count++
        sum += v
        if (v < minVal) {
          minVal = v
          minPos[0] = sv.x; minPos[1] = sv.y; minPos[2] = sv.z
        }
        if (v > maxVal) {
          maxVal = v
          maxPos[0] = sv.x; maxPos[1] = sv.y; maxPos[2] = sv.z
        }
      }

      if (count > 0) {
        statsMap[layer] = ChannelStatsReport(
          layer = layer,
          sampleCount = count,
          minVal = minVal,
          meanVal = (sum / count).toFloat(),
          maxVal = maxVal,
          minPos = minPos,
          maxPos = maxPos
        )
      }
    }

    val span = if (minX.isFinite() && maxX.isFinite()) {
      floatArrayOf(max(0f, maxX - minX), max(0f, maxY - minY), max(0f, maxZ - minZ))
    } else {
      floatArrayOf(0f, 0f, 0f)
    }

    val elapsed = ((System.nanoTime() / 1_000_000L) - t0).coerceAtLeast(1L)
    return CompileOutput(
      splatVertexCount = totalVerts,
      report = CompiledScanReport(
        splatCount = emittedSplats,
        compileDurationMs = elapsed,
        boundsSpanMeters = span,
        channelStats = statsMap
      )
    )
  }
}
