package com.daveshap.tricorder.ar

import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.spatial.SpatialWorldStore
import java.nio.FloatBuffer
import java.util.Random
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * 4-DoF Monte Carlo Particle Filter (MCL) Relocalizer for "Open & Continue Scan".
 *
 * Because ARCore aligns +Y with gravity on both sessions, aligning the new ARCore coordinate frame
 * onto a saved 3D scan requires solving 4 unknowns: (tx, ty, tz, yaw):
 *   p_map = R_y(yaw) * p_live + (tx, ty, tz)
 *
 * Each step evaluates 360 pose particles against:
 *  1) 3D surface geometry agreement (subsampled live depth points hitting saved 8cm solid voxels)
 *  2) Radio & EMF fingerprint agreement (live Wi-Fi dBm + EMF μT vs saved 24cm sensor field)
 */
class ParticleFilterRelocalizer {

  companion object {
    const val NUM_PARTICLES = 360
    private const val TWO_PI = (PI * 2.0).toFloat()
  }

  private val rng = Random()

  // Particle state: rigid transform from live ARCore world -> saved map world
  private val pTx = FloatArray(NUM_PARTICLES)
  private val pTy = FloatArray(NUM_PARTICLES)
  private val pTz = FloatArray(NUM_PARTICLES)
  private val pYaw = FloatArray(NUM_PARTICLES)
  private val pWeights = FloatArray(NUM_PARTICLES)

  private val nextTx = FloatArray(NUM_PARTICLES)
  private val nextTy = FloatArray(NUM_PARTICLES)
  private val nextTz = FloatArray(NUM_PARTICLES)
  private val nextYaw = FloatArray(NUM_PARTICLES)

  @Volatile var isActive: Boolean = false
    private set
  @Volatile var isConverged: Boolean = false
    private set
  @Volatile var convergencePct: Int = 0
    private set

  // Converged transform (identity by default for fresh scans!)
  @Volatile var offsetTx: Float = 0f
    private set
  @Volatile var offsetTy: Float = 0f
    private set
  @Volatile var offsetTz: Float = 0f
    private set
  @Volatile var offsetYawRad: Float = 0f
    private set
  @Volatile var cosYaw: Float = 1f
    private set
  @Volatile var sinYaw: Float = 0f
    private set

  private var stepCounter = 0

  fun resetIdentity() {
    isActive = false
    isConverged = true
    convergencePct = 100
    setTransform(0f, 0f, 0f, 0f)
  }

  /**
   * Initializes 360 particles distributed across the saved scan's walked trajectory & all 360 deg headings.
   */
  fun startRelocalization(worldStore: SpatialWorldStore, currentLivePoseX: Float, currentLivePoseY: Float, currentLivePoseZ: Float) {
    val seeds = worldStore.getSeedPositionsForRelocalization(120)
    val seedCount = (seeds.size / 3).coerceAtLeast(1)

    for (i in 0 until NUM_PARTICLES) {
      val sIdx = (i % seedCount) * 3
      val mapX = seeds[sIdx] + (rng.nextFloat() - 0.5f) * 0.9f
      val mapY = seeds[sIdx + 1] + (rng.nextFloat() - 0.5f) * 0.35f
      val mapZ = seeds[sIdx + 2] + (rng.nextFloat() - 0.5f) * 0.9f
      val yaw = rng.nextFloat() * TWO_PI - PI.toFloat()

      // Solve t such that R_y(yaw) * p_live + t = p_map
      val c = cos(yaw)
      val s = sin(yaw)
      val rotLiveX = c * currentLivePoseX + s * currentLivePoseZ
      val rotLiveZ = -s * currentLivePoseX + c * currentLivePoseZ

      pYaw[i] = yaw
      pTx[i] = mapX - rotLiveX
      pTy[i] = mapY - currentLivePoseY
      pTz[i] = mapZ - rotLiveZ
      pWeights[i] = 1f / NUM_PARTICLES
    }

    stepCounter = 0
    convergencePct = 8
    isConverged = false
    isActive = true
  }

  /**
   * Manual instant lock: snaps current live phone position & heading to the saved scan's origin/centroid.
   */
  fun forceLockAtTarget(
    liveX: Float,
    liveY: Float,
    liveZ: Float,
    liveYaw: Float,
    targetMapX: Float,
    targetMapY: Float,
    targetMapZ: Float
  ) {
    val yaw = -liveYaw
    val c = cos(yaw)
    val s = sin(yaw)
    val rotX = c * liveX + s * liveZ
    val rotZ = -s * liveX + c * liveZ
    setTransform(targetMapX - rotX, targetMapY - liveY, targetMapZ - rotZ, yaw)
    isActive = false
    isConverged = true
    convergencePct = 100
  }

  /**
   * Steps the Monte Carlo Particle Filter using a batch of live depth points (in live ARCore world frame)
   * and the current live phone pose + sensor snapshot.
   */
  fun stepUpdate(
    worldStore: SpatialWorldStore,
    livePhoneX: Float,
    livePhoneY: Float,
    livePhoneZ: Float,
    liveDepthPoints: FloatArray,
    liveDepthCount: Int,
    liveSensors: LiveSensorSnapshot
  ): Boolean {
    if (!isActive || isConverged || liveDepthCount < 16) return isConverged

    stepCounter++
    // Subsample ~36 depth points across the live frame for fast O(1) scoring
    val sampleCount = 36.coerceAtMost(liveDepthCount)
    val stride = (liveDepthCount / sampleCount).coerceAtLeast(1)

    var weightSum = 0f
    var bestHitRatio = 0f
    var bestIdx = 0

    for (i in 0 until NUM_PARTICLES) {
      val yaw = pYaw[i]
      val c = cos(yaw)
      val s = sin(yaw)
      val tx = pTx[i]
      val ty = pTy[i]
      val tz = pTz[i]

      // 1. Score 3D geometric surface overlap
      var hits = 0
      var pIdx = 0
      for (k in 0 until sampleCount) {
        val base = pIdx * DepthPointExtractor.FLOATS_PER_POINT
        val lx = liveDepthPoints[base]
        val ly = liveDepthPoints[base + 1]
        val lz = liveDepthPoints[base + 2]
        pIdx += stride

        val mx = c * lx + s * lz + tx
        val my = ly + ty
        val mz = -s * lx + c * lz + tz
        if (worldStore.hasSolidSurfaceNear(mx, my, mz)) {
          hits++
        }
      }
      val hitRatio = hits.toFloat() / sampleCount.toFloat()
      if (hitRatio > bestHitRatio) {
        bestHitRatio = hitRatio
        bestIdx = i
      }

      // 2. Score Wi-Fi + EMF fingerprint proximity at transformed phone pose
      val phoneMapX = c * livePhoneX + s * livePhoneZ + tx
      val phoneMapY = livePhoneY + ty
      val phoneMapZ = -s * livePhoneX + c * livePhoneZ + tz
      val mapVoxel = worldStore.lookupSensorNear(phoneMapX, phoneMapY, phoneMapZ)

      var sensorFactor = 1.0f
      if (mapVoxel != null) {
        sensorFactor *= 1.35f // Bonus for being inside previously walked hallway/room space
        if (liveSensors.wifiRssiDbm.isFinite() && mapVoxel.wifiRssiDbm.isFinite()) {
          val diffDb = abs(liveSensors.wifiRssiDbm - mapVoxel.wifiRssiDbm)
          sensorFactor *= exp(-diffDb / 12.0f) + 0.2f
        }
        if (liveSensors.emfMagnitudeUt.isFinite() && mapVoxel.emfMagnitudeUt.isFinite()) {
          val diffUt = abs(liveSensors.emfMagnitudeUt - mapVoxel.emfMagnitudeUt)
          sensorFactor *= exp(-diffUt / 25.0f) + 0.25f
        }
      }

      // Non-linear geometric likelihood sharpens convergence on corners/walls
      val geomScore = 0.02f + hitRatio * hitRatio * 8.0f + hitRatio
      val w = geomScore * sensorFactor
      pWeights[i] = w
      weightSum += w
    }

    if (weightSum <= 1e-9f) return false
    for (i in 0 until NUM_PARTICLES) {
      pWeights[i] /= weightSum
    }

    // Compute weighted mean & spatial spread of the particle cloud
    var meanPhoneX = 0f
    var meanPhoneY = 0f
    var meanPhoneZ = 0f
    var sumCos = 0f
    var sumSin = 0f

    for (i in 0 until NUM_PARTICLES) {
      val w = pWeights[i]
      val c = cos(pYaw[i])
      val s = sin(pYaw[i])
      val px = c * livePhoneX + s * livePhoneZ + pTx[i]
      val py = livePhoneY + pTy[i]
      val pz = -s * livePhoneX + c * livePhoneZ + pTz[i]
      meanPhoneX += w * px
      meanPhoneY += w * py
      meanPhoneZ += w * pz
      sumCos += w * c
      sumSin += w * s
    }

    var varPos = 0f
    for (i in 0 until NUM_PARTICLES) {
      val w = pWeights[i]
      val c = cos(pYaw[i])
      val s = sin(pYaw[i])
      val dx = (c * livePhoneX + s * livePhoneZ + pTx[i]) - meanPhoneX
      val dy = (livePhoneY + pTy[i]) - meanPhoneY
      val dz = (-s * livePhoneX + c * livePhoneZ + pTz[i]) - meanPhoneZ
      varPos += w * (dx * dx + dy * dy + dz * dz)
    }
    val stdPos = sqrt(varPos.coerceAtLeast(0f))
    val angularConcentration = sqrt(sumCos * sumCos + sumSin * sumSin).coerceIn(0f, 1f)

    // Estimate convergence progress 10..99%
    val posScore = ((1.2f - stdPos) / 0.95f).coerceIn(0f, 1f)
    val hitScore = (bestHitRatio / 0.42f).coerceIn(0f, 1f)
    convergencePct = ((posScore * 0.45f + angularConcentration * 0.25f + hitScore * 0.30f) * 98f)
      .toInt()
      .coerceIn(8, 99)

    // Check lock criteria: tight cluster (< 26cm std), coherent heading (> 0.94), and strong wall match (>= 38% hits)
    if (stepCounter >= 6 && stdPos < 0.26f && angularConcentration > 0.94f && bestHitRatio >= 0.38f) {
      val meanYaw = atan2(sumSin, sumCos)
      val c = cos(meanYaw)
      val s = sin(meanYaw)
      val rotLiveX = c * livePhoneX + s * livePhoneZ
      val rotLiveZ = -s * livePhoneX + c * livePhoneZ
      setTransform(
        tx = meanPhoneX - rotLiveX,
        ty = meanPhoneY - livePhoneY,
        tz = meanPhoneZ - rotLiveZ,
        yaw = meanYaw
      )
      isActive = false
      isConverged = true
      convergencePct = 100
      return true
    }

    // Low-variance systematic resampling + annealed jitter
    val jitterPos = (0.04f + stdPos * 0.14f).coerceIn(0.03f, 0.22f)
    val jitterY = (0.015f + stdPos * 0.05f).coerceIn(0.01f, 0.06f)
    val jitterYaw = (0.03f + (1f - angularConcentration) * 0.25f).coerceIn(0.025f, 0.28f)

    val step = 1f / NUM_PARTICLES
    val r0 = rng.nextFloat() * step
    var cSum = pWeights[0]
    var j = 0

    for (m in 0 until NUM_PARTICLES) {
      val u = r0 + m * step
      while (u > cSum && j < NUM_PARTICLES - 1) {
        j++
        cSum += pWeights[j]
      }
      // Keep top elite particle untouched at slot 0
      if (m == 0) {
        nextTx[m] = pTx[bestIdx]
        nextTy[m] = pTy[bestIdx]
        nextTz[m] = pTz[bestIdx]
        nextYaw[m] = pYaw[bestIdx]
      } else {
        nextTx[m] = pTx[j] + (rng.nextGaussian().toFloat() * jitterPos)
        nextTy[m] = pTy[j] + (rng.nextGaussian().toFloat() * jitterY)
        nextTz[m] = pTz[j] + (rng.nextGaussian().toFloat() * jitterPos)
        nextYaw[m] = wrapAngle(pYaw[j] + (rng.nextGaussian().toFloat() * jitterYaw))
      }
    }

    System.arraycopy(nextTx, 0, pTx, 0, NUM_PARTICLES)
    System.arraycopy(nextTy, 0, pTy, 0, NUM_PARTICLES)
    System.arraycopy(nextTz, 0, pTz, 0, NUM_PARTICLES)
    System.arraycopy(nextYaw, 0, pYaw, 0, NUM_PARTICLES)
    return false
  }

  /**
   * Fills [outBuffer] with 3D world positions + golden color [x,y,z, r,g,b] of all 360 hypotheses
   * for live visual feedback in the 3D viewport!
   */
  fun writeParticleCloud(livePhoneX: Float, livePhoneY: Float, livePhoneZ: Float, outBuffer: FloatBuffer): Int {
    if (!isActive) return 0
    outBuffer.clear()
    var count = 0
    for (i in 0 until NUM_PARTICLES) {
      if (outBuffer.remaining() < 6) break
      val c = cos(pYaw[i])
      val s = sin(pYaw[i])
      val mx = c * livePhoneX + s * livePhoneZ + pTx[i]
      val my = livePhoneY + pTy[i]
      val mz = -s * livePhoneX + c * livePhoneZ + pTz[i]
      outBuffer.put(mx).put(my).put(mz).put(1.0f).put(0.82f).put(0.18f)
      count++
    }
    outBuffer.flip()
    return count
  }

  private fun setTransform(tx: Float, ty: Float, tz: Float, yaw: Float) {
    offsetTx = tx
    offsetTy = ty
    offsetTz = tz
    offsetYawRad = yaw
    cosYaw = cos(yaw)
    sinYaw = sin(yaw)
  }

  fun transformPointToMap(lx: Float, ly: Float, lz: Float, out: FloatArray, offset: Int = 0) {
    val c = cosYaw
    val s = sinYaw
    out[offset] = c * lx + s * lz + offsetTx
    out[offset + 1] = ly + offsetTy
    out[offset + 2] = -s * lx + c * lz + offsetTz
  }

  fun rotateVectorToMap(vx: Float, vy: Float, vz: Float, out: FloatArray, offset: Int = 0) {
    val c = cosYaw
    val s = sinYaw
    out[offset] = c * vx + s * vz
    out[offset + 1] = vy
    out[offset + 2] = -s * vx + c * vz
  }

  fun transformBatchDepthPointsInPlace(points: FloatArray, count: Int) {
    if (offsetTx == 0f && offsetTy == 0f && offsetTz == 0f && offsetYawRad == 0f) return
    val c = cosYaw
    val s = sinYaw
    val tx = offsetTx
    val ty = offsetTy
    val tz = offsetTz
    var idx = 0
    for (i in 0 until count) {
      val lx = points[idx]
      val ly = points[idx + 1]
      val lz = points[idx + 2]
      points[idx] = c * lx + s * lz + tx
      points[idx + 1] = ly + ty
      points[idx + 2] = -s * lx + c * lz + tz

      val nx = points[idx + 6]
      val nz = points[idx + 8]
      points[idx + 6] = c * nx + s * nz
      points[idx + 8] = -s * nx + c * nz
      idx += DepthPointExtractor.FLOATS_PER_POINT
    }
  }

  private fun wrapAngle(a: Float): Float {
    var r = (a + PI.toFloat()) % TWO_PI
    if (r < 0f) r += TWO_PI
    return r - PI.toFloat()
  }
}
