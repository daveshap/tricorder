package com.daveshap.tricorder.ar

import android.opengl.Matrix
import com.daveshap.tricorder.model.CameraDriveMode
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Super Mario 64 ("Lakitu") auto-orienting 3rd-person chase camera + damped inertial free-orbit controller.
 *
 * - CHASE_LAKITU: Smoothly trails behind and above the phone's horizontal world heading (ignoring roll/tilt seasickness),
 *   using shortest-arc angle wrapping so crossing +/-180 deg never snaps or spins around.
 * - FREE_ORBIT: Activated seamlessly the moment the user touches/drags the 3D viewport, preserving the exact current
 *   camera pose with exponential angular momentum damping and zero jump on multi-touch transitions.
 */
class OrbitCameraController {

  companion object {
    private const val DEFAULT_PITCH_RAD = 0.50f
    private const val DEFAULT_DISTANCE_M = 3.4f
    private const val TWO_PI = (PI * 2.0).toFloat()
    private const val HALF_PI_SAFE = 1.46f
  }

  private val lock = Any()

  @Volatile var driveMode: CameraDriveMode = CameraDriveMode.CHASE_LAKITU
    private set

  private var yawRad: Float = 0f
  private var pitchRad: Float = DEFAULT_PITCH_RAD
  private var distanceMeters: Float = DEFAULT_DISTANCE_M

  private var targetX: Float = 0f
  private var targetY: Float = 0f
  private var targetZ: Float = 0f

  // Angular momentum for buttery free-orbit flick damping
  private var velYaw: Float = 0f
  private var velPitch: Float = 0f
  private var userTouching: Boolean = false

  // Latest known phone state for instant Reset View
  private var lastPhoneX: Float = 0f
  private var lastPhoneY: Float = 0f
  private var lastPhoneZ: Float = 0f
  private var lastLookX: Float = 0f
  private var lastLookZ: Float = -1f
  private var initializedOnce = false

  /**
   * Called every render frame when ARCore has a valid pose.
   * [lookWorldX], [lookWorldZ] is the phone rear camera's optical axis (-Z local) projected into world XZ.
   */
  fun stepFrame(
    dtSec: Float,
    hasLivePose: Boolean,
    phoneX: Float,
    phoneY: Float,
    phoneZ: Float,
    lookWorldX: Float,
    lookWorldZ: Float
  ) {
    val dt = dtSec.coerceIn(0.001f, 0.1f)
    synchronized(lock) {
      if (hasLivePose) {
        lastPhoneX = phoneX
        lastPhoneY = phoneY
        lastPhoneZ = phoneZ
        val horizNorm = sqrt(lookWorldX * lookWorldX + lookWorldZ * lookWorldZ)
        if (horizNorm > 0.15f) {
          lastLookX = lookWorldX / horizNorm
          lastLookZ = lookWorldZ / horizNorm
        }
      }

      if (!initializedOnce && hasLivePose) {
        initializedOnce = true
        targetX = lastPhoneX + lastLookX * 0.55f
        targetY = lastPhoneY - 0.10f
        targetZ = lastPhoneZ + lastLookZ * 0.55f
        yawRad = atan2(-lastLookX, -lastLookZ)
        pitchRad = DEFAULT_PITCH_RAD
        distanceMeters = DEFAULT_DISTANCE_M
        return
      }

      if (driveMode == CameraDriveMode.CHASE_LAKITU && hasLivePose && !userTouching) {
        // Look slightly ahead of the phone along its horizontal heading
        val desiredTx = lastPhoneX + lastLookX * 0.65f
        val desiredTy = lastPhoneY - 0.12f
        val desiredTz = lastPhoneZ + lastLookZ * 0.65f

        val posAlpha = 1f - exp(-5.5f * dt)
        targetX += (desiredTx - targetX) * posAlpha
        targetY += (desiredTy - targetY) * posAlpha
        targetZ += (desiredTz - targetZ) * posAlpha

        // Smooth shortest-arc Lakitu yaw rotation behind phone heading
        val desiredYaw = atan2(-lastLookX, -lastLookZ)
        val deltaYaw = wrapSignedAngle(desiredYaw - yawRad)
        val yawAlpha = 1f - exp(-3.2f * dt)
        yawRad = wrapSignedAngle(yawRad + deltaYaw * yawAlpha)

        // Gently relax pitch toward comfortable elevated chase angle
        val pitchAlpha = 1f - exp(-2.5f * dt)
        pitchRad += (DEFAULT_PITCH_RAD - pitchRad) * pitchAlpha
      } else if (!userTouching) {
        // Apply inertial velocity damping in FREE_ORBIT
        if (abs(velYaw) > 1e-4f || abs(velPitch) > 1e-4f) {
          yawRad = wrapSignedAngle(yawRad + velYaw * dt)
          pitchRad = (pitchRad + velPitch * dt).coerceIn(-1.25f, HALF_PI_SAFE)
          val decay = exp(-6.5f * dt)
          velYaw *= decay
          velPitch *= decay
        }
      }
    }
  }

  fun onTouchBegin() {
    synchronized(lock) {
      userTouching = true
      velYaw = 0f
      velPitch = 0f
    }
  }

  fun onTouchEnd() {
    synchronized(lock) {
      userTouching = false
    }
  }

  fun onOrbitDrag(dxPx: Float, dyPx: Float, dtSec: Float = 0.016f) {
    // Guard against any spurious giant jump
    if (abs(dxPx) > 240f || abs(dyPx) > 240f) return
    synchronized(lock) {
      driveMode = CameraDriveMode.FREE_ORBIT
      val dYaw = -dxPx * 0.0062f
      val dPitch = dyPx * 0.0062f
      yawRad = wrapSignedAngle(yawRad + dYaw)
      pitchRad = (pitchRad + dPitch).coerceIn(-1.25f, HALF_PI_SAFE)

      val safeDt = dtSec.coerceIn(0.005f, 0.08f)
      val instVelYaw = dYaw / safeDt
      val instVelPitch = dPitch / safeDt
      velYaw = velYaw * 0.55f + instVelYaw * 0.45f
      velPitch = velPitch * 0.55f + instVelPitch * 0.45f
    }
  }

  fun onPinchAndPan(scaleFactor: Float, panDxPx: Float, panDyPx: Float) {
    synchronized(lock) {
      if (scaleFactor in 0.7f..1.4f) {
        distanceMeters = (distanceMeters / scaleFactor).coerceIn(0.55f, 40.0f)
      }
      if (abs(panDxPx) in 0.5f..200f || abs(panDyPx) in 0.5f..200f) {
        driveMode = CameraDriveMode.FREE_ORBIT
        velYaw = 0f
        velPitch = 0f
        val panScale = distanceMeters * 0.0014f
        val rightX = cos(yawRad)
        val rightZ = -sin(yawRad)
        targetX -= (rightX * panDxPx) * panScale
        targetZ -= (rightZ * panDxPx) * panScale
        targetY += panDyPx * panScale
      }
    }
  }

  fun setDriveMode(mode: CameraDriveMode) {
    synchronized(lock) {
      driveMode = mode
      velYaw = 0f
      velPitch = 0f
    }
  }

  /**
   * Persistent "Reset View" untangle action:
   * Restores comfortable distance, pitch, zero momentum, and snaps cleanly behind the phone
   * (or to [customCenter] when viewing an offline saved scan).
   */
  fun resetView(liveScanning: Boolean, customCenter: FloatArray? = null) {
    synchronized(lock) {
      velYaw = 0f
      velPitch = 0f
      userTouching = false
      pitchRad = DEFAULT_PITCH_RAD
      distanceMeters = DEFAULT_DISTANCE_M
      if (customCenter != null && customCenter.size >= 3) {
        driveMode = CameraDriveMode.FREE_ORBIT
        targetX = customCenter[0]
        targetY = customCenter[1]
        targetZ = customCenter[2]
        yawRad = 0.55f
      } else {
        driveMode = if (liveScanning) CameraDriveMode.CHASE_LAKITU else CameraDriveMode.FREE_ORBIT
        targetX = lastPhoneX + lastLookX * 0.55f
        targetY = lastPhoneY - 0.10f
        targetZ = lastPhoneZ + lastLookZ * 0.55f
        yawRad = atan2(-lastLookX, -lastLookZ)
      }
    }
  }

  fun focusOnHotspot(x: Float, y: Float, z: Float) {
    synchronized(lock) {
      driveMode = CameraDriveMode.FREE_ORBIT
      velYaw = 0f
      velPitch = 0f
      targetX = x
      targetY = y
      targetZ = z
      distanceMeters = 2.6f
      pitchRad = 0.58f
    }
  }

  fun computeBlueprintOrthoProjection(
    aspect: Float,
    outView: FloatArray,
    outProj: FloatArray,
    outVp: FloatArray
  ) {
    synchronized(lock) {
      val halfH = (distanceMeters * 0.85f).coerceIn(0.8f, 30f)
      val halfW = halfH * aspect.coerceAtLeast(0.1f)
      val upX = -sin(yawRad)
      val upZ = -cos(yawRad)
      Matrix.setLookAtM(
        outView, 0,
        targetX, targetY + 25f, targetZ,
        targetX, targetY, targetZ,
        upX, 0f, upZ
      )
      Matrix.orthoM(outProj, 0, -halfW, halfW, -halfH, halfH, 0.1f, 80f)
      Matrix.multiplyMM(outVp, 0, outProj, 0, outView, 0)
    }
  }

  fun computeViewProjection(
    aspect: Float,
    outView: FloatArray,
    outProj: FloatArray,
    outVp: FloatArray,
    outEyePos: FloatArray? = null,
    outTargetPos: FloatArray? = null
  ) {
    synchronized(lock) {
      val cosPitch = cos(pitchRad)
      val eyeX = targetX + distanceMeters * cosPitch * sin(yawRad)
      val eyeY = targetY + distanceMeters * sin(pitchRad)
      val eyeZ = targetZ + distanceMeters * cosPitch * cos(yawRad)

      if (outEyePos != null && outEyePos.size >= 3) {
        outEyePos[0] = eyeX
        outEyePos[1] = eyeY
        outEyePos[2] = eyeZ
      }
      if (outTargetPos != null && outTargetPos.size >= 3) {
        outTargetPos[0] = if (driveMode == CameraDriveMode.CHASE_LAKITU) lastPhoneX else targetX
        outTargetPos[1] = if (driveMode == CameraDriveMode.CHASE_LAKITU) lastPhoneY else targetY
        outTargetPos[2] = if (driveMode == CameraDriveMode.CHASE_LAKITU) lastPhoneZ else targetZ
      }

      Matrix.setLookAtM(
        outView, 0,
        eyeX, eyeY, eyeZ,
        targetX, targetY, targetZ,
        0f, 1f, 0f
      )
      Matrix.perspectiveM(outProj, 0, 52f, aspect.coerceAtLeast(0.1f), 0.05f, 140f)
      Matrix.multiplyMM(outVp, 0, outProj, 0, outView, 0)
    }
  }

  private fun wrapSignedAngle(a: Float): Float {
    var r = (a + PI.toFloat()) % TWO_PI
    if (r < 0f) r += TWO_PI
    return r - PI.toFloat()
  }
}
