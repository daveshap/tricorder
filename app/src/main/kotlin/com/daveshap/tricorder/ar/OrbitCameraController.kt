package com.daveshap.tricorder.ar

import android.opengl.Matrix
import kotlin.math.cos
import kotlin.math.sin

/**
 * Interactive 3D Dollhouse orbit/pan/zoom camera controller with smooth auto-follow mode.
 */
class OrbitCameraController {
  @Volatile var yawRad: Float = 0.65f
  @Volatile var pitchRad: Float = 0.62f
  @Volatile var distanceMeters: Float = 4.2f
  @Volatile var targetX: Float = 0f
  @Volatile var targetY: Float = 0f
  @Volatile var targetZ: Float = 0f
  @Volatile var autoFollow: Boolean = true
  private var centeredOnce = false

  fun updateFollowTarget(x: Float, y: Float, z: Float) {
    if (!centeredOnce) {
      targetX = x
      targetY = y - 0.15f
      targetZ = z
      centeredOnce = true
    } else if (autoFollow) {
      targetX = targetX * 0.90f + x * 0.10f
      targetY = targetY * 0.90f + (y - 0.15f) * 0.10f
      targetZ = targetZ * 0.90f + z * 0.10f
    }
  }

  fun recenterAndFollow(x: Float, y: Float, z: Float) {
    targetX = x
    targetY = y - 0.15f
    targetZ = z
    distanceMeters = 4.2f
    autoFollow = true
  }

  fun onOrbitDrag(dxPx: Float, dyPx: Float) {
    yawRad -= dxPx * 0.0075f
    pitchRad = (pitchRad + dyPx * 0.0075f).coerceIn(-1.40f, 1.48f)
  }

  fun onPinchAndPan(scaleFactor: Float, panDxPx: Float, panDyPx: Float) {
    if (scaleFactor > 0f && scaleFactor.isFinite()) {
      distanceMeters = (distanceMeters / scaleFactor).coerceIn(0.6f, 35.0f)
    }
    if (kotlin.math.abs(panDxPx) > 1.5f || kotlin.math.abs(panDyPx) > 1.5f) {
      autoFollow = false
      val panScale = distanceMeters * 0.0016f
      val rightX = cos(yawRad)
      val rightZ = -sin(yawRad)
      targetX -= (rightX * panDxPx) * panScale
      targetZ -= (rightZ * panDxPx) * panScale
      targetY += panDyPx * panScale
    }
  }

  fun computeViewProjection(aspect: Float, outView: FloatArray, outProj: FloatArray, outVp: FloatArray) {
    val cosPitch = cos(pitchRad)
    val eyeX = targetX + distanceMeters * cosPitch * sin(yawRad)
    val eyeY = targetY + distanceMeters * sin(pitchRad)
    val eyeZ = targetZ + distanceMeters * cosPitch * cos(yawRad)

    Matrix.setLookAtM(
      outView, 0,
      eyeX, eyeY, eyeZ,
      targetX, targetY, targetZ,
      0f, 1f, 0f
    )
    Matrix.perspectiveM(outProj, 0, 52f, aspect.coerceAtLeast(0.1f), 0.05f, 120f)
    Matrix.multiplyMM(outVp, 0, outProj, 0, outView, 0)
  }
}
