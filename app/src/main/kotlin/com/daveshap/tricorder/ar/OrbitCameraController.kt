package com.daveshap.tricorder.ar

import android.opengl.Matrix
import kotlin.math.cos
import kotlin.math.sin

/**
 * Interactive 3D Dollhouse orbit/pan/zoom camera controller.
 */
class OrbitCameraController {
  @Volatile var yawRad: Float = 0.65f
  @Volatile var pitchRad: Float = 0.60f
  @Volatile var distanceMeters: Float = 4.5f
  @Volatile var targetX: Float = 0f
  @Volatile var targetY: Float = 0f
  @Volatile var targetZ: Float = 0f
  private var centeredOnce = false

  fun centerOnIfFirstTime(x: Float, y: Float, z: Float) {
    if (!centeredOnce) {
      targetX = x
      targetY = y - 0.3f
      targetZ = z
      centeredOnce = true
    }
  }

  fun recenter(x: Float, y: Float, z: Float) {
    targetX = x
    targetY = y - 0.2f
    targetZ = z
    distanceMeters = 4.5f
  }

  fun onOrbitDrag(dxPx: Float, dyPx: Float) {
    yawRad -= dxPx * 0.007f
    pitchRad = (pitchRad + dyPx * 0.007f).coerceIn(-1.45f, 1.48f)
  }

  fun onPinchAndPan(scaleFactor: Float, panDxPx: Float, panDyPx: Float) {
    if (scaleFactor > 0f && scaleFactor.isFinite()) {
      distanceMeters = (distanceMeters / scaleFactor).coerceIn(0.6f, 35.0f)
    }
    val panScale = distanceMeters * 0.0016f
    val rightX = cos(yawRad)
    val rightZ = -sin(yawRad)
    targetX -= (rightX * panDxPx) * panScale
    targetZ -= (rightZ * panDxPx) * panScale
    targetY += panDyPx * panScale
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
    Matrix.perspectiveM(outProj, 0, 55f, aspect.coerceAtLeast(0.1f), 0.05f, 120f)
    Matrix.multiplyMM(outVp, 0, outProj, 0, outView, 0)
  }
}
