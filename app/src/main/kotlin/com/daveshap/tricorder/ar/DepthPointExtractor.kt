package com.daveshap.tricorder.ar

import android.media.Image
import android.opengl.Matrix
import com.google.ar.core.Camera
import com.google.ar.core.Frame
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.NotYetAvailableException
import java.nio.ByteOrder
import kotlin.math.abs
import kotlin.math.acos
import kotlin.math.sqrt

/**
 * Dense 3D point + surface-normal extractor with:
 * - ARCore dense 16-bit depth (`acquireDepthImage16Bits` + raw fallback)
 * - Silhouette edge-discontinuity filter (eliminates flying veil pixels on object borders)
 * - Fast-sweep angular/linear velocity gate (skips smeared motion-blurred frames)
 * - Downsampled 64x48 live metric depth grid for projective free-space ray carving (erases moving dogs/people!)
 */
class DepthPointExtractor {

  companion object {
    const val MAX_BATCH_POINTS = 5_400
    const val FLOATS_PER_POINT = 9 // wx, wy, wz, r, g, b, nx, ny, nz
    const val CARVE_GRID_W = 64
    const val CARVE_GRID_H = 48
    private const val MIN_DEPTH_METERS = 0.22f
    private const val MAX_DEPTH_METERS = 4.8f
    private const val MAX_ANGULAR_SPEED_RAD_S = 1.45f // ~83 deg/s fast pan gate
    private const val MAX_LINEAR_SPEED_M_S = 1.85f
  }

  val batchPoints = FloatArray(MAX_BATCH_POINTS * FLOATS_PER_POINT)

  // Live downsampled depth grid (meters, 0f = invalid) + camera transform for dynamic obstacle carving
  val carveDepthGrid = FloatArray(CARVE_GRID_W * CARVE_GRID_H)
  val worldToCameraMatrix = FloatArray(16)
  var fxNorm: Float = 1f
    private set
  var fyNorm: Float = 1f
    private set
  var cxNorm: Float = 0.5f
    private set
  var cyNorm: Float = 0.5f
    private set
  var hasValidCarveGrid: Boolean = false
    private set

  var isFastSweep: Boolean = false
    private set

  private val localPt = FloatArray(3)
  private val worldPt = FloatArray(3)
  private val rgbOut = FloatArray(3)
  private val camPoseMatrix = FloatArray(16)

  private var prevTimestampNs: Long = 0L
  private val prevQuat = FloatArray(4)
  private val prevPos = FloatArray(3)
  private val curQuat = FloatArray(4)

  fun extractWorldPoints(frame: Frame, camera: Camera, useDepthApi: Boolean): Int {
    hasValidCarveGrid = false
    if (camera.trackingState != TrackingState.TRACKING) {
      prevTimestampNs = 0L
      isFastSweep = false
      return 0
    }

    // 1. Check angular & linear velocity between frames to reject blurred fast sweeps
    val pose = camera.pose
    val nowNs = frame.timestamp
    pose.getRotationQuaternion(curQuat, 0)
    val tx = pose.tx()
    val ty = pose.ty()
    val tz = pose.tz()

    if (prevTimestampNs != 0L && nowNs > prevTimestampNs) {
      val dt = ((nowNs - prevTimestampNs) * 1e-9f).coerceIn(0.002f, 0.5f)
      val dot = (prevQuat[0] * curQuat[0] +
        prevQuat[1] * curQuat[1] +
        prevQuat[2] * curQuat[2] +
        prevQuat[3] * curQuat[3]).coerceIn(-1f, 1f)
      val angleRad = 2f * acos(abs(dot).coerceIn(0f, 1f))
      val omega = angleRad / dt

      val dx = tx - prevPos[0]
      val dy = ty - prevPos[1]
      val dz = tz - prevPos[2]
      val linSpeed = sqrt(dx * dx + dy * dy + dz * dz) / dt

      isFastSweep = (omega > MAX_ANGULAR_SPEED_RAD_S) || (linSpeed > MAX_LINEAR_SPEED_M_S)
    } else {
      isFastSweep = false
    }

    System.arraycopy(curQuat, 0, prevQuat, 0, 4)
    prevPos[0] = tx
    prevPos[1] = ty
    prevPos[2] = tz
    prevTimestampNs = nowNs

    if (isFastSweep) {
      return 0
    }

    var cameraImage: Image? = null
    try {
      cameraImage = try {
        frame.acquireCameraImage()
      } catch (_: NotYetAvailableException) {
        null
      } catch (_: Throwable) {
        null
      }

      if (useDepthApi) {
        val denseCount = extractFromDepthImage(frame, camera, cameraImage)
        if (denseCount > 0) return denseCount
      }

      return extractFromFeaturePointCloud(frame, tx, ty, tz)
    } finally {
      cameraImage?.close()
    }
  }

  private fun extractFromDepthImage(frame: Frame, camera: Camera, cameraImage: Image?): Int {
    var depthImage: Image? = null
    var rawConfidenceImage: Image? = null
    try {
      // Prefer dense multi-view AUTOMATIC depth; fallback to RAW depth if needed
      depthImage = try {
        frame.acquireDepthImage16Bits()
      } catch (_: Throwable) {
        frame.acquireRawDepthImage16Bits()
      }

      rawConfidenceImage = try {
        frame.acquireRawDepthConfidenceImage()
      } catch (_: Throwable) {
        null
      }

      val dw = depthImage.width
      val dh = depthImage.height
      if (dw <= 4 || dh <= 4) return 0

      val intrinsics = camera.imageIntrinsics
      val dims = intrinsics.imageDimensions
      val focal = intrinsics.focalLength
      val principal = intrinsics.principalPoint

      fxNorm = focal[0] / dims[0].toFloat()
      fyNorm = focal[1] / dims[1].toFloat()
      cxNorm = principal[0] / dims[0].toFloat()
      cyNorm = principal[1] / dims[1].toFloat()

      val fx = fxNorm * dw.toFloat()
      val fy = fyNorm * dh.toFloat()
      val cx = cxNorm * dw.toFloat()
      val cy = cyNorm * dh.toFloat()

      val depthPlane = depthImage.planes[0]
      val depthBuf = depthPlane.buffer.order(ByteOrder.nativeOrder())
      val depthRowStride = depthPlane.rowStride
      val depthPixelStride = depthPlane.pixelStride

      // Populate 64x48 downsampled metric depth grid for dynamic obstacle ray carving
      val pose = camera.pose
      pose.toMatrix(camPoseMatrix, 0)
      Matrix.invertM(worldToCameraMatrix, 0, camPoseMatrix, 0)

      for (gy in 0 until CARVE_GRID_H) {
        val sy = (gy * dh) / CARVE_GRID_H
        val rowBase = sy * depthRowStride
        val gridRow = gy * CARVE_GRID_W
        for (gx in 0 until CARVE_GRID_W) {
          val sx = (gx * dw) / CARVE_GRID_W
          val dMm = depthBuf.getShort(rowBase + sx * depthPixelStride).toInt() and 0xFFFF
          carveDepthGrid[gridRow + gx] = dMm * 0.001f
        }
      }
      hasValidCarveGrid = true

      val hasSameSizeConf = rawConfidenceImage != null &&
        rawConfidenceImage.width == dw &&
        rawConfidenceImage.height == dh
      val confPlane = if (hasSameSizeConf) rawConfidenceImage?.planes?.get(0) else null

      val camX = pose.tx()
      val camY = pose.ty()
      val camZ = pose.tz()

      // Dense stride (~72x54 = ~3,888 surface samples per depth update -> 5x faster room fill!)
      val step = (dw / 72).coerceAtLeast(2)
      var count = 0

      var py = step
      while (py < dh - step && count < MAX_BATCH_POINTS) {
        var px = step
        while (px < dw - step && count < MAX_BATCH_POINTS) {
          // Optional confidence check when raw confidence matches dimensions (relaxed threshold = 75)
          val confOk = if (confPlane != null) {
            val c = confPlane.buffer.get(py * confPlane.rowStride + px * confPlane.pixelStride).toInt() and 0xFF
            c >= 75
          } else {
            true
          }

          if (confOk) {
            val centerIdx = py * depthRowStride + px * depthPixelStride
            val depthMeters = (depthBuf.getShort(centerIdx).toInt() and 0xFFFF) * 0.001f

            if (depthMeters in MIN_DEPTH_METERS..MAX_DEPTH_METERS) {
              // Edge discontinuity filter: reject silhouette jump ("flying pixels")
              val rightMeters = (depthBuf.getShort(py * depthRowStride + (px + step) * depthPixelStride).toInt() and 0xFFFF) * 0.001f
              val downMeters = (depthBuf.getShort((py + step) * depthRowStride + px * depthPixelStride).toInt() and 0xFFFF) * 0.001f
              val maxAllowedJump = depthMeters * 0.12f + 0.04f

              if (rightMeters > MIN_DEPTH_METERS &&
                downMeters > MIN_DEPTH_METERS &&
                abs(depthMeters - rightMeters) < maxAllowedJump &&
                abs(depthMeters - downMeters) < maxAllowedJump
              ) {
                localPt[0] = (px - cx) * depthMeters / fx
                localPt[1] = -(py - cy) * depthMeters / fy
                localPt[2] = -depthMeters
                pose.transformPoint(localPt, 0, worldPt, 0)

                if (cameraImage != null) {
                  sampleYuvRgb(
                    image = cameraImage,
                    uNorm = (px + 0.5f) / dw.toFloat(),
                    vNorm = (py + 0.5f) / dh.toFloat(),
                    outRgb = rgbOut
                  )
                } else {
                  val shade = (1f - (depthMeters / MAX_DEPTH_METERS)).coerceIn(0.3f, 0.9f)
                  rgbOut[0] = shade * 0.65f
                  rgbOut[1] = shade * 0.85f
                  rgbOut[2] = shade
                }

                // Estimate local 3D surface normal from right/down depth neighbors, oriented toward camera!
                val rx = ((px + step) - cx) * rightMeters / fx - localPt[0]
                val ry = -(py - cy) * rightMeters / fy - localPt[1]
                val rz = -rightMeters - localPt[2]

                val dx = (px - cx) * downMeters / fx - localPt[0]
                val dy = -((py + step) - cy) * downMeters / fy - localPt[1]
                val dz = -downMeters - localPt[2]

                // Cross(down, right) points toward +Z (camera) in ARCore camera space
                var lnx = dy * rz - dz * ry
                var lny = dz * rx - dx * rz
                var lnz = dx * ry - dy * rx
                val nLen = sqrt(lnx * lnx + lny * lny + lnz * lnz)
                if (nLen > 1e-5f) {
                  lnx /= nLen
                  lny /= nLen
                  lnz /= nLen
                } else {
                  lnx = 0f
                  lny = 0f
                  lnz = 1f
                }
                if (lnz < 0f) {
                  lnx = -lnx
                  lny = -lny
                  lnz = -lnz
                }
                localPt[0] = lnx
                localPt[1] = lny
                localPt[2] = lnz
                val worldNorm = FloatArray(3)
                pose.rotateVector(localPt, 0, worldNorm, 0)

                // Ensure normal points toward camera
                val vx = camX - worldPt[0]
                val vy = camY - worldPt[1]
                val vz = camZ - worldPt[2]
                if (worldNorm[0] * vx + worldNorm[1] * vy + worldNorm[2] * vz < 0f) {
                  worldNorm[0] = -worldNorm[0]
                  worldNorm[1] = -worldNorm[1]
                  worldNorm[2] = -worldNorm[2]
                }

                val outBase = count * FLOATS_PER_POINT
                batchPoints[outBase] = worldPt[0]
                batchPoints[outBase + 1] = worldPt[1]
                batchPoints[outBase + 2] = worldPt[2]
                batchPoints[outBase + 3] = rgbOut[0]
                batchPoints[outBase + 4] = rgbOut[1]
                batchPoints[outBase + 5] = rgbOut[2]
                batchPoints[outBase + 6] = worldNorm[0]
                batchPoints[outBase + 7] = worldNorm[1]
                batchPoints[outBase + 8] = worldNorm[2]
                count++
              }
            }
          }
          px += step
        }
        py += step
      }
      return count
    } catch (_: NotYetAvailableException) {
      return 0
    } catch (_: Throwable) {
      return 0
    } finally {
      depthImage?.close()
      rawConfidenceImage?.close()
    }
  }

  private fun extractFromFeaturePointCloud(frame: Frame, camX: Float, camY: Float, camZ: Float): Int {
    return try {
      frame.acquirePointCloud().use { cloud ->
        val buf = cloud.points
        val totalFloats = buf.remaining()
        var count = 0
        var i = 0
        while (i + 3 < totalFloats && count < MAX_BATCH_POINTS) {
          val wx = buf.get(i)
          val wy = buf.get(i + 1)
          val wz = buf.get(i + 2)
          val conf = buf.get(i + 3)
          if (conf >= 0.35f) {
            var nx = camX - wx
            var ny = camY - wy
            var nz = camZ - wz
            val len = sqrt(nx * nx + ny * ny + nz * nz).coerceAtLeast(1e-4f)
            nx /= len
            ny /= len
            nz /= len

            val outBase = count * FLOATS_PER_POINT
            batchPoints[outBase] = wx
            batchPoints[outBase + 1] = wy
            batchPoints[outBase + 2] = wz
            batchPoints[outBase + 3] = 0.45f + 0.35f * conf
            batchPoints[outBase + 4] = 0.72f + 0.22f * conf
            batchPoints[outBase + 5] = 0.88f
            batchPoints[outBase + 6] = nx
            batchPoints[outBase + 7] = ny
            batchPoints[outBase + 8] = nz
            count++
          }
          i += 4
        }
        count
      }
    } catch (_: Throwable) {
      0
    }
  }

  private fun sampleYuvRgb(image: Image, uNorm: Float, vNorm: Float, outRgb: FloatArray) {
    val w = image.width
    val h = image.height
    val x = (uNorm * w).toInt().coerceIn(0, w - 1)
    val y = (vNorm * h).toInt().coerceIn(0, h - 1)

    val yPlane = image.planes[0]
    val uPlane = image.planes[1]
    val vPlane = image.planes[2]

    val yVal = (yPlane.buffer.get(y * yPlane.rowStride + x * yPlane.pixelStride).toInt() and 0xFF)
    val uvX = x shr 1
    val uvY = y shr 1
    val uVal = (uPlane.buffer.get(uvY * uPlane.rowStride + uvX * uPlane.pixelStride).toInt() and 0xFF) - 128
    val vVal = (vPlane.buffer.get(uvY * vPlane.rowStride + uvX * vPlane.pixelStride).toInt() and 0xFF) - 128

    val yf = yVal.toFloat()
    val r = (yf + 1.370705f * vVal) / 255f
    val g = (yf - 0.337633f * uVal - 0.698001f * vVal) / 255f
    val b = (yf + 1.732446f * uVal) / 255f

    outRgb[0] = r.coerceIn(0f, 1f)
    outRgb[1] = g.coerceIn(0f, 1f)
    outRgb[2] = b.coerceIn(0f, 1f)
  }
}
