package com.daveshap.tricorder.ar

import android.media.Image
import com.google.ar.core.Camera
import com.google.ar.core.Frame
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.NotYetAvailableException
import java.nio.ByteOrder

/**
 * Unprojects ARCore 16-bit Raw Depth + Confidence maps (fused with YUV_420_888 true-color RGB)
 * into metric 3D world space. Falls back to ARCore SLAM feature points while depth warms up.
 */
class DepthPointExtractor {

  companion object {
    private const val MAX_BATCH_POINTS = 2_400
    private const val MIN_DEPTH_CONFIDENCE = 145 // 0..255
    private const val MIN_DEPTH_METERS = 0.22f
    private const val MAX_DEPTH_METERS = 5.0f
  }

  val batchPoints = FloatArray(MAX_BATCH_POINTS * 6)
  private val localPt = FloatArray(3)
  private val worldPt = FloatArray(3)
  private val rgbOut = FloatArray(3)

  /**
   * Returns number of 3D RGB points written into [batchPoints].
   */
  fun extractWorldPoints(frame: Frame, camera: Camera, useRawDepth: Boolean): Int {
    if (camera.trackingState != TrackingState.TRACKING) return 0

    var cameraImage: Image? = null
    try {
      cameraImage = try {
        frame.acquireCameraImage()
      } catch (_: NotYetAvailableException) {
        null
      } catch (_: Throwable) {
        null
      }

      if (useRawDepth) {
        val rawCount = extractFromRawDepth(frame, camera, cameraImage)
        if (rawCount > 0) return rawCount
      }

      return extractFromFeaturePointCloud(frame)
    } finally {
      cameraImage?.close()
    }
  }

  private fun extractFromRawDepth(frame: Frame, camera: Camera, cameraImage: Image?): Int {
    var depthImage: Image? = null
    var confidenceImage: Image? = null
    try {
      depthImage = frame.acquireRawDepthImage16Bits()
      confidenceImage = frame.acquireRawDepthConfidenceImage()

      val dw = depthImage.width
      val dh = depthImage.height
      if (dw <= 0 || dh <= 0) return 0

      val intrinsics = camera.imageIntrinsics
      val dims = intrinsics.imageDimensions
      val focal = intrinsics.focalLength
      val principal = intrinsics.principalPoint

      val scaleX = dw.toFloat() / dims[0].toFloat()
      val scaleY = dh.toFloat() / dims[1].toFloat()
      val fx = focal[0] * scaleX
      val fy = focal[1] * scaleY
      val cx = principal[0] * scaleX
      val cy = principal[1] * scaleY

      val depthPlane = depthImage.planes[0]
      val depthBuf = depthPlane.buffer.order(ByteOrder.nativeOrder())
      val depthRowStride = depthPlane.rowStride
      val depthPixelStride = depthPlane.pixelStride

      val confPlane = confidenceImage.planes[0]
      val confBuf = confPlane.buffer
      val confRowStride = confPlane.rowStride
      val confPixelStride = confPlane.pixelStride

      val pose = camera.pose
      // Stride dynamically so each frame yields ~800-1800 crisp points without CPU spikes
      val step = (dw / 48).coerceAtLeast(3)

      var count = 0
      var py = step / 2
      while (py < dh && count < MAX_BATCH_POINTS) {
        var px = step / 2
        while (px < dw && count < MAX_BATCH_POINTS) {
          val confIdx = py * confRowStride + px * confPixelStride
          val confidence = confBuf.get(confIdx).toInt() and 0xFF
          if (confidence >= MIN_DEPTH_CONFIDENCE) {
            val depthByteIdx = py * depthRowStride + px * depthPixelStride
            val depthMm = depthBuf.getShort(depthByteIdx).toInt() and 0xFFFF
            val depthMeters = depthMm * 0.001f

            if (depthMeters in MIN_DEPTH_METERS..MAX_DEPTH_METERS) {
              // Sensor image coordinates (+X right, +Y down) -> ARCore camera space (+X right, +Y up, -Z forward)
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
                val shade = (1f - (depthMeters / MAX_DEPTH_METERS)).coerceIn(0.25f, 0.9f)
                rgbOut[0] = shade * 0.6f
                rgbOut[1] = shade * 0.85f
                rgbOut[2] = shade
              }

              val outBase = count * 6
              batchPoints[outBase] = worldPt[0]
              batchPoints[outBase + 1] = worldPt[1]
              batchPoints[outBase + 2] = worldPt[2]
              batchPoints[outBase + 3] = rgbOut[0]
              batchPoints[outBase + 4] = rgbOut[1]
              batchPoints[outBase + 5] = rgbOut[2]
              count++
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
      confidenceImage?.close()
    }
  }

  private fun extractFromFeaturePointCloud(frame: Frame): Int {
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
            val outBase = count * 6
            batchPoints[outBase] = wx
            batchPoints[outBase + 1] = wy
            batchPoints[outBase + 2] = wz
            batchPoints[outBase + 3] = 0.42f + 0.35f * conf
            batchPoints[outBase + 4] = 0.72f + 0.25f * conf
            batchPoints[outBase + 5] = 0.88f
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
