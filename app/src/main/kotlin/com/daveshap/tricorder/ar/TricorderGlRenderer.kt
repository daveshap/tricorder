package com.daveshap.tricorder.ar

import android.opengl.GLES11Ext
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.SensorLayer
import com.daveshap.tricorder.model.ViewMode
import com.daveshap.tricorder.spatial.SpatialWorldStore
import com.daveshap.tricorder.spatial.allocateDirectFloatBuffer
import com.google.ar.core.Coordinates2d
import com.google.ar.core.Frame
import com.google.ar.core.Pose
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * OpenGL ES 3.0 renderer handling:
 * - ARCore live camera feed (AR X-Ray mode)
 * - 3D Dollhouse metric grid, origin axes, phone frustum & trajectory trail (3D Map mode)
 * - 150k-point true-color 3D structural point cloud
 * - Volumetric glowing 3D sensor heatmap spheres + 3D EMF magnetic vector arrows
 */
class TricorderGlRenderer(
  private val worldStore: SpatialWorldStore,
  val orbitCamera: OrbitCameraController,
  private val latestSensorsProvider: () -> LiveSensorSnapshot,
  private val onFrameTelemetry: (
    isTracking: Boolean,
    status: String,
    px: Float,
    py: Float,
    pz: Float
  ) -> Unit
) : GLSurfaceView.Renderer {

  @Volatile var session: Session? = null
  @Volatile var displayRotation: Int = 0
  @Volatile var useRawDepth: Boolean = false

  @Volatile var viewMode: ViewMode = ViewMode.AR_XRAY
  @Volatile var activeLayer: SensorLayer = SensorLayer.WIFI
  @Volatile var selectedWifiBssid: String? = null
  @Volatile var isRecording: Boolean = true
  @Volatile var showStructure: Boolean = true
  @Volatile var showSensors: Boolean = true
  @Volatile var sliceEnabled: Boolean = false
  @Volatile var sliceCeilingMeters: Float = 3.0f

  private var viewportWidth = 1
  private var viewportHeight = 1
  private var viewportChanged = true

  private var cameraTextureId = -1
  private val depthExtractor = DepthPointExtractor()

  // Camera background quad
  private val quadCoords: FloatBuffer = allocateDirectFloatBuffer(8).apply {
    put(floatArrayOf(-1f, -1f, 1f, -1f, -1f, 1f, 1f, 1f))
    flip()
  }
  private val quadTexCoords: FloatBuffer = allocateDirectFloatBuffer(8)
  private var texCoordsInitialized = false

  // Direct GL geometry buffers
  private val structureBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_STRUCTURE_VOXELS * SpatialWorldStore.STRUCT_FLOATS_PER_VERTEX
  )
  private var cachedStructureCount = 0

  private val sensorPointBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_SENSOR_VOXELS * SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX
  )
  private val emfVectorBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_SENSOR_VOXELS * 12 // 2 vertices * 6 floats (x,y,z,r,g,b)
  )
  private var cachedSensorCount = 0
  private var cachedEmfVectorVertices = 0

  private val trajectoryBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_TRAJECTORY_POINTS * 3
  )

  private lateinit var gridBuffer: FloatBuffer
  private var gridVertexCount = 0

  private val deviceGizmoBuffer: FloatBuffer = allocateDirectFloatBuffer(12 * 6)

  // Shader programs
  private var bgProgram = 0
  private var structPointProgram = 0
  private var sensorSphereProgram = 0
  private var lineProgram = 0

  // Matrices & scratch vectors
  private val viewMatrix = FloatArray(16)
  private val projMatrix = FloatArray(16)
  private val vpMatrix = FloatArray(16)
  private val sensorVecLocal = FloatArray(3)
  private val sensorVecWorld = FloatArray(3)
  private var frameCounter = 0
  private var lastRebuiltLayer: SensorLayer? = null
  private var lastRebuiltBssid: String? = null
  private var lastSliceEnabled = false
  private var lastSliceY = 3.0f

  fun notifyViewportChanged(rotation: Int, width: Int, height: Int) {
    displayRotation = rotation
    if (width > 0 && height > 0) {
      viewportWidth = width
      viewportHeight = height
      viewportChanged = true
    }
  }

  override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
    GLES30.glClearColor(0.035f, 0.05f, 0.08f, 1.0f)

    // External OES texture for ARCore camera feed
    val textures = IntArray(1)
    GLES30.glGenTextures(1, textures, 0)
    cameraTextureId = textures[0]
    GLES30.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTextureId)
    GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES30.GL_TEXTURE_WRAP_S, GLES30.GL_CLAMP_TO_EDGE)
    GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES30.GL_TEXTURE_WRAP_T, GLES30.GL_CLAMP_TO_EDGE)
    GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES30.GL_TEXTURE_MIN_FILTER, GLES30.GL_LINEAR)
    GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES30.GL_TEXTURE_MAG_FILTER, GLES30.GL_LINEAR)

    bgProgram = compileProgram(BG_VERT_SHADER, BG_FRAG_SHADER)
    structPointProgram = compileProgram(STRUCT_VERT_SHADER, STRUCT_FRAG_SHADER)
    sensorSphereProgram = compileProgram(SENSOR_VERT_SHADER, SENSOR_FRAG_SHADER)
    lineProgram = compileProgram(LINE_VERT_SHADER, LINE_FRAG_SHADER)

    buildReferenceGrid()
  }

  override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
    viewportWidth = width.coerceAtLeast(1)
    viewportHeight = height.coerceAtLeast(1)
    viewportChanged = true
    GLES30.glViewport(0, 0, viewportWidth, viewportHeight)
  }

  override fun onDrawFrame(gl: GL10?) {
    GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

    val activeSession = session
    var currentPose: Pose? = null
    var displayPose: Pose? = null
    var isTracking = false
    var statusText = "AR Session Paused"
    var arFrame: Frame? = null

    if (activeSession != null) {
      try {
        activeSession.setCameraTextureName(cameraTextureId)
        if (viewportChanged) {
          activeSession.setDisplayGeometry(displayRotation, viewportWidth, viewportHeight)
          viewportChanged = false
        }
        val frame = activeSession.update()
        arFrame = frame

        if (frame.hasDisplayGeometryChanged() || !texCoordsInitialized) {
          quadCoords.position(0)
          quadTexCoords.position(0)
          frame.transformCoordinates2d(
            Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES,
            quadCoords,
            Coordinates2d.TEXTURE_NORMALIZED,
            quadTexCoords
          )
          texCoordsInitialized = true
        }

        val camera = frame.camera
        isTracking = camera.trackingState == TrackingState.TRACKING
        statusText = if (isTracking) {
          "6-DoF SLAM LOCKED"
        } else {
          "Searching for visual features (${camera.trackingFailureReason})"
        }

        if (isTracking) {
          currentPose = camera.pose
          displayPose = camera.displayOrientedPose
          orbitCamera.centerOnIfFirstTime(displayPose.tx(), displayPose.ty(), displayPose.tz())

          frameCounter++
          if (isRecording) {
            // Unproject 3D depth every 3rd frame (~10 Hz) to keep thermals cool & 60 FPS locked
            if (frameCounter % 3 == 0) {
              val extracted = depthExtractor.extractWorldPoints(frame, camera, useRawDepth)
              if (extracted > 0) {
                worldStore.addStructurePoints(depthExtractor.batchPoints, extracted)
              }
            }
            // Fuse multi-sensor snapshot at exact 3D phone position (~10 Hz)
            if (frameCounter % 3 == 1) {
              val snap = latestSensorsProvider()
              sensorVecLocal[0] = snap.emfSensorBx
              sensorVecLocal[1] = snap.emfSensorBy
              sensorVecLocal[2] = snap.emfSensorBz
              displayPose.rotateVector(sensorVecLocal, 0, sensorVecWorld, 0)

              worldStore.recordSensorPoseSample(
                wx = displayPose.tx(),
                wy = displayPose.ty(),
                wz = displayPose.tz(),
                emfWorldX = sensorVecWorld[0],
                emfWorldY = sensorVecWorld[1],
                emfWorldZ = sensorVecWorld[2],
                snapshot = snap
              )
            }
          }

          if (viewMode == ViewMode.AR_XRAY) {
            camera.getViewMatrix(viewMatrix, 0)
            camera.getProjectionMatrix(projMatrix, 0, 0.05f, 60.0f)
            Matrix.multiplyMM(vpMatrix, 0, projMatrix, 0, viewMatrix, 0)
          }
        }
      } catch (_: Throwable) {
        // Session may momentarily transition during lifecycle resume/pause
      }
    }

    val mode = viewMode
    if (mode == ViewMode.AR_XRAY && arFrame != null && texCoordsInitialized) {
      drawCameraBackground()
    }

    if (mode == ViewMode.DOLLHOUSE_3D || !isTracking) {
      val aspect = viewportWidth.toFloat() / viewportHeight.toFloat()
      orbitCamera.computeViewProjection(aspect, viewMatrix, projMatrix, vpMatrix)
    }

    GLES30.glEnable(GLES30.GL_DEPTH_TEST)
    GLES30.glDepthMask(true)

    if (mode == ViewMode.DOLLHOUSE_3D) {
      drawReferenceGrid()
      drawTrajectoryAndPhoneGizmo(displayPose ?: currentPose)
    }

    val sliceActive = sliceEnabled
    val sliceY = sliceCeilingMeters
    val sliceChanged = (sliceActive != lastSliceEnabled) || (sliceY != lastSliceY)

    // 1) Draw Structural 3D RGB Point Cloud
    if (showStructure) {
      if (worldStore.structureDirty || sliceChanged) {
        cachedStructureCount = worldStore.syncStructureBuffer(structureBuffer, sliceActive, sliceY)
      }
      if (cachedStructureCount > 0) {
        drawStructurePoints(
          count = cachedStructureCount,
          pointScale = if (mode == ViewMode.AR_XRAY) 11.0f else 14.0f,
          alpha = if (mode == ViewMode.AR_XRAY) 0.68f else 0.95f
        )
      }
    }

    // 2) Draw Volumetric 3D Sensor Heatmap & Vector Field
    val layer = activeLayer
    val bssid = selectedWifiBssid
    if (showSensors) {
      if (worldStore.sensorDirty || layer != lastRebuiltLayer || bssid != lastRebuiltBssid || sliceChanged) {
        val (pts, vecs) = worldStore.buildSensorBuffers(
          layer = layer,
          selectedWifiBssid = bssid,
          sliceEnabled = sliceActive,
          sliceCeilingY = sliceY,
          pointBuffer = sensorPointBuffer,
          vectorLineBuffer = emfVectorBuffer
        )
        cachedSensorCount = pts
        cachedEmfVectorVertices = vecs
        lastRebuiltLayer = layer
        lastRebuiltBssid = bssid
      }

      if (cachedEmfVectorVertices > 0 && layer == SensorLayer.EMF) {
        drawColoredLines(emfVectorBuffer, cachedEmfVectorVertices, lineWidth = 4.0f)
      }
      if (cachedSensorCount > 0) {
        drawSensorVolumeSpheres(
          count = cachedSensorCount,
          spherePixelScale = if (mode == ViewMode.AR_XRAY) 68.0f else 56.0f
        )
      }
    }

    lastSliceEnabled = sliceActive
    lastSliceY = sliceY

    val p = displayPose ?: currentPose
    if (frameCounter % 4 == 0) {
      onFrameTelemetry(
        isTracking,
        statusText,
        p?.tx() ?: 0f,
        p?.ty() ?: 0f,
        p?.tz() ?: 0f
      )
    }
  }

  private fun drawCameraBackground() {
    GLES30.glDisable(GLES30.GL_DEPTH_TEST)
    GLES30.glDepthMask(false)
    GLES30.glUseProgram(bgProgram)

    GLES30.glActiveTexture(GLES30.GL_TEXTURE0)
    GLES30.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTextureId)
    GLES30.glUniform1i(GLES30.glGetUniformLocation(bgProgram, "uTexture"), 0)

    val posLoc = GLES30.glGetAttribLocation(bgProgram, "aPosition")
    val texLoc = GLES30.glGetAttribLocation(bgProgram, "aTexCoord")

    quadCoords.position(0)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 2, GLES30.GL_FLOAT, false, 0, quadCoords)

    quadTexCoords.position(0)
    GLES30.glEnableVertexAttribArray(texLoc)
    GLES30.glVertexAttribPointer(texLoc, 2, GLES30.GL_FLOAT, false, 0, quadTexCoords)

    GLES30.glDrawArrays(GLES30.GL_TRIANGLE_STRIP, 0, 4)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(texLoc)
    GLES30.glDepthMask(true)
  }

  private fun drawStructurePoints(count: Int, pointScale: Float, alpha: Float) {
    GLES30.glUseProgram(structPointProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(structPointProgram, "uVP"), 1, false, vpMatrix, 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uPointScale"), pointScale)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uAlpha"), alpha)

    if (alpha < 0.99f) {
      GLES30.glEnable(GLES30.GL_BLEND)
      GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
    }

    val stride = SpatialWorldStore.STRUCT_FLOATS_PER_VERTEX * 4
    val posLoc = GLES30.glGetAttribLocation(structPointProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(structPointProgram, "aColor")

    structureBuffer.position(0)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, structureBuffer)

    structureBuffer.position(3)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, stride, structureBuffer)

    GLES30.glDrawArrays(GLES30.GL_POINTS, 0, count)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
    GLES30.glDisable(GLES30.GL_BLEND)
  }

  private fun drawSensorVolumeSpheres(count: Int, spherePixelScale: Float) {
    GLES30.glEnable(GLES30.GL_BLEND)
    GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
    // Depth test stays enabled so walls occlude distant rooms, while depthMask=false lets translucent voxels blend cleanly!
    GLES30.glDepthMask(false)

    GLES30.glUseProgram(sensorSphereProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(sensorSphereProgram, "uVP"), 1, false, vpMatrix, 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(sensorSphereProgram, "uPointScale"), spherePixelScale)

    val stride = SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX * 4
    val posLoc = GLES30.glGetAttribLocation(sensorSphereProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(sensorSphereProgram, "aColor")

    sensorPointBuffer.position(0)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, sensorPointBuffer)

    sensorPointBuffer.position(3)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 4, GLES30.GL_FLOAT, false, stride, sensorPointBuffer)

    GLES30.glDrawArrays(GLES30.GL_POINTS, 0, count)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
    GLES30.glDepthMask(true)
    GLES30.glDisable(GLES30.GL_BLEND)
  }

  private fun buildReferenceGrid() {
    val halfExtent = 10 // -10m..+10m at 1m spacing
    val lineCount = (halfExtent * 2 + 1) * 2 + 3 // grid lines + X/Y/Z axes
    gridVertexCount = lineCount * 2
    gridBuffer = allocateDirectFloatBuffer(gridVertexCount * 6)
    val floorY = -1.2f

    for (i in -halfExtent..halfExtent) {
      val f = i.toFloat()
      val bright = if (i == 0) 0.28f else 0.13f
      // Z-parallel line
      putColoredVertex(gridBuffer, f, floorY, -halfExtent.toFloat(), bright * 0.7f, bright * 0.9f, bright * 1.2f)
      putColoredVertex(gridBuffer, f, floorY, halfExtent.toFloat(), bright * 0.7f, bright * 0.9f, bright * 1.2f)
      // X-parallel line
      putColoredVertex(gridBuffer, -halfExtent.toFloat(), floorY, f, bright * 0.7f, bright * 0.9f, bright * 1.2f)
      putColoredVertex(gridBuffer, halfExtent.toFloat(), floorY, f, bright * 0.7f, bright * 0.9f, bright * 1.2f)
    }
    // Origin XYZ Triad (0.5m)
    putColoredVertex(gridBuffer, 0f, 0f, 0f, 1f, 0.25f, 0.25f)
    putColoredVertex(gridBuffer, 0.5f, 0f, 0f, 1f, 0.25f, 0.25f)
    putColoredVertex(gridBuffer, 0f, 0f, 0f, 0.25f, 1f, 0.4f)
    putColoredVertex(gridBuffer, 0f, 0.5f, 0f, 0.25f, 1f, 0.4f)
    putColoredVertex(gridBuffer, 0f, 0f, 0f, 0.3f, 0.6f, 1f)
    putColoredVertex(gridBuffer, 0f, 0f, 0.5f, 0.3f, 0.6f, 1f)
    gridBuffer.flip()
  }

  private fun drawReferenceGrid() {
    drawColoredLines(gridBuffer, gridVertexCount, lineWidth = 1.5f)
  }

  private fun drawTrajectoryAndPhoneGizmo(pose: Pose?) {
    val trajCount = worldStore.copyTrajectoryBuffer(trajectoryBuffer)
    if (trajCount >= 2) {
      // Render trajectory breadcrumb ribbon in cyan
      GLES30.glUseProgram(structPointProgram)
      GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(structPointProgram, "uVP"), 1, false, vpMatrix, 0)
      GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uPointScale"), 6.0f)
      GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uAlpha"), 0.85f)

      val posLoc = GLES30.glGetAttribLocation(structPointProgram, "aPosition")
      val colLoc = GLES30.glGetAttribLocation(structPointProgram, "aColor")
      trajectoryBuffer.position(0)
      GLES30.glEnableVertexAttribArray(posLoc)
      GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, 12, trajectoryBuffer)
      GLES30.glDisableVertexAttribArray(colLoc)
      GLES30.glVertexAttrib3f(colLoc, 0.0f, 0.95f, 1.0f)
      GLES30.glLineWidth(2.5f)
      GLES30.glDrawArrays(GLES30.GL_LINE_STRIP, 0, trajCount)
      GLES30.glDisableVertexAttribArray(posLoc)
    }

    if (pose != null) {
      deviceGizmoBuffer.clear()
      val ox = pose.tx()
      val oy = pose.ty()
      val oz = pose.tz()

      // Camera frustum pyramid pointing along -Z (rear camera optical axis)
      val corners = arrayOf(
        floatArrayOf(-0.10f, -0.16f, -0.28f),
        floatArrayOf(0.10f, -0.16f, -0.28f),
        floatArrayOf(0.10f, 0.16f, -0.28f),
        floatArrayOf(-0.10f, 0.16f, -0.28f)
      )
      val worldCorners = Array(4) { FloatArray(3) }
      for (i in 0..3) {
        pose.transformPoint(corners[i], 0, worldCorners[i], 0)
        putColoredVertex(deviceGizmoBuffer, ox, oy, oz, 0f, 1f, 0.9f)
        putColoredVertex(deviceGizmoBuffer, worldCorners[i][0], worldCorners[i][1], worldCorners[i][2], 0f, 1f, 0.9f)
      }
      for (i in 0..3) {
        val next = (i + 1) % 4
        putColoredVertex(deviceGizmoBuffer, worldCorners[i][0], worldCorners[i][1], worldCorners[i][2], 1f, 0.85f, 0.2f)
        putColoredVertex(deviceGizmoBuffer, worldCorners[next][0], worldCorners[next][1], worldCorners[next][2], 1f, 0.85f, 0.2f)
      }
      deviceGizmoBuffer.flip()
      drawColoredLines(deviceGizmoBuffer, 16, lineWidth = 3.0f)
    }
  }

  private fun drawColoredLines(buffer: FloatBuffer, vertexCount: Int, lineWidth: Float) {
    if (vertexCount <= 0) return
    GLES30.glUseProgram(lineProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(lineProgram, "uVP"), 1, false, vpMatrix, 0)
    GLES30.glLineWidth(lineWidth)

    val stride = 6 * 4
    val posLoc = GLES30.glGetAttribLocation(lineProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(lineProgram, "aColor")

    buffer.position(0)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, buffer)

    buffer.position(3)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, stride, buffer)

    GLES30.glDrawArrays(GLES30.GL_LINES, 0, vertexCount)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
  }

  private fun putColoredVertex(buf: FloatBuffer, x: Float, y: Float, z: Float, r: Float, g: Float, b: Float) {
    buf.put(x).put(y).put(z).put(r).put(g).put(b)
  }

  private fun compileProgram(vertSrc: String, fragSrc: String): Int {
    val vs = compileShader(GLES30.GL_VERTEX_SHADER, vertSrc)
    val fs = compileShader(GLES30.GL_FRAGMENT_SHADER, fragSrc)
    val prog = GLES30.glCreateProgram()
    GLES30.glAttachShader(prog, vs)
    GLES30.glAttachShader(prog, fs)
    GLES30.glLinkProgram(prog)
    return prog
  }

  private fun compileShader(type: Int, src: String): Int {
    val shader = GLES30.glCreateShader(type)
    GLES30.glShaderSource(shader, src)
    GLES30.glCompileShader(shader)
    return shader
  }

  companion object {
    private const val BG_VERT_SHADER = """
      #version 300 es
      in vec2 aPosition;
      in vec2 aTexCoord;
      out vec2 vTexCoord;
      void main() {
        gl_Position = vec4(aPosition, 0.0, 1.0);
        vTexCoord = aTexCoord;
      }
    """

    private const val BG_FRAG_SHADER = """
      #version 300 es
      #extension GL_OES_EGL_image_external_essl3 : require
      precision mediump float;
      uniform samplerExternalOES uTexture;
      in vec2 vTexCoord;
      out vec4 fragColor;
      void main() {
        vec3 cam = texture(uTexture, vTexCoord).rgb;
        // Subtle contrast darken so overlaid 3D heatmaps & HUD stay razor-legible
        fragColor = vec4(cam * 0.86, 1.0);
      }
    """

    private const val STRUCT_VERT_SHADER = """
      #version 300 es
      uniform mat4 uVP;
      uniform float uPointScale;
      uniform float uAlpha;
      in vec3 aPosition;
      in vec3 aColor;
      out vec4 vColor;
      void main() {
        vec4 clip = uVP * vec4(aPosition, 1.0);
        gl_Position = clip;
        float dist = max(clip.w, 0.25);
        gl_PointSize = clamp(uPointScale / dist, 2.0, 14.0);
        vColor = vec4(aColor, uAlpha);
      }
    """

    private const val STRUCT_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      in vec4 vColor;
      out vec4 fragColor;
      void main() {
        vec2 c = gl_PointCoord - vec2(0.5);
        if (dot(c, c) > 0.25) discard;
        fragColor = vColor;
      }
    """

    private const val SENSOR_VERT_SHADER = """
      #version 300 es
      uniform mat4 uVP;
      uniform float uPointScale;
      in vec3 aPosition;
      in vec4 aColor;
      out vec4 vColor;
      void main() {
        vec4 clip = uVP * vec4(aPosition, 1.0);
        gl_Position = clip;
        float dist = max(clip.w, 0.35);
        gl_PointSize = clamp(uPointScale / dist, 6.0, 96.0);
        vColor = aColor;
      }
    """

    private const val SENSOR_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      in vec4 vColor;
      out vec4 fragColor;
      void main() {
        vec2 uv = (gl_PointCoord - vec2(0.5)) * 2.0;
        float r2 = dot(uv, uv);
        if (r2 > 1.0) discard;
        // Gaussian radial falloff -> volumetric 3D splat appearance!
        float gaussian = exp(-2.8 * r2);
        float coreBoost = smoothstep(0.35, 0.0, r2) * 0.25;
        vec3 col = clamp(vColor.rgb + vec3(coreBoost), 0.0, 1.0);
        fragColor = vec4(col, vColor.a * gaussian);
      }
    """

    private const val LINE_VERT_SHADER = """
      #version 300 es
      uniform mat4 uVP;
      in vec3 aPosition;
      in vec3 aColor;
      out vec3 vColor;
      void main() {
        gl_Position = uVP * vec4(aPosition, 1.0);
        vColor = aColor;
      }
    """

    private const val LINE_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      in vec3 vColor;
      out vec4 fragColor;
      void main() {
        fragColor = vec4(vColor, 0.92);
      }
    """
  }
}
