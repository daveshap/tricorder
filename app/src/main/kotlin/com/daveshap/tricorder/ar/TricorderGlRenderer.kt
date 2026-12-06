package com.daveshap.tricorder.ar

import android.opengl.GLES11Ext
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.os.SystemClock
import com.daveshap.tricorder.diagnostics.TricorderDiagnostics
import com.daveshap.tricorder.model.CvVisualStyle
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.SensorFieldMode
import com.daveshap.tricorder.model.SensorLayer
import com.daveshap.tricorder.model.SurfaceRenderMode
import com.daveshap.tricorder.model.ViewMode
import com.daveshap.tricorder.spatial.SpatialWorldStore
import com.daveshap.tricorder.spatial.allocateDirectFloatBuffer
import com.google.ar.core.Coordinates2d
import com.google.ar.core.Frame
import com.google.ar.core.Pose
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import java.nio.FloatBuffer
import java.util.concurrent.Executors
import java.util.concurrent.atomic.AtomicBoolean
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * Dual-Viewport OpenGL ES 3.0 Renderer (v0.3):
 * - Off-thread double-buffered Solid Surface Mesher + Shepard-Gaussian IDW Heatmap Extrapolator (locked 60 FPS)
 * - Mario 64 Lakitu horizontal-heading chase camera + damped inertial free-orbit
 * - Dynamic obstacle free-space ray carving (erases moving dogs/bystanders & fast-sweep ghosts)
 */
class TricorderGlRenderer(
  private val worldStore: SpatialWorldStore,
  val orbitCamera: OrbitCameraController,
  private val latestSensorsProvider: () -> LiveSensorSnapshot,
  private val onFrameTelemetry: (
    isTracking: Boolean,
    fastSweep: Boolean,
    status: String,
    px: Float,
    py: Float,
    pz: Float,
    cvFeatures: Int,
    fps: Int
  ) -> Unit
) : GLSurfaceView.Renderer {

  companion object {
    const val SPLIT_MAP_BOTTOM_FRAC = 0.175f
    const val SPLIT_MAP_TOP_FRAC = 0.485f
    const val SPLIT_CV_BOTTOM_FRAC = 0.500f
    const val SPLIT_CV_TOP_FRAC = 0.810f
    private const val MAX_CV_FEATURES = 1024

    private val BG_VERT_SHADER = """
      #version 300 es
      in vec2 aPosition;
      in vec2 aTexCoord;
      out vec2 vTexCoord;
      void main() {
        gl_Position = vec4(aPosition, 0.0, 1.0);
        vTexCoord = aTexCoord;
      }
    """.trimIndent()

    private val BG_FRAG_SHADER = """
      #version 300 es
      #extension GL_OES_EGL_image_external_essl3 : require
      precision mediump float;
      uniform samplerExternalOES uTexture;
      uniform int uMonoPhosphor;
      in vec2 vTexCoord;
      out vec4 fragColor;
      void main() {
        vec3 cam = texture(uTexture, vTexCoord).rgb;
        if (uMonoPhosphor == 1) {
          float lum = dot(cam, vec3(0.299, 0.587, 0.114));
          float scan = 0.92 + 0.08 * sin(gl_FragCoord.y * 1.6);
          vec3 phos = vec3(lum * 0.16, lum * 0.95, lum * 0.42) * scan;
          fragColor = vec4(phos, 1.0);
        } else {
          fragColor = vec4(cam * 0.90, 1.0);
        }
      }
    """.trimIndent()

    private val CV_CORNER_VERT_SHADER = """
      #version 300 es
      uniform mat4 uVP;
      uniform float uPointSize;
      in vec4 aFeature;
      out float vConf;
      void main() {
        gl_Position = uVP * vec4(aFeature.xyz, 1.0);
        gl_PointSize = uPointSize;
        vConf = aFeature.w;
      }
    """.trimIndent()

    private val CV_CORNER_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      in float vConf;
      out vec4 fragColor;
      void main() {
        vec2 d = abs(gl_PointCoord - vec2(0.5));
        bool onOuterEdge = (d.x > 0.36 && d.x < 0.48) || (d.y > 0.36 && d.y < 0.48);
        bool inCornerQuadrant = (d.x > 0.18 && d.y > 0.18) && (d.x < 0.48 && d.y < 0.48);
        bool centerDot = (d.x < 0.08 && d.y < 0.08);
        if (!(onOuterEdge && inCornerQuadrant) && !centerDot) {
          discard;
        }
        vec3 hiCol = vec3(0.22, 1.0, 0.35);
        vec3 loCol = vec3(0.16, 0.85, 1.0);
        vec3 col = mix(loCol, hiCol, smoothstep(0.35, 0.75, vConf));
        fragColor = vec4(col, 0.95);
      }
    """.trimIndent()

    private val SOLID_MESH_VERT_SHADER = """
      #version 300 es
      uniform mat4 uVP;
      uniform float uAlpha;
      in vec3 aPosition;
      in vec3 aNormal;
      in vec3 aColor;
      out vec4 vColor;
      void main() {
        gl_Position = uVP * vec4(aPosition, 1.0);
        // Two-sided Lambertian + hemisphere lighting so rooms read cleanly from both inside & outside!
        vec3 lightDir1 = normalize(vec3(0.35, 0.85, 0.40));
        vec3 lightDir2 = normalize(vec3(-0.55, 0.45, -0.70));
        vec3 n = normalize(aNormal);
        float diff1 = abs(dot(n, lightDir1));
        float diff2 = abs(dot(n, lightDir2)) * 0.35;
        float shade = clamp(0.34 + 0.56 * diff1 + diff2, 0.28, 1.12);
        vColor = vec4(clamp(aColor * shade, 0.0, 1.0), uAlpha);
      }
    """.trimIndent()

    private val SOLID_MESH_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      in vec4 vColor;
      out vec4 fragColor;
      void main() {
        fragColor = vColor;
      }
    """.trimIndent()

    private val STRUCT_VERT_SHADER = """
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
        gl_PointSize = clamp(uPointScale / dist, 2.0, 12.0);
        vColor = vec4(aColor, uAlpha);
      }
    """.trimIndent()

    private val STRUCT_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      in vec4 vColor;
      out vec4 fragColor;
      void main() {
        vec2 c = gl_PointCoord - vec2(0.5);
        if (dot(c, c) > 0.25) discard;
        fragColor = vColor;
      }
    """.trimIndent()

    private val SENSOR_VERT_SHADER = """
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
        gl_PointSize = clamp(uPointScale / dist, 6.0, 118.0);
        vColor = aColor;
      }
    """.trimIndent()

    private val SENSOR_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      in vec4 vColor;
      out vec4 fragColor;
      void main() {
        vec2 uv = (gl_PointCoord - vec2(0.5)) * 2.0;
        float r2 = dot(uv, uv);
        if (r2 > 1.0) discard;
        float gaussian = exp(-2.4 * r2);
        float coreBoost = smoothstep(0.35, 0.0, r2) * 0.22;
        vec3 col = clamp(vColor.rgb + vec3(coreBoost), 0.0, 1.0);
        fragColor = vec4(col, vColor.a * gaussian);
      }
    """.trimIndent()

    private val LINE_VERT_SHADER = """
      #version 300 es
      uniform mat4 uVP;
      in vec3 aPosition;
      in vec3 aColor;
      out vec3 vColor;
      void main() {
        gl_Position = uVP * vec4(aPosition, 1.0);
        vColor = aColor;
      }
    """.trimIndent()

    private val LINE_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      in vec3 vColor;
      out vec4 fragColor;
      void main() {
        fragColor = vec4(vColor, 0.92);
      }
    """.trimIndent()
  }

  @Volatile var session: Session? = null
  @Volatile var displayRotation: Int = 0
  @Volatile var useDepthApi: Boolean = false

  @Volatile var viewMode: ViewMode = ViewMode.SPLIT_DUAL
  @Volatile var cvStyle: CvVisualStyle = CvVisualStyle.COLOR_HUD
  @Volatile var surfaceMode: SurfaceRenderMode = SurfaceRenderMode.SOLID_MESH
  @Volatile var sensorFieldMode: SensorFieldMode = SensorFieldMode.IMPUTED_HEATMAP
  @Volatile var activeLayer: SensorLayer = SensorLayer.WIFI
  @Volatile var selectedWifiBssid: String? = null
  @Volatile var isRecording: Boolean = true
  @Volatile var isViewingSavedScan: Boolean = false
  @Volatile var showStructure: Boolean = true
  @Volatile var showSensors: Boolean = true
  @Volatile var sliceEnabled: Boolean = false
  @Volatile var sliceCeilingMeters: Float = 3.0f

  private var surfaceWidth = 1
  private var surfaceHeight = 1
  private var lastArGeomWidth = -1
  private var lastArGeomHeight = -1
  private var lastArRotation = -1

  private var cameraTextureId = -1
  private val depthExtractor = DepthPointExtractor()

  private val quadCoords: FloatBuffer = allocateDirectFloatBuffer(8).apply {
    put(floatArrayOf(-1f, -1f, 1f, -1f, -1f, 1f, 1f, 1f))
    flip()
  }
  private val quadTexCoords: FloatBuffer = allocateDirectFloatBuffer(8)
  private var texCoordsInitialized = false

  // Live CV corners & motion trails
  private val cvFeatureBuffer: FloatBuffer = allocateDirectFloatBuffer(MAX_CV_FEATURES * 4)
  private val cvTrailLineBuffer: FloatBuffer = allocateDirectFloatBuffer(MAX_CV_FEATURES * 2 * 6)
  private val prevFeaturePositions = HashMap<Int, FloatArray>(512)
  private var currentCvFeatureCount = 0
  private var currentCvTrailVertices = 0

  // Point-cloud structure buffer (for DOTS mode & sparse CV overlay)
  private val structurePointBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_STRUCTURE_SLOTS * SpatialWorldStore.STRUCT_POINT_FLOATS
  )
  private var cachedStructurePointCount = 0

  // Double-buffered Solid Surface Mesh + Imputed Volumetric Heatmap (built off-GL-thread!)
  private val bufferSwapLock = Any()
  private val meshBuilderExecutor = Executors.newSingleThreadExecutor()
  private val builderBusy = AtomicBoolean(false)
  private var lastAsyncBuildMs = 0L

  private var frontMeshBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_MESH_VERTICES * SpatialWorldStore.MESH_FLOATS_PER_VERTEX
  )
  private var backMeshBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_MESH_VERTICES * SpatialWorldStore.MESH_FLOATS_PER_VERTEX
  )
  @Volatile private var frontMeshVertexCount = 0

  private var frontSensorBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_IMPUTED_POINTS * SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX
  )
  private var backSensorBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_IMPUTED_POINTS * SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX
  )
  private var frontEmfVectorBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_SENSOR_VOXELS * 12
  )
  private var backEmfVectorBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_SENSOR_VOXELS * 12
  )
  @Volatile private var frontSensorPointCount = 0
  @Volatile private var frontEmfVectorVerts = 0

  private var builtLayer: SensorLayer? = null
  private var builtFieldMode: SensorFieldMode? = null
  private var builtBssid: String? = null
  private var builtSliceEnabled = false
  private var builtSliceY = 3.0f

  private val trajectoryBuffer: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_TRAJECTORY_POINTS * 3
  )
  private lateinit var gridBuffer: FloatBuffer
  private var gridVertexCount = 0
  private val deviceGizmoBuffer: FloatBuffer = allocateDirectFloatBuffer(64 * 6)

  // Shader programs
  private var bgProgram = 0
  private var cvCornerProgram = 0
  private var solidMeshProgram = 0
  private var structPointProgram = 0
  private var sensorSphereProgram = 0
  private var lineProgram = 0

  // Matrices & vectors
  private val arViewMatrix = FloatArray(16)
  private val arProjMatrix = FloatArray(16)
  private val arVpMatrix = FloatArray(16)

  private val mapViewMatrix = FloatArray(16)
  private val mapProjMatrix = FloatArray(16)
  private val mapVpMatrix = FloatArray(16)

  private val sensorVecLocal = FloatArray(3)
  private val sensorVecWorld = FloatArray(3)
  private val forwardLocal = floatArrayOf(0f, 0f, -1f)
  private val forwardWorld = FloatArray(3)

  private var frameCounter = 0
  private var prevFrameTimeMs = SystemClock.elapsedRealtime()
  private var fpsFrames = 0
  private var fpsWindowStartMs = SystemClock.elapsedRealtime()
  private var measuredFps = 60
  private var loggedRenderErrorCount = 0

  fun notifyViewportChanged(rotation: Int, width: Int, height: Int) {
    displayRotation = rotation
    if (width > 0 && height > 0) {
      surfaceWidth = width
      surfaceHeight = height
    }
  }

  fun forceImmediateRebuild() {
    builtLayer = null
  }

  override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
    try {
      GLES30.glClearColor(0.025f, 0.035f, 0.06f, 1.0f)

      val textures = IntArray(1)
      GLES30.glGenTextures(1, textures, 0)
      cameraTextureId = textures[0]
      GLES30.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTextureId)
      GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES30.GL_TEXTURE_WRAP_S, GLES30.GL_CLAMP_TO_EDGE)
      GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES30.GL_TEXTURE_WRAP_T, GLES30.GL_CLAMP_TO_EDGE)
      GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES30.GL_TEXTURE_MIN_FILTER, GLES30.GL_LINEAR)
      GLES30.glTexParameteri(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, GLES30.GL_TEXTURE_MAG_FILTER, GLES30.GL_LINEAR)

      bgProgram = compileProgram("bgProgram", BG_VERT_SHADER, BG_FRAG_SHADER)
      cvCornerProgram = compileProgram("cvCornerProgram", CV_CORNER_VERT_SHADER, CV_CORNER_FRAG_SHADER)
      solidMeshProgram = compileProgram("solidMeshProgram", SOLID_MESH_VERT_SHADER, SOLID_MESH_FRAG_SHADER)
      structPointProgram = compileProgram("structPointProgram", STRUCT_VERT_SHADER, STRUCT_FRAG_SHADER)
      sensorSphereProgram = compileProgram("sensorSphereProgram", SENSOR_VERT_SHADER, SENSOR_FRAG_SHADER)
      lineProgram = compileProgram("lineProgram", LINE_VERT_SHADER, LINE_FRAG_SHADER)

      buildReferenceGrid()
      val rendererName = GLES30.glGetString(GLES30.GL_RENDERER) ?: "Unknown GPU"
      TricorderDiagnostics.info("GLInit", "OpenGL ES 3.0 v0.3 ready on $rendererName")
    } catch (t: Throwable) {
      TricorderDiagnostics.error("GLInit", "onSurfaceCreated failed", t)
    }
  }

  override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
    surfaceWidth = width.coerceAtLeast(1)
    surfaceHeight = height.coerceAtLeast(1)
    lastArGeomWidth = -1
    lastArGeomHeight = -1
    GLES30.glViewport(0, 0, surfaceWidth, surfaceHeight)
  }

  override fun onDrawFrame(gl: GL10?) {
    try {
      renderFrameInternal()
    } catch (t: Throwable) {
      if (loggedRenderErrorCount < 10) {
        loggedRenderErrorCount++
        TricorderDiagnostics.error("GLRender", "Caught exception in onDrawFrame", t)
      }
    }
  }

  private fun renderFrameInternal() {
    val nowMs = SystemClock.elapsedRealtime()
    val dtSec = ((nowMs - prevFrameTimeMs) * 0.001f).coerceIn(0.002f, 0.1f)
    prevFrameTimeMs = nowMs

    fpsFrames++
    if (nowMs - fpsWindowStartMs >= 1000L) {
      measuredFps = ((fpsFrames * 1000L) / (nowMs - fpsWindowStartMs).coerceAtLeast(1L)).toInt()
      fpsFrames = 0
      fpsWindowStartMs = nowMs
    }

    val mode = viewMode
    val insetPx = if (mode == ViewMode.SPLIT_DUAL) (surfaceWidth * 0.025f).toInt() else 0
    val paneW = (surfaceWidth - insetPx * 2).coerceAtLeast(1)

    val cvBottomY = if (mode == ViewMode.SPLIT_DUAL) (surfaceHeight * SPLIT_CV_BOTTOM_FRAC).toInt() else 0
    val cvTopY = if (mode == ViewMode.SPLIT_DUAL) (surfaceHeight * SPLIT_CV_TOP_FRAC).toInt() else surfaceHeight
    val cvHeight = (cvTopY - cvBottomY).coerceAtLeast(1)

    val mapBottomY = if (mode == ViewMode.SPLIT_DUAL) (surfaceHeight * SPLIT_MAP_BOTTOM_FRAC).toInt() else 0
    val mapTopY = if (mode == ViewMode.SPLIT_DUAL) (surfaceHeight * SPLIT_MAP_TOP_FRAC).toInt() else surfaceHeight
    val mapHeight = (mapTopY - mapBottomY).coerceAtLeast(1)

    GLES30.glDisable(GLES30.GL_SCISSOR_TEST)
    GLES30.glViewport(0, 0, surfaceWidth, surfaceHeight)
    GLES30.glClearColor(0.025f, 0.035f, 0.06f, 1.0f)
    GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

    // 1. Update ARCore session & dense 15 Hz fusion + dynamic obstacle ray carving
    val activeSession = session
    var currentPose: Pose? = null
    var displayPose: Pose? = null
    var isTracking = false
    var statusText = if (isViewingSavedScan) "VIEWING SAVED SCAN" else "AR Session Initializing..."
    var arFrame: Frame? = null

    if (activeSession != null && !isViewingSavedScan) {
      try {
        activeSession.setCameraTextureName(cameraTextureId)
        if (cvHeight != lastArGeomHeight || paneW != lastArGeomWidth || displayRotation != lastArRotation) {
          activeSession.setDisplayGeometry(displayRotation, paneW, cvHeight)
          lastArGeomWidth = paneW
          lastArGeomHeight = cvHeight
          lastArRotation = displayRotation
          texCoordsInitialized = false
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
        updateLiveCvFeatures(frame)

        if (isTracking) {
          currentPose = camera.pose
          displayPose = camera.displayOrientedPose

          displayPose.rotateVector(forwardLocal, 0, forwardWorld, 0)
          orbitCamera.stepFrame(
            dtSec = dtSec,
            hasLivePose = true,
            phoneX = displayPose.tx(),
            phoneY = displayPose.ty(),
            phoneZ = displayPose.tz(),
            lookWorldX = forwardWorld[0],
            lookWorldZ = forwardWorld[2]
          )

          camera.getViewMatrix(arViewMatrix, 0)
          camera.getProjectionMatrix(arProjMatrix, 0, 0.05f, 60.0f)
          Matrix.multiplyMM(arVpMatrix, 0, arProjMatrix, 0, arViewMatrix, 0)

          frameCounter++
          if (isRecording) {
            // Dense 15 Hz depth extraction + dynamic moving-obstacle ray carving!
            if (frameCounter % 2 == 0) {
              val extracted = depthExtractor.extractWorldPoints(frame, camera, useDepthApi)
              if (extracted > 0) {
                worldStore.addStructurePoints(depthExtractor.batchPoints, extracted)
              }
              if (depthExtractor.hasValidCarveGrid) {
                worldStore.carveDynamicObstacles(
                  depthGrid = depthExtractor.carveDepthGrid,
                  gridW = DepthPointExtractor.CARVE_GRID_W,
                  gridH = DepthPointExtractor.CARVE_GRID_H,
                  worldToCam = depthExtractor.worldToCameraMatrix,
                  fxNorm = depthExtractor.fxNorm,
                  fyNorm = depthExtractor.fyNorm,
                  cxNorm = depthExtractor.cxNorm,
                  cyNorm = depthExtractor.cyNorm
                )
              }
            }
            if (frameCounter % 3 == 0) {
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

          statusText = if (depthExtractor.isFastSweep) {
            "FAST SWEEP — STABILIZING"
          } else {
            "6-DoF SLAM LOCKED"
          }
        } else {
          orbitCamera.stepFrame(dtSec, false, 0f, 0f, 0f, 0f, -1f)
          statusText = "Move phone gently (${camera.trackingFailureReason})"
        }
      } catch (t: Throwable) {
        orbitCamera.stepFrame(dtSec, false, 0f, 0f, 0f, 0f, -1f)
        if (loggedRenderErrorCount < 5) {
          loggedRenderErrorCount++
          TricorderDiagnostics.warn("ARUpdate", "ARCore update warning: ${t.javaClass.simpleName}")
        }
      }
    } else {
      orbitCamera.stepFrame(dtSec, false, 0f, 0f, 0f, 0f, -1f)
    }

    // Sync fast point cloud buffer if needed & trigger async Solid Mesh / Imputed Heatmap worker!
    val sliceActive = sliceEnabled
    val sliceY = sliceCeilingMeters
    if (worldStore.structureDirty || sliceActive != builtSliceEnabled || sliceY != builtSliceY) {
      cachedStructurePointCount = worldStore.syncStructurePointBuffer(structurePointBuffer, sliceActive, sliceY)
    }

    scheduleAsyncGeometryAndFieldRebuild(nowMs)

    // 2. Render CV Camera Viewport (in SPLIT_DUAL or AR_XRAY)
    if (mode == ViewMode.SPLIT_DUAL || mode == ViewMode.AR_XRAY) {
      GLES30.glEnable(GLES30.GL_SCISSOR_TEST)
      GLES30.glViewport(insetPx, cvBottomY, paneW, cvHeight)
      GLES30.glScissor(insetPx, cvBottomY, paneW, cvHeight)
      GLES30.glClearColor(0.02f, 0.04f, 0.05f, 1.0f)
      GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

      if (arFrame != null && texCoordsInitialized && bgProgram != 0 && !isViewingSavedScan) {
        drawCameraBackground(monoPhosphor = (cvStyle == CvVisualStyle.PHOSPHOR_GREEN))
      }

      if (isTracking && !isViewingSavedScan) {
        GLES30.glEnable(GLES30.GL_DEPTH_TEST)
        GLES30.glDepthMask(true)

        if (mode == ViewMode.AR_XRAY) {
          if (showStructure) {
            if (surfaceMode == SurfaceRenderMode.SOLID_MESH) {
              drawSolidSurfaceMesh(arVpMatrix, alpha = 0.48f)
            } else if (cachedStructurePointCount > 0) {
              drawStructurePoints(arVpMatrix, cachedStructurePointCount, pointScale = 8.0f, alpha = 0.60f)
            }
          }
          if (showSensors) {
            drawSensorOverlays(
              vp = arVpMatrix,
              sphereScale = if (sensorFieldMode == SensorFieldMode.IMPUTED_HEATMAP) 96.0f else 62.0f
            )
          }
        } else if (showStructure && cachedStructurePointCount > 0) {
          drawStructurePoints(arVpMatrix, cachedStructurePointCount, pointScale = 4.5f, alpha = 0.40f)
        }

        GLES30.glDisable(GLES30.GL_DEPTH_TEST)
        if (currentCvTrailVertices > 0) {
          drawColoredLines(arVpMatrix, cvTrailLineBuffer, currentCvTrailVertices, lineWidth = 2.2f)
        }
        if (currentCvFeatureCount > 0) {
          drawCvFeatureReticles(arVpMatrix, currentCvFeatureCount)
        }
      }
      GLES30.glDisable(GLES30.GL_SCISSOR_TEST)
    }

    // 3. Render Live 3D Reconstruction Viewport (in SPLIT_DUAL or DOLLHOUSE_3D)
    if (mode == ViewMode.SPLIT_DUAL || mode == ViewMode.DOLLHOUSE_3D) {
      GLES30.glEnable(GLES30.GL_SCISSOR_TEST)
      GLES30.glViewport(insetPx, mapBottomY, paneW, mapHeight)
      GLES30.glScissor(insetPx, mapBottomY, paneW, mapHeight)
      GLES30.glClearColor(0.035f, 0.055f, 0.09f, 1.0f)
      GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

      val mapAspect = paneW.toFloat() / mapHeight.toFloat()
      orbitCamera.computeViewProjection(mapAspect, mapViewMatrix, mapProjMatrix, mapVpMatrix)

      GLES30.glEnable(GLES30.GL_DEPTH_TEST)
      GLES30.glDepthMask(true)

      drawReferenceGrid(mapVpMatrix)
      drawTrajectoryAndPhoneGizmo(mapVpMatrix, if (isViewingSavedScan) null else (displayPose ?: currentPose))

      if (showStructure) {
        if (surfaceMode == SurfaceRenderMode.SOLID_MESH) {
          drawSolidSurfaceMesh(mapVpMatrix, alpha = 0.96f)
        } else if (cachedStructurePointCount > 0) {
          drawStructurePoints(
            vp = mapVpMatrix,
            count = cachedStructurePointCount,
            pointScale = if (mode == ViewMode.SPLIT_DUAL) 9.5f else 13.5f,
            alpha = 0.94f
          )
        }
      }

      if (showSensors) {
        val splatScale = when {
          sensorFieldMode == SensorFieldMode.IMPUTED_HEATMAP && mode == ViewMode.SPLIT_DUAL -> 78.0f
          sensorFieldMode == SensorFieldMode.IMPUTED_HEATMAP -> 108.0f
          mode == ViewMode.SPLIT_DUAL -> 42.0f
          else -> 58.0f
        }
        drawSensorOverlays(mapVpMatrix, splatScale)
      }

      GLES30.glDisable(GLES30.GL_SCISSOR_TEST)
    }

    val p = displayPose ?: currentPose
    if (frameCounter % 4 == 0 || isViewingSavedScan) {
      onFrameTelemetry(
        isTracking,
        depthExtractor.isFastSweep,
        statusText,
        p?.tx() ?: 0f,
        p?.ty() ?: 0f,
        p?.tz() ?: 0f,
        currentCvFeatureCount,
        measuredFps
      )
    }
  }

  private fun scheduleAsyncGeometryAndFieldRebuild(nowMs: Long) {
    val reqLayer = activeLayer
    val reqFieldMode = sensorFieldMode
    val reqBssid = selectedWifiBssid
    val reqSlice = sliceEnabled
    val reqSliceY = sliceCeilingMeters

    val settingsChanged = reqLayer != builtLayer ||
      reqFieldMode != builtFieldMode ||
      reqBssid != builtBssid ||
      reqSlice != builtSliceEnabled ||
      reqSliceY != builtSliceY

    val needsWork = settingsChanged ||
      (nowMs - lastAsyncBuildMs >= 260L && (worldStore.meshNeedsRebuild || worldStore.sensorDirty))

    if (!needsWork || !builderBusy.compareAndSet(false, true)) return
    lastAsyncBuildMs = nowMs

    meshBuilderExecutor.execute {
      try {
        val meshVerts = worldStore.buildSolidSurfaceMesh(backMeshBuffer, reqSlice, reqSliceY)
        val (sensorPts, emfVerts) = worldStore.buildSensorBuffers(
          layer = reqLayer,
          fieldMode = reqFieldMode,
          selectedWifiBssid = reqBssid,
          sliceEnabled = reqSlice,
          sliceCeilingY = reqSliceY,
          pointBuffer = backSensorBuffer,
          vectorLineBuffer = backEmfVectorBuffer
        )

        synchronized(bufferSwapLock) {
          val tmpMesh = frontMeshBuffer
          frontMeshBuffer = backMeshBuffer
          backMeshBuffer = tmpMesh
          frontMeshVertexCount = meshVerts

          val tmpSens = frontSensorBuffer
          frontSensorBuffer = backSensorBuffer
          backSensorBuffer = tmpSens
          frontSensorPointCount = sensorPts

          val tmpVec = frontEmfVectorBuffer
          frontEmfVectorBuffer = backEmfVectorBuffer
          backEmfVectorBuffer = tmpVec
          frontEmfVectorVerts = emfVerts

          builtLayer = reqLayer
          builtFieldMode = reqFieldMode
          builtBssid = reqBssid
          builtSliceEnabled = reqSlice
          builtSliceY = reqSliceY
        }
      } catch (t: Throwable) {
        TricorderDiagnostics.error("AsyncBuilder", "Mesh/heatmap build error", t)
      } finally {
        builderBusy.set(false)
      }
    }
  }

  private fun drawSolidSurfaceMesh(vp: FloatArray, alpha: Float) {
    if (solidMeshProgram == 0) return
    synchronized(bufferSwapLock) {
      val vertCount = frontMeshVertexCount
      if (vertCount < 3) return

      GLES30.glUseProgram(solidMeshProgram)
      GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(solidMeshProgram, "uVP"), 1, false, vp, 0)
      GLES30.glUniform1f(GLES30.glGetUniformLocation(solidMeshProgram, "uAlpha"), alpha)

      if (alpha < 0.99f) {
        GLES30.glEnable(GLES30.GL_BLEND)
        GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
      }

      val stride = SpatialWorldStore.MESH_FLOATS_PER_VERTEX * 4
      val posLoc = GLES30.glGetAttribLocation(solidMeshProgram, "aPosition")
      val normLoc = GLES30.glGetAttribLocation(solidMeshProgram, "aNormal")
      val colLoc = GLES30.glGetAttribLocation(solidMeshProgram, "aColor")

      frontMeshBuffer.position(0)
      GLES30.glEnableVertexAttribArray(posLoc)
      GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, frontMeshBuffer)

      frontMeshBuffer.position(3)
      GLES30.glEnableVertexAttribArray(normLoc)
      GLES30.glVertexAttribPointer(normLoc, 3, GLES30.GL_FLOAT, false, stride, frontMeshBuffer)

      frontMeshBuffer.position(6)
      GLES30.glEnableVertexAttribArray(colLoc)
      GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, stride, frontMeshBuffer)

      GLES30.glDrawArrays(GLES30.GL_TRIANGLES, 0, vertCount)

      GLES30.glDisableVertexAttribArray(posLoc)
      GLES30.glDisableVertexAttribArray(normLoc)
      GLES30.glDisableVertexAttribArray(colLoc)
      GLES30.glDisable(GLES30.GL_BLEND)
    }
  }

  private fun drawSensorOverlays(vp: FloatArray, sphereScale: Float) {
    synchronized(bufferSwapLock) {
      if (frontEmfVectorVerts > 0 && activeLayer == SensorLayer.EMF) {
        drawColoredLines(vp, frontEmfVectorBuffer, frontEmfVectorVerts, lineWidth = 3.5f)
      }
      val count = frontSensorPointCount
      if (count <= 0 || sensorSphereProgram == 0) return

      GLES30.glEnable(GLES30.GL_BLEND)
      GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
      GLES30.glDepthMask(false)

      GLES30.glUseProgram(sensorSphereProgram)
      GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(sensorSphereProgram, "uVP"), 1, false, vp, 0)
      GLES30.glUniform1f(GLES30.glGetUniformLocation(sensorSphereProgram, "uPointScale"), sphereScale)

      val stride = SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX * 4
      val posLoc = GLES30.glGetAttribLocation(sensorSphereProgram, "aPosition")
      val colLoc = GLES30.glGetAttribLocation(sensorSphereProgram, "aColor")

      frontSensorBuffer.position(0)
      GLES30.glEnableVertexAttribArray(posLoc)
      GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, frontSensorBuffer)

      frontSensorBuffer.position(3)
      GLES30.glEnableVertexAttribArray(colLoc)
      GLES30.glVertexAttribPointer(colLoc, 4, GLES30.GL_FLOAT, false, stride, frontSensorBuffer)

      GLES30.glDrawArrays(GLES30.GL_POINTS, 0, count)

      GLES30.glDisableVertexAttribArray(posLoc)
      GLES30.glDisableVertexAttribArray(colLoc)
      GLES30.glDepthMask(true)
      GLES30.glDisable(GLES30.GL_BLEND)
    }
  }

  private fun updateLiveCvFeatures(frame: Frame) {
    currentCvFeatureCount = 0
    currentCvTrailVertices = 0
    try {
      frame.acquirePointCloud().use { cloud ->
        val pts = cloud.points
        val ids = cloud.ids
        val numPoints = (pts.remaining() / 4).coerceAtMost(MAX_CV_FEATURES)
        val hasIds = ids.remaining() >= numPoints

        cvFeatureBuffer.clear()
        cvTrailLineBuffer.clear()

        val currentSeenIds = HashSet<Int>(numPoints)
        var featWritten = 0
        var trailVerts = 0

        for (i in 0 until numPoints) {
          val base = i * 4
          val x = pts.get(base)
          val y = pts.get(base + 1)
          val z = pts.get(base + 2)
          val conf = pts.get(base + 3)

          if (!x.isFinite() || !y.isFinite() || !z.isFinite()) continue
          if (cvFeatureBuffer.remaining() >= 4) {
            cvFeatureBuffer.put(x).put(y).put(z).put(conf)
            featWritten++
          }

          if (hasIds) {
            val id = ids.get(i)
            currentSeenIds.add(id)
            val prev = prevFeaturePositions[id]
            if (prev != null) {
              val dx = x - prev[0]
              val dy = y - prev[1]
              val dz = z - prev[2]
              val distSq = dx * dx + dy * dy + dz * dz
              if (distSq in 0.0001f..0.25f && cvTrailLineBuffer.remaining() >= 12) {
                putColoredVertexSafe(cvTrailLineBuffer, prev[0], prev[1], prev[2], 0.0f, 0.7f, 0.9f)
                putColoredVertexSafe(cvTrailLineBuffer, x, y, z, 0.25f, 1.0f, 0.45f)
                trailVerts += 2
              }
              prev[0] = x
              prev[1] = y
              prev[2] = z
            } else if (prevFeaturePositions.size < 1024) {
              prevFeaturePositions[id] = floatArrayOf(x, y, z)
            }
          }
        }

        if (prevFeaturePositions.size > 600) {
          val iter = prevFeaturePositions.keys.iterator()
          while (iter.hasNext()) {
            if (!currentSeenIds.contains(iter.next())) {
              iter.remove()
            }
          }
        }

        cvFeatureBuffer.flip()
        cvTrailLineBuffer.flip()
        currentCvFeatureCount = featWritten
        currentCvTrailVertices = trailVerts
      }
    } catch (_: Throwable) {
    }
  }

  private fun drawCameraBackground(monoPhosphor: Boolean) {
    GLES30.glDisable(GLES30.GL_DEPTH_TEST)
    GLES30.glDepthMask(false)
    GLES30.glUseProgram(bgProgram)

    GLES30.glActiveTexture(GLES30.GL_TEXTURE0)
    GLES30.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTextureId)
    GLES30.glUniform1i(GLES30.glGetUniformLocation(bgProgram, "uTexture"), 0)
    GLES30.glUniform1i(GLES30.glGetUniformLocation(bgProgram, "uMonoPhosphor"), if (monoPhosphor) 1 else 0)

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

  private fun drawCvFeatureReticles(vp: FloatArray, count: Int) {
    if (cvCornerProgram == 0 || count <= 0) return
    GLES30.glEnable(GLES30.GL_BLEND)
    GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
    GLES30.glUseProgram(cvCornerProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(cvCornerProgram, "uVP"), 1, false, vp, 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(cvCornerProgram, "uPointSize"), 24.0f)

    val featLoc = GLES30.glGetAttribLocation(cvCornerProgram, "aFeature")
    cvFeatureBuffer.position(0)
    GLES30.glEnableVertexAttribArray(featLoc)
    GLES30.glVertexAttribPointer(featLoc, 4, GLES30.GL_FLOAT, false, 16, cvFeatureBuffer)

    GLES30.glDrawArrays(GLES30.GL_POINTS, 0, count)

    GLES30.glDisableVertexAttribArray(featLoc)
    GLES30.glDisable(GLES30.GL_BLEND)
  }

  private fun drawStructurePoints(vp: FloatArray, count: Int, pointScale: Float, alpha: Float) {
    if (structPointProgram == 0 || count <= 0) return
    GLES30.glUseProgram(structPointProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(structPointProgram, "uVP"), 1, false, vp, 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uPointScale"), pointScale)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uAlpha"), alpha)

    if (alpha < 0.99f) {
      GLES30.glEnable(GLES30.GL_BLEND)
      GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
    }

    val stride = SpatialWorldStore.STRUCT_POINT_FLOATS * 4
    val posLoc = GLES30.glGetAttribLocation(structPointProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(structPointProgram, "aColor")

    structurePointBuffer.position(0)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, structurePointBuffer)

    structurePointBuffer.position(3)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, stride, structurePointBuffer)

    GLES30.glDrawArrays(GLES30.GL_POINTS, 0, count)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
    GLES30.glDisable(GLES30.GL_BLEND)
  }

  private fun buildReferenceGrid() {
    val halfExtent = 10
    val lineCount = (halfExtent * 2 + 1) * 2 + 3
    val maxVerts = lineCount * 2 + 8
    gridBuffer = allocateDirectFloatBuffer(maxVerts * 6)
    val floorY = -1.2f
    var written = 0

    for (i in -halfExtent..halfExtent) {
      val f = i.toFloat()
      val bright = if (i == 0) 0.30f else 0.14f
      if (putColoredVertexSafe(gridBuffer, f, floorY, -halfExtent.toFloat(), bright * 0.7f, bright * 0.9f, bright * 1.2f)) written++
      if (putColoredVertexSafe(gridBuffer, f, floorY, halfExtent.toFloat(), bright * 0.7f, bright * 0.9f, bright * 1.2f)) written++
      if (putColoredVertexSafe(gridBuffer, -halfExtent.toFloat(), floorY, f, bright * 0.7f, bright * 0.9f, bright * 1.2f)) written++
      if (putColoredVertexSafe(gridBuffer, halfExtent.toFloat(), floorY, f, bright * 0.7f, bright * 0.9f, bright * 1.2f)) written++
    }
    if (putColoredVertexSafe(gridBuffer, 0f, 0f, 0f, 1f, 0.25f, 0.25f)) written++
    if (putColoredVertexSafe(gridBuffer, 0.5f, 0f, 0f, 1f, 0.25f, 0.25f)) written++
    if (putColoredVertexSafe(gridBuffer, 0f, 0f, 0f, 0.25f, 1f, 0.4f)) written++
    if (putColoredVertexSafe(gridBuffer, 0f, 0.5f, 0f, 0.25f, 1f, 0.4f)) written++
    if (putColoredVertexSafe(gridBuffer, 0f, 0f, 0f, 0.3f, 0.6f, 1f)) written++
    if (putColoredVertexSafe(gridBuffer, 0f, 0f, 0.5f, 0.3f, 0.6f, 1f)) written++
    gridBuffer.flip()
    gridVertexCount = written
  }

  private fun drawReferenceGrid(vp: FloatArray) {
    drawColoredLines(vp, gridBuffer, gridVertexCount, lineWidth = 1.5f)
  }

  private fun drawTrajectoryAndPhoneGizmo(vp: FloatArray, pose: Pose?) {
    val trajCount = worldStore.copyTrajectoryBuffer(trajectoryBuffer)
    if (trajCount >= 2 && structPointProgram != 0) {
      GLES30.glUseProgram(structPointProgram)
      GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(structPointProgram, "uVP"), 1, false, vp, 0)
      GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uPointScale"), 6.0f)
      GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uAlpha"), 0.90f)

      val posLoc = GLES30.glGetAttribLocation(structPointProgram, "aPosition")
      val colLoc = GLES30.glGetAttribLocation(structPointProgram, "aColor")
      trajectoryBuffer.position(0)
      GLES30.glEnableVertexAttribArray(posLoc)
      GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, 12, trajectoryBuffer)
      GLES30.glDisableVertexAttribArray(colLoc)
      GLES30.glVertexAttrib3f(colLoc, 0.1f, 0.95f, 1.0f)
      GLES30.glLineWidth(2.8f)
      GLES30.glDrawArrays(GLES30.GL_LINE_STRIP, 0, trajCount)
      GLES30.glDisableVertexAttribArray(posLoc)
    }

    if (pose != null) {
      deviceGizmoBuffer.clear()
      var gizmoVerts = 0
      val ox = pose.tx()
      val oy = pose.ty()
      val oz = pose.tz()

      val corners = arrayOf(
        floatArrayOf(-0.12f, -0.18f, -0.34f),
        floatArrayOf(0.12f, -0.18f, -0.34f),
        floatArrayOf(0.12f, 0.18f, -0.34f),
        floatArrayOf(-0.12f, 0.18f, -0.34f)
      )
      val worldCorners = Array(4) { FloatArray(3) }
      for (i in 0..3) {
        pose.transformPoint(corners[i], 0, worldCorners[i], 0)
        if (putColoredVertexSafe(deviceGizmoBuffer, ox, oy, oz, 0.15f, 1f, 0.9f)) gizmoVerts++
        if (putColoredVertexSafe(deviceGizmoBuffer, worldCorners[i][0], worldCorners[i][1], worldCorners[i][2], 0.15f, 1f, 0.9f)) gizmoVerts++
      }
      for (i in 0..3) {
        val next = (i + 1) % 4
        if (putColoredVertexSafe(deviceGizmoBuffer, worldCorners[i][0], worldCorners[i][1], worldCorners[i][2], 1f, 0.85f, 0.2f)) gizmoVerts++
        if (putColoredVertexSafe(deviceGizmoBuffer, worldCorners[next][0], worldCorners[next][1], worldCorners[next][2], 1f, 0.85f, 0.2f)) gizmoVerts++
      }
      val lookTip = FloatArray(3)
      pose.transformPoint(floatArrayOf(0f, 0f, -1.2f), 0, lookTip, 0)
      if (putColoredVertexSafe(deviceGizmoBuffer, ox, oy, oz, 0.25f, 1f, 0.4f)) gizmoVerts++
      if (putColoredVertexSafe(deviceGizmoBuffer, lookTip[0], lookTip[1], lookTip[2], 0.25f, 1f, 0.4f)) gizmoVerts++

      deviceGizmoBuffer.flip()
      drawColoredLines(vp, deviceGizmoBuffer, gizmoVerts, lineWidth = 3.0f)
    }
  }

  private fun drawColoredLines(vp: FloatArray, buffer: FloatBuffer, vertexCount: Int, lineWidth: Float) {
    if (lineProgram == 0 || vertexCount <= 0) return
    GLES30.glUseProgram(lineProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(lineProgram, "uVP"), 1, false, vp, 0)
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

  private fun putColoredVertexSafe(
    buf: FloatBuffer,
    x: Float,
    y: Float,
    z: Float,
    r: Float,
    g: Float,
    b: Float
  ): Boolean {
    if (buf.remaining() < 6) return false
    buf.put(x).put(y).put(z).put(r).put(g).put(b)
    return true
  }

  private fun compileProgram(name: String, vertSrc: String, fragSrc: String): Int {
    val vs = compileShader("$name:VS", GLES30.GL_VERTEX_SHADER, vertSrc)
    val fs = compileShader("$name:FS", GLES30.GL_FRAGMENT_SHADER, fragSrc)
    if (vs == 0 || fs == 0) return 0

    val prog = GLES30.glCreateProgram()
    GLES30.glAttachShader(prog, vs)
    GLES30.glAttachShader(prog, fs)
    GLES30.glLinkProgram(prog)

    val linkStatus = IntArray(1)
    GLES30.glGetProgramiv(prog, GLES30.GL_LINK_STATUS, linkStatus, 0)
    if (linkStatus[0] == 0) {
      val info = GLES30.glGetProgramInfoLog(prog)
      TricorderDiagnostics.error("GLProgram", "Link failed for $name: $info")
      GLES30.glDeleteProgram(prog)
      return 0
    }
    TricorderDiagnostics.info("GLProgram", "Compiled & linked $name")
    return prog
  }

  private fun compileShader(name: String, type: Int, src: String): Int {
    val shader = GLES30.glCreateShader(type)
    GLES30.glShaderSource(shader, src)
    GLES30.glCompileShader(shader)

    val status = IntArray(1)
    GLES30.glGetShaderiv(shader, GLES30.GL_COMPILE_STATUS, status, 0)
    if (status[0] == 0) {
      val info = GLES30.glGetShaderInfoLog(shader)
      TricorderDiagnostics.error("GLShader", "Compile failed for $name: $info")
      GLES30.glDeleteShader(shader)
      return 0
    }
    return shader
  }
}
