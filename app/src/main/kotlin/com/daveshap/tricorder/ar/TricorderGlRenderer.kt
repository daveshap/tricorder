package com.daveshap.tricorder.ar

import android.opengl.GLES11Ext
import android.opengl.GLES30
import android.opengl.GLSurfaceView
import android.opengl.Matrix
import android.os.SystemClock
import com.daveshap.tricorder.diagnostics.TricorderDiagnostics
import com.daveshap.tricorder.model.CompiledScanReport
import com.daveshap.tricorder.model.CvVisualStyle
import com.daveshap.tricorder.model.LiveSensorSnapshot
import com.daveshap.tricorder.model.ScanSessionMode
import com.daveshap.tricorder.model.SensorFieldMode
import com.daveshap.tricorder.model.SensorLayer
import com.daveshap.tricorder.model.SurfaceRenderMode
import com.daveshap.tricorder.model.ViewMode
import com.daveshap.tricorder.spatial.ScanCompiler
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
import kotlin.math.atan2
import kotlin.math.sqrt

/**
 * Dual-Viewport & Analysis Studio OpenGL ES 3.0 Renderer (v0.5):
 * - Resident GPU VBOs + 30 FPS Auto-LOD Governor
 * - 4x4 Bayer X-Ray Wall Cutaway
 * - True 3D Oriented Anisotropic Gaussian Surface Splats (`compiledSplatProgram` + baked AO)
 * - 2D Orthographic Architectural Blueprint Floorplan Projection (`ViewMode.BLUEPRINT_2D`)
 * - 3D Hotspot Peak/Min Beacons for Analysis Studio
 */
class TricorderGlRenderer(
  private val worldStore: SpatialWorldStore,
  val orbitCamera: OrbitCameraController,
  val relocalizer: ParticleFilterRelocalizer,
  private val latestSensorsProvider: () -> LiveSensorSnapshot,
  private val onRelocalizationConverged: () -> Unit,
  private val onFrameTelemetry: (
    isTracking: Boolean,
    fastSweep: Boolean,
    status: String,
    px: Float,
    py: Float,
    pz: Float,
    cvFeatures: Int,
    fps: Int,
    frameWorkMs: Float,
    lodPct: Int,
    relocPct: Int
  ) -> Unit
) : GLSurfaceView.Renderer {

  companion object {
    const val SPLIT_MAP_BOTTOM_FRAC = 0.175f
    const val SPLIT_MAP_TOP_FRAC = 0.485f
    const val SPLIT_CV_BOTTOM_FRAC = 0.500f
    const val SPLIT_CV_TOP_FRAC = 0.810f
    private const val MAX_CV_FEATURES = 1024
    private const val TARGET_FRAME_MS = 33L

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

    // True 3D Oriented Anisotropic Gaussian Surface Splat Shader (compiled offline!)
    private val COMPILED_SPLAT_VERT_SHADER = """
      #version 300 es
      uniform mat4 uVP;
      in vec3 aPosition;
      in vec2 aUv;
      in vec3 aColor;
      out vec2 vUv;
      out vec3 vColor;
      out float vWorldY;
      void main() {
        gl_Position = uVP * vec4(aPosition, 1.0);
        vUv = aUv;
        vColor = aColor;
        vWorldY = aPosition.y;
      }
    """.trimIndent()

    private val COMPILED_SPLAT_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      uniform int uSliceEnabled;
      uniform float uSliceCeil;
      uniform float uSliceFloor;
      in vec2 vUv;
      in vec3 vColor;
      in float vWorldY;
      out vec4 fragColor;
      void main() {
        if (uSliceEnabled == 1 && (vWorldY > uSliceCeil || vWorldY < uSliceFloor)) {
          discard;
        }
        float r2 = dot(vUv, vUv);
        if (r2 > 1.0) discard;
        // Dense opaque Gaussian core + feathered border so neighboring 3D surface splats meld smoothly!
        float g = exp(-1.95 * r2);
        if (g < 0.22) discard;
        vec3 col = vColor * (0.90 + 0.12 * g);
        fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);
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
      out vec3 vWorldPos;
      void main() {
        gl_Position = uVP * vec4(aPosition, 1.0);
        vWorldPos = aPosition;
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
      uniform int uCutawayEnabled;
      uniform vec3 uCamEye;
      uniform vec3 uFocusPos;
      in vec4 vColor;
      in vec3 vWorldPos;
      out vec4 fragColor;
      void main() {
        if (uCutawayEnabled == 1) {
          vec3 seg = uFocusPos - uCamEye;
          float segLen2 = dot(seg, seg);
          if (segLen2 > 0.04) {
            vec3 toFrag = vWorldPos - uCamEye;
            float t = dot(toFrag, seg) / segLen2;
            if (t > -0.05 && t < 0.88) {
              vec3 closest = uCamEye + seg * clamp(t, 0.0, 1.0);
              float radialDist = length(vWorldPos - closest);
              if (radialDist < 1.35) {
                float radialFade = smoothstep(0.50, 1.35, radialDist);
                float focusFade = smoothstep(0.72, 0.88, t);
                float keepProb = clamp(0.10 + 0.90 * max(radialFade, focusFade), 0.10, 1.0);
                ivec2 p = ivec2(gl_FragCoord.xy) & 3;
                int idx = p.y * 4 + p.x;
                const float bayer[16] = float[16](
                  0.0000, 0.5000, 0.1250, 0.6250,
                  0.7500, 0.2500, 0.8750, 0.3750,
                  0.1875, 0.6875, 0.0625, 0.5625,
                  0.9375, 0.4375, 0.8125, 0.3125
                );
                if (keepProb < bayer[idx]) discard;
              }
            }
          }
        }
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
      out vec3 vWorldPos;
      void main() {
        vec4 clip = uVP * vec4(aPosition, 1.0);
        gl_Position = clip;
        vWorldPos = aPosition;
        float dist = max(clip.w, 0.25);
        gl_PointSize = clamp(uPointScale / dist, 2.0, 11.0);
        vColor = vec4(aColor, uAlpha);
      }
    """.trimIndent()

    private val STRUCT_FRAG_SHADER = """
      #version 300 es
      precision mediump float;
      uniform int uCutawayEnabled;
      uniform vec3 uCamEye;
      uniform vec3 uFocusPos;
      in vec4 vColor;
      in vec3 vWorldPos;
      out vec4 fragColor;
      void main() {
        vec2 c = gl_PointCoord - vec2(0.5);
        if (dot(c, c) > 0.25) discard;
        if (uCutawayEnabled == 1) {
          vec3 seg = uFocusPos - uCamEye;
          float segLen2 = dot(seg, seg);
          if (segLen2 > 0.04) {
            float t = dot(vWorldPos - uCamEye, seg) / segLen2;
            if (t > -0.05 && t < 0.88) {
              vec3 closest = uCamEye + seg * clamp(t, 0.0, 1.0);
              if (length(vWorldPos - closest) < 1.25) {
                ivec2 p = ivec2(gl_FragCoord.xy) & 3;
                if (((p.x + p.y) & 3) != 0) discard;
              }
            }
          }
        }
        fragColor = vColor;
      }
    """.trimIndent()

    private val SENSOR_VERT_SHADER = """
      #version 300 es
      uniform mat4 uVP;
      uniform float uPointScale;
      uniform int uOrthoMode;
      in vec3 aPosition;
      in vec4 aColor;
      out vec4 vColor;
      void main() {
        vec4 clip = uVP * vec4(aPosition, 1.0);
        gl_Position = clip;
        if (uOrthoMode == 1) {
          gl_PointSize = uPointScale * 0.42;
        } else {
          float dist = max(clip.w, 0.35);
          gl_PointSize = clamp(uPointScale / dist, 6.0, 68.0);
        }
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
        fragColor = vec4(vColor.rgb, vColor.a * gaussian);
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

  @Volatile var sessionMode: ScanSessionMode = ScanSessionMode.LIVE_SCANNING
  @Volatile var viewMode: ViewMode = ViewMode.SPLIT_DUAL
  @Volatile var cvStyle: CvVisualStyle = CvVisualStyle.COLOR_HUD
  @Volatile var surfaceMode: SurfaceRenderMode = SurfaceRenderMode.SOLID_MESH
  @Volatile var sensorFieldMode: SensorFieldMode = SensorFieldMode.IMPUTED_HEATMAP
  @Volatile var activeLayer: SensorLayer = SensorLayer.WIFI
  @Volatile var selectedWifiBssid: String? = null
  @Volatile var isRecording: Boolean = true
  @Volatile var showStructure: Boolean = true
  @Volatile var showSensors: Boolean = true
  @Volatile var sliceEnabled: Boolean = false
  @Volatile var sliceCeilingMeters: Float = 3.0f
  @Volatile var sliceFloorMeters: Float = -2.0f

  // Optional 3D Peak / Min Hotspot Beacons set in Analysis Mode!
  @Volatile var hotspotMaxPos: FloatArray? = null
  @Volatile var hotspotMinPos: FloatArray? = null

  @Volatile var latestLiveX: Float = 0f
    private set
  @Volatile var latestLiveY: Float = 0f
    private set
  @Volatile var latestLiveZ: Float = 0f
    private set
  @Volatile var latestLiveYaw: Float = 0f
    private set

  private var surfaceWidth = 1
  private var surfaceHeight = 1
  private var lastArGeomWidth = -1
  private var lastArGeomHeight = -1
  private var lastArRotation = -1

  private var cameraTextureId = -1
  private val depthExtractor = DepthPointExtractor()

  // Resident GPU VBOs
  private var gridVboId = 0
  private var meshVboId = 0
  private var structPointVboId = 0
  private var compiledSplatVboId = 0
  private var sensorVboId = 0
  private var emfVectorVboId = 0
  private var trajectoryVboId = 0

  private var gpuMeshVertexCount = 0
  private var gpuStructPointCount = 0
  private var gpuCompiledSplatVerts = 0
  private var gpuSensorPointCount = 0
  private var gpuEmfVectorVerts = 0
  private var gpuTrajectoryVerts = 0

  private var uploadedStructSeq = -1
  private var uploadedSensorSeq = -1
  private var uploadedSplatSeq = -1
  private var uploadedTrajGen = -1

  private val stagingLock = Any()
  private val builderExecutor = Executors.newSingleThreadExecutor()
  private val builderBusy = AtomicBoolean(false)
  private var lastAsyncBuildMs = 0L

  private val stagingMeshBuf: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_MESH_VERTICES * SpatialWorldStore.MESH_FLOATS_PER_VERTEX
  )
  private val stagingPointBuf: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_STRUCTURE_SLOTS * SpatialWorldStore.STRUCT_POINT_FLOATS
  )
  private val stagingSensorBuf: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_IMPUTED_POINTS * SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX
  )
  private val stagingEmfVecBuf: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_SENSOR_VOXELS * 12
  )
  private val stagingCompiledSplatBuf: FloatBuffer = allocateDirectFloatBuffer(
    ScanCompiler.MAX_SPLAT_VERTICES * ScanCompiler.SPLAT_FLOATS_PER_VERTEX
  )

  private var stagedMeshVerts = 0
  private var stagedPointCount = 0
  private var stagedCompiledSplatVerts = 0
  private var stagedSensorPts = 0
  private var stagedEmfVerts = 0
  private var readyStructSeq = 0
  private var readySensorSeq = 0
  private var readySplatSeq = 0

  private var builtStructGen = -1
  private var builtSensorGen = -1
  private var builtLayer: SensorLayer? = null
  private var builtFieldMode: SensorFieldMode? = null
  private var builtBssid: String? = null
  private var builtSliceEnabled = false
  private var builtSliceY = 3.0f
  private var builtLodStride = 1

  private val quadCoords: FloatBuffer = allocateDirectFloatBuffer(8).apply {
    put(floatArrayOf(-1f, -1f, 1f, -1f, -1f, 1f, 1f, 1f))
    flip()
  }
  private val quadTexCoords: FloatBuffer = allocateDirectFloatBuffer(8)
  private var texCoordsInitialized = false

  private val cvFeatureBuffer: FloatBuffer = allocateDirectFloatBuffer(MAX_CV_FEATURES * 4)
  private val cvTrailLineBuffer: FloatBuffer = allocateDirectFloatBuffer(MAX_CV_FEATURES * 2 * 6)
  private val prevFeaturePositions = HashMap<Int, FloatArray>(512)
  private var currentCvFeatureCount = 0
  private var currentCvTrailVertices = 0

  private val particleCloudBuffer: FloatBuffer = allocateDirectFloatBuffer(
    ParticleFilterRelocalizer.NUM_PARTICLES * 6
  )
  private val trajectoryScratchBuf: FloatBuffer = allocateDirectFloatBuffer(
    SpatialWorldStore.MAX_TRAJECTORY_POINTS * 3
  )
  private val deviceGizmoBuffer: FloatBuffer = allocateDirectFloatBuffer(128 * 6)
  private var gridVertexCount = 0

  // Shader programs
  private var bgProgram = 0
  private var cvCornerProgram = 0
  private var compiledSplatProgram = 0
  private var solidMeshProgram = 0
  private var structPointProgram = 0
  private var sensorSphereProgram = 0
  private var lineProgram = 0

  private val arViewMatrix = FloatArray(16)
  private val arProjMatrix = FloatArray(16)
  private val arVpMatrix = FloatArray(16)

  private val mapViewMatrix = FloatArray(16)
  private val mapProjMatrix = FloatArray(16)
  private val mapVpMatrix = FloatArray(16)
  private val mapCamEye = FloatArray(3)
  private val mapFocusPos = FloatArray(3)

  private val sensorVecLocal = FloatArray(3)
  private val sensorVecLiveWorld = FloatArray(3)
  private val sensorVecMapWorld = FloatArray(3)
  private val forwardLocal = floatArrayOf(0f, 0f, -1f)
  private val forwardLiveWorld = FloatArray(3)
  private val forwardMapWorld = FloatArray(3)
  private val mapPosePos = FloatArray(3)

  private var frameCounter = 0
  private var prevFrameStartMs = SystemClock.elapsedRealtime()
  private var avgFrameWorkMs = 8.0f
  private var lodStride = 1
  private var smoothFramesUnderBudget = 0
  private var fpsFrames = 0
  private var fpsWindowStartMs = SystemClock.elapsedRealtime()
  private var measuredFps = 30
  private var loggedRenderErrorCount = 0

  fun notifyViewportChanged(rotation: Int, width: Int, height: Int) {
    displayRotation = rotation
    if (width > 0 && height > 0) {
      surfaceWidth = width
      surfaceHeight = height
    }
  }

  fun clearCompiledSplats() {
    synchronized(stagingLock) {
      stagedCompiledSplatVerts = 0
      readySplatSeq++
    }
  }

  fun compileCurrentScanAsync(onComplete: (CompiledScanReport) -> Unit) {
    builderExecutor.execute {
      try {
        stagingCompiledSplatBuf.limit(stagingCompiledSplatBuf.capacity())
        val output = ScanCompiler.compileIntoBuffer(worldStore, stagingCompiledSplatBuf)
        synchronized(stagingLock) {
          stagedCompiledSplatVerts = output.splatVertexCount
          readySplatSeq++
        }
        TricorderDiagnostics.info(
          "ScanCompiler",
          "Compiled ${output.report.splatCount} 3D Gaussian splats in ${output.report.compileDurationMs}ms"
        )
        onComplete(output.report)
      } catch (t: Throwable) {
        TricorderDiagnostics.error("ScanCompiler", "Compile failed", t)
      }
    }
  }

  fun forceImmediateRebuild() {
    builtStructGen = -1
    builtSensorGen = -1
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

      val vbos = IntArray(7)
      GLES30.glGenBuffers(7, vbos, 0)
      gridVboId = vbos[0]
      meshVboId = vbos[1]
      structPointVboId = vbos[2]
      compiledSplatVboId = vbos[3]
      sensorVboId = vbos[4]
      emfVectorVboId = vbos[5]
      trajectoryVboId = vbos[6]

      uploadedStructSeq = -1
      uploadedSensorSeq = -1
      uploadedSplatSeq = -1
      uploadedTrajGen = -1
      forceImmediateRebuild()

      bgProgram = compileProgram("bgProgram", BG_VERT_SHADER, BG_FRAG_SHADER)
      cvCornerProgram = compileProgram("cvCornerProgram", CV_CORNER_VERT_SHADER, CV_CORNER_FRAG_SHADER)
      compiledSplatProgram = compileProgram("compiledSplatProgram", COMPILED_SPLAT_VERT_SHADER, COMPILED_SPLAT_FRAG_SHADER)
      solidMeshProgram = compileProgram("solidMeshProgram", SOLID_MESH_VERT_SHADER, SOLID_MESH_FRAG_SHADER)
      structPointProgram = compileProgram("structPointProgram", STRUCT_VERT_SHADER, STRUCT_FRAG_SHADER)
      sensorSphereProgram = compileProgram("sensorSphereProgram", SENSOR_VERT_SHADER, SENSOR_FRAG_SHADER)
      lineProgram = compileProgram("lineProgram", LINE_VERT_SHADER, LINE_FRAG_SHADER)

      buildStaticReferenceGridVbo()
      val rendererName = GLES30.glGetString(GLES30.GL_RENDERER) ?: "Unknown GPU"
      TricorderDiagnostics.info("GLInit", "OpenGL ES 3.0 v0.5 (Splats + Blueprint + VBOs) ready on $rendererName")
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
    val frameStartMs = SystemClock.elapsedRealtime()
    try {
      renderFrameInternal(frameStartMs)
    } catch (t: Throwable) {
      if (loggedRenderErrorCount < 10) {
        loggedRenderErrorCount++
        TricorderDiagnostics.error("GLRender", "Caught exception in onDrawFrame", t)
      }
    }

    val workElapsedMs = (SystemClock.elapsedRealtime() - frameStartMs).toFloat()
    avgFrameWorkMs = avgFrameWorkMs * 0.88f + workElapsedMs * 0.12f

    if (avgFrameWorkMs > 24.0f && lodStride < 3) {
      lodStride++
      smoothFramesUnderBudget = 0
    } else if (avgFrameWorkMs < 10.5f && lodStride > 1) {
      smoothFramesUnderBudget++
      if (smoothFramesUnderBudget > 90) {
        lodStride--
        smoothFramesUnderBudget = 0
      }
    } else {
      smoothFramesUnderBudget = 0
    }

    val totalElapsed = SystemClock.elapsedRealtime() - frameStartMs
    val sleepMs = TARGET_FRAME_MS - totalElapsed
    if (sleepMs in 2L..28L) {
      try {
        Thread.sleep(sleepMs)
      } catch (_: InterruptedException) {
      }
    }
  }

  private fun renderFrameInternal(nowMs: Long) {
    val dtSec = ((nowMs - prevFrameStartMs) * 0.001f).coerceIn(0.005f, 0.12f)
    prevFrameStartMs = nowMs

    fpsFrames++
    if (nowMs - fpsWindowStartMs >= 1000L) {
      measuredFps = ((fpsFrames * 1000L) / (nowMs - fpsWindowStartMs).coerceAtLeast(1L)).toInt()
      fpsFrames = 0
      fpsWindowStartMs = nowMs
    }

    val curSessionMode = sessionMode
    val mode = if (curSessionMode == ScanSessionMode.READ_ONLY_REVIEW &&
      viewMode != ViewMode.BLUEPRINT_2D
    ) {
      ViewMode.DOLLHOUSE_3D
    } else {
      viewMode
    }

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

    // 1. ARCore Update (Skipped completely in READ_ONLY_REVIEW / Analysis Studio!)
    val activeSession = session
    var displayPose: Pose? = null
    var isTracking = false
    var statusText = when (curSessionMode) {
      ScanSessionMode.READ_ONLY_REVIEW -> "ANALYSIS STUDIO"
      ScanSessionMode.RELOCALIZING_PARTICLES -> "RELOCALIZING (${relocalizer.convergencePct}%)"
      ScanSessionMode.LIVE_SCANNING -> "AR Session Initializing..."
    }
    var arFrame: Frame? = null

    if (activeSession != null && curSessionMode != ScanSessionMode.READ_ONLY_REVIEW) {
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
          displayPose = camera.displayOrientedPose
          val liveX = displayPose.tx()
          val liveY = displayPose.ty()
          val liveZ = displayPose.tz()

          displayPose.rotateVector(forwardLocal, 0, forwardLiveWorld, 0)
          latestLiveX = liveX
          latestLiveY = liveY
          latestLiveZ = liveZ
          latestLiveYaw = atan2(-forwardLiveWorld[0], -forwardLiveWorld[2])

          relocalizer.transformPointToMap(liveX, liveY, liveZ, mapPosePos, 0)
          relocalizer.rotateVectorToMap(
            forwardLiveWorld[0],
            forwardLiveWorld[1],
            forwardLiveWorld[2],
            forwardMapWorld,
            0
          )

          camera.getViewMatrix(arViewMatrix, 0)
          camera.getProjectionMatrix(arProjMatrix, 0, 0.05f, 60.0f)
          Matrix.multiplyMM(arVpMatrix, 0, arProjMatrix, 0, arViewMatrix, 0)

          frameCounter++

          if (curSessionMode == ScanSessionMode.RELOCALIZING_PARTICLES) {
            orbitCamera.stepFrame(dtSec, false, 0f, 0f, 0f, 0f, -1f)
            if (frameCounter % 2 == 0) {
              val extracted = depthExtractor.extractWorldPoints(frame, camera, useDepthApi)
              if (extracted > 0) {
                val snap = latestSensorsProvider()
                val locked = relocalizer.stepUpdate(
                  worldStore = worldStore,
                  livePhoneX = liveX,
                  livePhoneY = liveY,
                  livePhoneZ = liveZ,
                  liveDepthPoints = depthExtractor.batchPoints,
                  liveDepthCount = extracted,
                  liveSensors = snap
                )
                if (locked) {
                  onRelocalizationConverged()
                }
              }
            }
            statusText = "PARTICLE FILTER ${relocalizer.convergencePct}% — AIM AT WALLS/CORNERS"
          } else {
            orbitCamera.stepFrame(
              dtSec = dtSec,
              hasLivePose = true,
              phoneX = mapPosePos[0],
              phoneY = mapPosePos[1],
              phoneZ = mapPosePos[2],
              lookWorldX = forwardMapWorld[0],
              lookWorldZ = forwardMapWorld[2]
            )

            val depthCadence = if (lodStride == 1) 2 else 4
            if (isRecording && frameCounter % depthCadence == 0) {
              val extracted = depthExtractor.extractWorldPoints(frame, camera, useDepthApi)
              if (extracted > 0) {
                relocalizer.transformBatchDepthPointsInPlace(depthExtractor.batchPoints, extracted)
                worldStore.addStructurePoints(depthExtractor.batchPoints, extracted)
              }
              if (depthExtractor.hasValidCarveGrid &&
                relocalizer.offsetTx == 0f &&
                relocalizer.offsetYawRad == 0f
              ) {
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

            if (isRecording && frameCounter % 3 == 0) {
              val snap = latestSensorsProvider()
              sensorVecLocal[0] = snap.emfSensorBx
              sensorVecLocal[1] = snap.emfSensorBy
              sensorVecLocal[2] = snap.emfSensorBz
              displayPose.rotateVector(sensorVecLocal, 0, sensorVecLiveWorld, 0)
              relocalizer.rotateVectorToMap(
                sensorVecLiveWorld[0],
                sensorVecLiveWorld[1],
                sensorVecLiveWorld[2],
                sensorVecMapWorld,
                0
              )

              worldStore.recordSensorPoseSample(
                wx = mapPosePos[0],
                wy = mapPosePos[1],
                wz = mapPosePos[2],
                emfWorldX = sensorVecMapWorld[0],
                emfWorldY = sensorVecMapWorld[1],
                emfWorldZ = sensorVecMapWorld[2],
                snapshot = snap
              )
            }

            statusText = if (depthExtractor.isFastSweep) {
              "FAST SWEEP — STABILIZING"
            } else {
              "6-DoF SLAM LOCKED"
            }
          }
        } else {
          orbitCamera.stepFrame(dtSec, false, 0f, 0f, 0f, 0f, -1f)
          statusText = "Move phone gently (${camera.trackingFailureReason})"
        }
      } catch (t: Throwable) {
        orbitCamera.stepFrame(dtSec, false, 0f, 0f, 0f, 0f, -1f)
      }
    } else {
      orbitCamera.stepFrame(dtSec, false, 0f, 0f, 0f, 0f, -1f)
    }

    uploadDirtyVbosIfNeeded()
    scheduleAsyncBuildIfNeeded(nowMs)

    // 2. Render CV Camera Viewport
    if ((mode == ViewMode.SPLIT_DUAL || mode == ViewMode.AR_XRAY) && curSessionMode != ScanSessionMode.READ_ONLY_REVIEW) {
      GLES30.glEnable(GLES30.GL_SCISSOR_TEST)
      GLES30.glViewport(insetPx, cvBottomY, paneW, cvHeight)
      GLES30.glScissor(insetPx, cvBottomY, paneW, cvHeight)
      GLES30.glClearColor(0.02f, 0.04f, 0.05f, 1.0f)
      GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

      if (arFrame != null && texCoordsInitialized && bgProgram != 0) {
        drawCameraBackground(monoPhosphor = (cvStyle == CvVisualStyle.PHOSPHOR_GREEN))
      }

      if (isTracking) {
        GLES30.glEnable(GLES30.GL_DEPTH_TEST)
        GLES30.glDepthMask(true)

        if (mode == ViewMode.AR_XRAY && curSessionMode == ScanSessionMode.LIVE_SCANNING) {
          if (showStructure) {
            drawActiveStructureRepresentation(arVpMatrix, alpha = 0.45f, cutaway = false, isSplit = false)
          }
          if (showSensors) {
            drawSensorVbos(arVpMatrix, sphereScale = 56.0f, isOrtho = false)
          }
        }

        GLES30.glDisable(GLES30.GL_DEPTH_TEST)
        if (currentCvTrailVertices > 0) {
          drawClientColoredLines(arVpMatrix, cvTrailLineBuffer, currentCvTrailVertices, lineWidth = 2.2f)
        }
        if (currentCvFeatureCount > 0) {
          drawCvFeatureReticles(arVpMatrix, currentCvFeatureCount)
        }
      }
      GLES30.glDisable(GLES30.GL_SCISSOR_TEST)
    }

    // 3. Render 3D / 2D Blueprint Viewport
    if (mode == ViewMode.SPLIT_DUAL || mode == ViewMode.DOLLHOUSE_3D || mode == ViewMode.BLUEPRINT_2D) {
      GLES30.glEnable(GLES30.GL_SCISSOR_TEST)
      GLES30.glViewport(insetPx, mapBottomY, paneW, mapHeight)
      GLES30.glScissor(insetPx, mapBottomY, paneW, mapHeight)
      if (mode == ViewMode.BLUEPRINT_2D) {
        GLES30.glClearColor(0.02f, 0.055f, 0.11f, 1.0f)
      } else {
        GLES30.glClearColor(0.035f, 0.055f, 0.09f, 1.0f)
      }
      GLES30.glClear(GLES30.GL_COLOR_BUFFER_BIT or GLES30.GL_DEPTH_BUFFER_BIT)

      val mapAspect = paneW.toFloat() / mapHeight.toFloat()
      val isOrtho = (mode == ViewMode.BLUEPRINT_2D)
      if (isOrtho) {
        orbitCamera.computeBlueprintOrthoProjection(mapAspect, mapViewMatrix, mapProjMatrix, mapVpMatrix)
      } else {
        orbitCamera.computeViewProjection(
          aspect = mapAspect,
          outView = mapViewMatrix,
          outProj = mapProjMatrix,
          outVp = mapVpMatrix,
          outEyePos = mapCamEye,
          outTargetPos = mapFocusPos
        )
      }

      val enableCutaway = (!isOrtho && curSessionMode == ScanSessionMode.LIVE_SCANNING && isTracking)
      if (enableCutaway) {
        mapFocusPos[0] = mapPosePos[0]
        mapFocusPos[1] = mapPosePos[1]
        mapFocusPos[2] = mapPosePos[2]
      }

      GLES30.glEnable(GLES30.GL_DEPTH_TEST)
      GLES30.glDepthMask(true)

      drawStaticReferenceGridVbo(mapVpMatrix)
      drawTrajectoryVboAndGizmo(
        vp = mapVpMatrix,
        showGizmo = (curSessionMode == ScanSessionMode.LIVE_SCANNING && isTracking),
        poseMapPos = mapPosePos,
        lookMapDir = forwardMapWorld
      )

      if (showStructure) {
        drawActiveStructureRepresentation(
          vp = mapVpMatrix,
          alpha = 0.96f,
          cutaway = enableCutaway,
          isSplit = (mode == ViewMode.SPLIT_DUAL)
        )
      }

      if (showSensors) {
        val splatScale = when {
          isOrtho && sensorFieldMode == SensorFieldMode.IMPUTED_HEATMAP -> 64.0f
          isOrtho -> 40.0f
          sensorFieldMode == SensorFieldMode.IMPUTED_HEATMAP && mode == ViewMode.SPLIT_DUAL -> 48.0f
          sensorFieldMode == SensorFieldMode.IMPUTED_HEATMAP -> 64.0f
          mode == ViewMode.SPLIT_DUAL -> 36.0f
          else -> 50.0f
        }
        drawSensorVbos(mapVpMatrix, splatScale, isOrtho = isOrtho)
      }

      // Draw Analysis Hotspot Beacons (Peak = Magenta/Gold pillar, Min = Cyan pillar)
      drawHotspotBeacons(mapVpMatrix)

      if (curSessionMode == ScanSessionMode.RELOCALIZING_PARTICLES && isTracking) {
        val pCount = relocalizer.writeParticleCloud(latestLiveX, latestLiveY, latestLiveZ, particleCloudBuffer)
        if (pCount > 0) {
          drawClientParticles(mapVpMatrix, particleCloudBuffer, pCount)
        }
      }

      GLES30.glDisable(GLES30.GL_SCISSOR_TEST)
    }

    val lodPct = when (lodStride) {
      1 -> 100
      2 -> 50
      else -> 33
    }

    if (frameCounter % 3 == 0 || curSessionMode != ScanSessionMode.LIVE_SCANNING) {
      onFrameTelemetry(
        isTracking,
        depthExtractor.isFastSweep,
        statusText,
        mapPosePos[0],
        mapPosePos[1],
        mapPosePos[2],
        currentCvFeatureCount,
        measuredFps,
        avgFrameWorkMs,
        lodPct,
        relocalizer.convergencePct
      )
    }
  }

  private fun drawActiveStructureRepresentation(
    vp: FloatArray,
    alpha: Float,
    cutaway: Boolean,
    isSplit: Boolean
  ) {
    when (surfaceMode) {
      SurfaceRenderMode.COMPILED_SPLATS -> {
        if (gpuCompiledSplatVerts >= 6) {
          drawCompiledSplatsVbo(vp)
        } else {
          drawSolidMeshVbo(vp, alpha, cutaway)
        }
      }
      SurfaceRenderMode.SOLID_MESH -> drawSolidMeshVbo(vp, alpha, cutaway)
      SurfaceRenderMode.POINT_CLOUD -> drawStructPointsVbo(
        vp = vp,
        pointScale = if (isSplit) 9.5f else 13.0f,
        alpha = alpha,
        cutaway = cutaway
      )
    }
  }

  private fun drawCompiledSplatsVbo(vp: FloatArray) {
    if (compiledSplatProgram == 0 || gpuCompiledSplatVerts < 6) return
    GLES30.glUseProgram(compiledSplatProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(compiledSplatProgram, "uVP"), 1, false, vp, 0)
    GLES30.glUniform1i(GLES30.glGetUniformLocation(compiledSplatProgram, "uSliceEnabled"), if (sliceEnabled) 1 else 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(compiledSplatProgram, "uSliceCeil"), sliceCeilingMeters)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(compiledSplatProgram, "uSliceFloor"), sliceFloorMeters)

    val stride = ScanCompiler.SPLAT_FLOATS_PER_VERTEX * 4
    val posLoc = GLES30.glGetAttribLocation(compiledSplatProgram, "aPosition")
    val uvLoc = GLES30.glGetAttribLocation(compiledSplatProgram, "aUv")
    val colLoc = GLES30.glGetAttribLocation(compiledSplatProgram, "aColor")

    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, compiledSplatVboId)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, 0)
    GLES30.glEnableVertexAttribArray(uvLoc)
    GLES30.glVertexAttribPointer(uvLoc, 2, GLES30.GL_FLOAT, false, stride, 12)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, stride, 20)

    GLES30.glDrawArrays(GLES30.GL_TRIANGLES, 0, gpuCompiledSplatVerts)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(uvLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun drawHotspotBeacons(vp: FloatArray) {
    val maxP = hotspotMaxPos
    val minP = hotspotMinPos
    if (maxP == null && minP == null) return

    deviceGizmoBuffer.clear()
    var verts = 0

    fun addBeacon(pos: FloatArray, r: Float, g: Float, b: Float) {
      val x = pos[0]; val y = pos[1]; val z = pos[2]
      // Vertical 0.85m flagpole + 3D cross marker
      if (putColoredVertexSafe(deviceGizmoBuffer, x, y - 0.1f, z, r, g, b)) verts++
      if (putColoredVertexSafe(deviceGizmoBuffer, x, y + 0.75f, z, 1f, 1f, 1f)) verts++
      if (putColoredVertexSafe(deviceGizmoBuffer, x - 0.16f, y + 0.65f, z, r, g, b)) verts++
      if (putColoredVertexSafe(deviceGizmoBuffer, x + 0.16f, y + 0.65f, z, r, g, b)) verts++
      if (putColoredVertexSafe(deviceGizmoBuffer, x, y + 0.65f, z - 0.16f, r, g, b)) verts++
      if (putColoredVertexSafe(deviceGizmoBuffer, x, y + 0.65f, z + 0.16f, r, g, b)) verts++
    }

    if (maxP != null && maxP.size >= 3) addBeacon(maxP, 1.0f, 0.25f, 0.35f) // Peak = Bright Red-Coral
    if (minP != null && minP.size >= 3) addBeacon(minP, 0.15f, 0.85f, 1.0f) // Min = Ice Cyan

    deviceGizmoBuffer.flip()
    if (verts > 0) {
      GLES30.glDisable(GLES30.GL_DEPTH_TEST)
      drawClientColoredLines(vp, deviceGizmoBuffer, verts, lineWidth = 4.5f)
      GLES30.glEnable(GLES30.GL_DEPTH_TEST)
    }
  }

  private fun uploadDirtyVbosIfNeeded() {
    synchronized(stagingLock) {
      if (readySplatSeq != uploadedSplatSeq) {
        gpuCompiledSplatVerts = stagedCompiledSplatVerts
        if (stagedCompiledSplatVerts > 0) {
          stagingCompiledSplatBuf.position(0)
          stagingCompiledSplatBuf.limit(stagedCompiledSplatVerts * ScanCompiler.SPLAT_FLOATS_PER_VERTEX)
          GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, compiledSplatVboId)
          GLES30.glBufferData(
            GLES30.GL_ARRAY_BUFFER,
            stagedCompiledSplatVerts * ScanCompiler.SPLAT_FLOATS_PER_VERTEX * 4,
            stagingCompiledSplatBuf,
            GLES30.GL_STATIC_DRAW
          )
          GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
        }
        uploadedSplatSeq = readySplatSeq
      }

      if (readyStructSeq != uploadedStructSeq) {
        gpuMeshVertexCount = stagedMeshVerts
        if (stagedMeshVerts > 0) {
          stagingMeshBuf.position(0)
          stagingMeshBuf.limit(stagedMeshVerts * SpatialWorldStore.MESH_FLOATS_PER_VERTEX)
          GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, meshVboId)
          GLES30.glBufferData(
            GLES30.GL_ARRAY_BUFFER,
            stagedMeshVerts * SpatialWorldStore.MESH_FLOATS_PER_VERTEX * 4,
            stagingMeshBuf,
            GLES30.GL_DYNAMIC_DRAW
          )
        }
        gpuStructPointCount = stagedPointCount
        if (stagedPointCount > 0) {
          stagingPointBuf.position(0)
          stagingPointBuf.limit(stagedPointCount * SpatialWorldStore.STRUCT_POINT_FLOATS)
          GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, structPointVboId)
          GLES30.glBufferData(
            GLES30.GL_ARRAY_BUFFER,
            stagedPointCount * SpatialWorldStore.STRUCT_POINT_FLOATS * 4,
            stagingPointBuf,
            GLES30.GL_DYNAMIC_DRAW
          )
        }
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
        uploadedStructSeq = readyStructSeq
      }

      if (readySensorSeq != uploadedSensorSeq) {
        gpuSensorPointCount = stagedSensorPts
        if (stagedSensorPts > 0) {
          stagingSensorBuf.position(0)
          stagingSensorBuf.limit(stagedSensorPts * SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX)
          GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, sensorVboId)
          GLES30.glBufferData(
            GLES30.GL_ARRAY_BUFFER,
            stagedSensorPts * SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX * 4,
            stagingSensorBuf,
            GLES30.GL_DYNAMIC_DRAW
          )
        }
        gpuEmfVectorVerts = stagedEmfVerts
        if (stagedEmfVerts > 0) {
          stagingEmfVecBuf.position(0)
          stagingEmfVecBuf.limit(stagedEmfVerts * 6)
          GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, emfVectorVboId)
          GLES30.glBufferData(
            GLES30.GL_ARRAY_BUFFER,
            stagedEmfVerts * 6 * 4,
            stagingEmfVecBuf,
            GLES30.GL_DYNAMIC_DRAW
          )
        }
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
        uploadedSensorSeq = readySensorSeq
      }
    }

    val curTrajGen = worldStore.trajectoryGeneration
    if (curTrajGen != uploadedTrajGen) {
      val tCount = worldStore.copyTrajectoryBuffer(trajectoryScratchBuf)
      gpuTrajectoryVerts = tCount
      if (tCount > 0) {
        trajectoryScratchBuf.position(0)
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, trajectoryVboId)
        GLES30.glBufferData(
          GLES30.GL_ARRAY_BUFFER,
          tCount * 3 * 4,
          trajectoryScratchBuf,
          GLES30.GL_DYNAMIC_DRAW
        )
        GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
      }
      uploadedTrajGen = curTrajGen
    }
  }

  private fun scheduleAsyncBuildIfNeeded(nowMs: Long) {
    val curStructGen = worldStore.structureGeneration
    val curSensorGen = worldStore.sensorGeneration
    val reqLayer = activeLayer
    val reqFieldMode = sensorFieldMode
    val reqBssid = selectedWifiBssid
    val reqSlice = sliceEnabled
    val reqSliceY = sliceCeilingMeters
    val reqLod = lodStride

    val uiChanged = reqLayer != builtLayer ||
      reqFieldMode != builtFieldMode ||
      reqBssid != builtBssid ||
      reqSlice != builtSliceEnabled ||
      reqSliceY != builtSliceY ||
      reqLod != builtLodStride

    val dataChanged = (nowMs - lastAsyncBuildMs >= 420L) &&
      (curStructGen != builtStructGen || curSensorGen != builtSensorGen)

    if ((!uiChanged && !dataChanged) || !builderBusy.compareAndSet(false, true)) return
    lastAsyncBuildMs = nowMs

    val rebuildStruct = uiChanged || (curStructGen != builtStructGen)
    val rebuildSensors = uiChanged || (curSensorGen != builtSensorGen)

    builderExecutor.execute {
      try {
        var newMeshVerts = stagedMeshVerts
        var newPtCount = stagedPointCount
        if (rebuildStruct) {
          stagingMeshBuf.limit(stagingMeshBuf.capacity())
          stagingPointBuf.limit(stagingPointBuf.capacity())
          val res = worldStore.buildStructureAndMeshLockFree(
            meshBuffer = stagingMeshBuf,
            pointBuffer = stagingPointBuf,
            sliceEnabled = reqSlice,
            sliceCeilingY = reqSliceY,
            lodStride = reqLod
          )
          newMeshVerts = res.first
          newPtCount = res.second
        }

        var newSensorPts = stagedSensorPts
        var newEmfVerts = stagedEmfVerts
        if (rebuildSensors) {
          stagingSensorBuf.limit(stagingSensorBuf.capacity())
          stagingEmfVecBuf.limit(stagingEmfVecBuf.capacity())
          val res = worldStore.buildSensorBuffers(
            layer = reqLayer,
            fieldMode = reqFieldMode,
            selectedWifiBssid = reqBssid,
            sliceEnabled = reqSlice,
            sliceCeilingY = reqSliceY,
            pointBuffer = stagingSensorBuf,
            vectorLineBuffer = stagingEmfVecBuf
          )
          newSensorPts = res.first
          newEmfVerts = res.second
        }

        synchronized(stagingLock) {
          if (rebuildStruct) {
            stagedMeshVerts = newMeshVerts
            stagedPointCount = newPtCount
            readyStructSeq++
            builtStructGen = curStructGen
          }
          if (rebuildSensors) {
            stagedSensorPts = newSensorPts
            stagedEmfVerts = newEmfVerts
            readySensorSeq++
            builtSensorGen = curSensorGen
          }
          builtLayer = reqLayer
          builtFieldMode = reqFieldMode
          builtBssid = reqBssid
          builtSliceEnabled = reqSlice
          builtSliceY = reqSliceY
          builtLodStride = reqLod
        }
      } catch (t: Throwable) {
        TricorderDiagnostics.error("AsyncBuilder", "VBO staging error", t)
      } finally {
        builderBusy.set(false)
      }
    }
  }

  private fun drawSolidMeshVbo(vp: FloatArray, alpha: Float, cutaway: Boolean) {
    if (solidMeshProgram == 0 || gpuMeshVertexCount < 3) return
    GLES30.glUseProgram(solidMeshProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(solidMeshProgram, "uVP"), 1, false, vp, 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(solidMeshProgram, "uAlpha"), alpha)
    GLES30.glUniform1i(GLES30.glGetUniformLocation(solidMeshProgram, "uCutawayEnabled"), if (cutaway) 1 else 0)
    if (cutaway) {
      GLES30.glUniform3fv(GLES30.glGetUniformLocation(solidMeshProgram, "uCamEye"), 1, mapCamEye, 0)
      GLES30.glUniform3fv(GLES30.glGetUniformLocation(solidMeshProgram, "uFocusPos"), 1, mapFocusPos, 0)
    }

    if (alpha < 0.99f) {
      GLES30.glEnable(GLES30.GL_BLEND)
      GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
    }

    val stride = SpatialWorldStore.MESH_FLOATS_PER_VERTEX * 4
    val posLoc = GLES30.glGetAttribLocation(solidMeshProgram, "aPosition")
    val normLoc = GLES30.glGetAttribLocation(solidMeshProgram, "aNormal")
    val colLoc = GLES30.glGetAttribLocation(solidMeshProgram, "aColor")

    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, meshVboId)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, 0)
    GLES30.glEnableVertexAttribArray(normLoc)
    GLES30.glVertexAttribPointer(normLoc, 3, GLES30.GL_FLOAT, false, stride, 12)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, stride, 24)

    GLES30.glDrawArrays(GLES30.GL_TRIANGLES, 0, gpuMeshVertexCount)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(normLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
    GLES30.glDisable(GLES30.GL_BLEND)
  }

  private fun drawStructPointsVbo(vp: FloatArray, pointScale: Float, alpha: Float, cutaway: Boolean) {
    if (structPointProgram == 0 || gpuStructPointCount <= 0) return
    GLES30.glUseProgram(structPointProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(structPointProgram, "uVP"), 1, false, vp, 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uPointScale"), pointScale)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uAlpha"), alpha)
    GLES30.glUniform1i(GLES30.glGetUniformLocation(structPointProgram, "uCutawayEnabled"), if (cutaway) 1 else 0)
    if (cutaway) {
      GLES30.glUniform3fv(GLES30.glGetUniformLocation(structPointProgram, "uCamEye"), 1, mapCamEye, 0)
      GLES30.glUniform3fv(GLES30.glGetUniformLocation(structPointProgram, "uFocusPos"), 1, mapFocusPos, 0)
    }

    val stride = SpatialWorldStore.STRUCT_POINT_FLOATS * 4
    val posLoc = GLES30.glGetAttribLocation(structPointProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(structPointProgram, "aColor")

    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, structPointVboId)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, 0)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, stride, 12)

    GLES30.glDrawArrays(GLES30.GL_POINTS, 0, gpuStructPointCount)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun drawSensorVbos(vp: FloatArray, sphereScale: Float, isOrtho: Boolean) {
    if (gpuEmfVectorVerts > 0 && activeLayer == SensorLayer.EMF && lineProgram != 0) {
      GLES30.glUseProgram(lineProgram)
      GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(lineProgram, "uVP"), 1, false, vp, 0)
      GLES30.glLineWidth(3.5f)
      val posLoc = GLES30.glGetAttribLocation(lineProgram, "aPosition")
      val colLoc = GLES30.glGetAttribLocation(lineProgram, "aColor")
      GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, emfVectorVboId)
      GLES30.glEnableVertexAttribArray(posLoc)
      GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, 24, 0)
      GLES30.glEnableVertexAttribArray(colLoc)
      GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, 24, 12)
      GLES30.glDrawArrays(GLES30.GL_LINES, 0, gpuEmfVectorVerts)
      GLES30.glDisableVertexAttribArray(posLoc)
      GLES30.glDisableVertexAttribArray(colLoc)
      GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
    }

    if (gpuSensorPointCount <= 0 || sensorSphereProgram == 0) return
    GLES30.glEnable(GLES30.GL_BLEND)
    GLES30.glBlendFunc(GLES30.GL_SRC_ALPHA, GLES30.GL_ONE_MINUS_SRC_ALPHA)
    GLES30.glDepthMask(false)

    GLES30.glUseProgram(sensorSphereProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(sensorSphereProgram, "uVP"), 1, false, vp, 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(sensorSphereProgram, "uPointScale"), sphereScale)
    GLES30.glUniform1i(GLES30.glGetUniformLocation(sensorSphereProgram, "uOrthoMode"), if (isOrtho) 1 else 0)

    val stride = SpatialWorldStore.SENSOR_FLOATS_PER_VERTEX * 4
    val posLoc = GLES30.glGetAttribLocation(sensorSphereProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(sensorSphereProgram, "aColor")

    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, sensorVboId)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, stride, 0)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 4, GLES30.GL_FLOAT, false, stride, 12)

    GLES30.glDrawArrays(GLES30.GL_POINTS, 0, gpuSensorPointCount)

    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
    GLES30.glDepthMask(true)
    GLES30.glDisable(GLES30.GL_BLEND)
  }

  private fun buildStaticReferenceGridVbo() {
    val halfExtent = 10
    val lineCount = (halfExtent * 2 + 1) * 2 + 3
    val buf = allocateDirectFloatBuffer((lineCount * 2 + 8) * 6)
    val floorY = -1.2f
    var written = 0

    for (i in -halfExtent..halfExtent) {
      val f = i.toFloat()
      val bright = if (i == 0) 0.30f else 0.14f
      if (putColoredVertexSafe(buf, f, floorY, -halfExtent.toFloat(), bright * 0.7f, bright * 0.9f, bright * 1.2f)) written++
      if (putColoredVertexSafe(buf, f, floorY, halfExtent.toFloat(), bright * 0.7f, bright * 0.9f, bright * 1.2f)) written++
      if (putColoredVertexSafe(buf, -halfExtent.toFloat(), floorY, f, bright * 0.7f, bright * 0.9f, bright * 1.2f)) written++
      if (putColoredVertexSafe(buf, halfExtent.toFloat(), floorY, f, bright * 0.7f, bright * 0.9f, bright * 1.2f)) written++
    }
    if (putColoredVertexSafe(buf, 0f, 0f, 0f, 1f, 0.25f, 0.25f)) written++
    if (putColoredVertexSafe(buf, 0.5f, 0f, 0f, 1f, 0.25f, 0.25f)) written++
    if (putColoredVertexSafe(buf, 0f, 0f, 0f, 0.25f, 1f, 0.4f)) written++
    if (putColoredVertexSafe(buf, 0f, 0.5f, 0f, 0.25f, 1f, 0.4f)) written++
    if (putColoredVertexSafe(buf, 0f, 0f, 0f, 0.3f, 0.6f, 1f)) written++
    if (putColoredVertexSafe(buf, 0f, 0f, 0.5f, 0.3f, 0.6f, 1f)) written++
    buf.flip()
    gridVertexCount = written

    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, gridVboId)
    GLES30.glBufferData(GLES30.GL_ARRAY_BUFFER, written * 6 * 4, buf, GLES30.GL_STATIC_DRAW)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun drawStaticReferenceGridVbo(vp: FloatArray) {
    if (lineProgram == 0 || gridVertexCount <= 0) return
    GLES30.glUseProgram(lineProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(lineProgram, "uVP"), 1, false, vp, 0)
    GLES30.glLineWidth(1.5f)
    val posLoc = GLES30.glGetAttribLocation(lineProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(lineProgram, "aColor")
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, gridVboId)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, 24, 0)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, 24, 12)
    GLES30.glDrawArrays(GLES30.GL_LINES, 0, gridVertexCount)
    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
    GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
  }

  private fun drawTrajectoryVboAndGizmo(
    vp: FloatArray,
    showGizmo: Boolean,
    poseMapPos: FloatArray,
    lookMapDir: FloatArray
  ) {
    if (gpuTrajectoryVerts >= 2 && structPointProgram != 0) {
      GLES30.glUseProgram(structPointProgram)
      GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(structPointProgram, "uVP"), 1, false, vp, 0)
      GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uPointScale"), 6.0f)
      GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uAlpha"), 0.90f)
      GLES30.glUniform1i(GLES30.glGetUniformLocation(structPointProgram, "uCutawayEnabled"), 0)

      val posLoc = GLES30.glGetAttribLocation(structPointProgram, "aPosition")
      val colLoc = GLES30.glGetAttribLocation(structPointProgram, "aColor")
      GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, trajectoryVboId)
      GLES30.glEnableVertexAttribArray(posLoc)
      GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, 12, 0)
      GLES30.glDisableVertexAttribArray(colLoc)
      GLES30.glVertexAttrib3f(colLoc, 0.1f, 0.95f, 1.0f)
      GLES30.glLineWidth(2.8f)
      GLES30.glDrawArrays(GLES30.GL_LINE_STRIP, 0, gpuTrajectoryVerts)
      GLES30.glDisableVertexAttribArray(posLoc)
      GLES30.glBindBuffer(GLES30.GL_ARRAY_BUFFER, 0)
    }

    if (showGizmo) {
      deviceGizmoBuffer.clear()
      var gizmoVerts = 0
      val ox = poseMapPos[0]; val oy = poseMapPos[1]; val oz = poseMapPos[2]
      val lx = lookMapDir[0]; val ly = lookMapDir[1]; val lz = lookMapDir[2]

      var rx = -lz
      var rz = lx
      val rLen = sqrt(rx * rx + rz * rz).coerceAtLeast(1e-4f)
      rx = (rx / rLen) * 0.12f
      rz = (rz / rLen) * 0.12f
      val uy = 0.16f

      val cx = ox + lx * 0.34f
      val cy = oy + ly * 0.34f
      val cz = oz + lz * 0.34f

      val corners = arrayOf(
        floatArrayOf(cx - rx, cy - uy, cz - rz),
        floatArrayOf(cx + rx, cy - uy, cz + rz),
        floatArrayOf(cx + rx, cy + uy, cz + rz),
        floatArrayOf(cx - rx, cy + uy, cz - rz)
      )
      for (i in 0..3) {
        if (putColoredVertexSafe(deviceGizmoBuffer, ox, oy, oz, 0.15f, 1f, 0.9f)) gizmoVerts++
        if (putColoredVertexSafe(deviceGizmoBuffer, corners[i][0], corners[i][1], corners[i][2], 0.15f, 1f, 0.9f)) gizmoVerts++
      }
      for (i in 0..3) {
        val next = (i + 1) % 4
        if (putColoredVertexSafe(deviceGizmoBuffer, corners[i][0], corners[i][1], corners[i][2], 1f, 0.85f, 0.2f)) gizmoVerts++
        if (putColoredVertexSafe(deviceGizmoBuffer, corners[next][0], corners[next][1], corners[next][2], 1f, 0.85f, 0.2f)) gizmoVerts++
      }
      if (putColoredVertexSafe(deviceGizmoBuffer, ox, oy, oz, 0.25f, 1f, 0.4f)) gizmoVerts++
      if (putColoredVertexSafe(deviceGizmoBuffer, ox + lx * 1.15f, oy + ly * 1.15f, oz + lz * 1.15f, 0.25f, 1f, 0.4f)) gizmoVerts++

      deviceGizmoBuffer.flip()
      drawClientColoredLines(vp, deviceGizmoBuffer, gizmoVerts, lineWidth = 3.0f)
    }
  }

  private fun drawClientParticles(vp: FloatArray, buf: FloatBuffer, count: Int) {
    if (structPointProgram == 0 || count <= 0) return
    GLES30.glUseProgram(structPointProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(structPointProgram, "uVP"), 1, false, vp, 0)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uPointScale"), 20.0f)
    GLES30.glUniform1f(GLES30.glGetUniformLocation(structPointProgram, "uAlpha"), 0.95f)
    GLES30.glUniform1i(GLES30.glGetUniformLocation(structPointProgram, "uCutawayEnabled"), 0)

    val posLoc = GLES30.glGetAttribLocation(structPointProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(structPointProgram, "aColor")
    buf.position(0)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, 24, buf)
    buf.position(3)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, 24, buf)
    GLES30.glDrawArrays(GLES30.GL_POINTS, 0, count)
    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
  }

  private fun drawClientColoredLines(vp: FloatArray, buffer: FloatBuffer, vertexCount: Int, lineWidth: Float) {
    if (lineProgram == 0 || vertexCount <= 0) return
    GLES30.glUseProgram(lineProgram)
    GLES30.glUniformMatrix4fv(GLES30.glGetUniformLocation(lineProgram, "uVP"), 1, false, vp, 0)
    GLES30.glLineWidth(lineWidth)
    val posLoc = GLES30.glGetAttribLocation(lineProgram, "aPosition")
    val colLoc = GLES30.glGetAttribLocation(lineProgram, "aColor")
    buffer.position(0)
    GLES30.glEnableVertexAttribArray(posLoc)
    GLES30.glVertexAttribPointer(posLoc, 3, GLES30.GL_FLOAT, false, 24, buffer)
    buffer.position(3)
    GLES30.glEnableVertexAttribArray(colLoc)
    GLES30.glVertexAttribPointer(colLoc, 3, GLES30.GL_FLOAT, false, 24, buffer)
    GLES30.glDrawArrays(GLES30.GL_LINES, 0, vertexCount)
    GLES30.glDisableVertexAttribArray(posLoc)
    GLES30.glDisableVertexAttribArray(colLoc)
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
              prev[0] = x; prev[1] = y; prev[2] = z
            } else if (prevFeaturePositions.size < 1024) {
              prevFeaturePositions[id] = floatArrayOf(x, y, z)
            }
          }
        }

        if (prevFeaturePositions.size > 600) {
          val iter = prevFeaturePositions.keys.iterator()
          while (iter.hasNext()) {
            if (!currentSeenIds.contains(iter.next())) iter.remove()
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
