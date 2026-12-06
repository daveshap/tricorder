# Tricorder

Ad-free visuospatial scientific field mapper for Android (built for Google Pixel Pro).

Fuses **ARCore 6-DoF Visual-Inertial SLAM + 16-bit Raw Depth** with real-time environmental and radio telemetry into an interactive 3D volumetric map:

- **3D Structural Geometry (`5 cm` RGB Voxels):** Unprojects ARCore `acquireRawDepthImage16Bits()` + confidence maps fused with camera `YUV_420_888` color into up to 150,000 true-color world points.
- **3D Volumetric Sensor Field (`20 cm` Gaussian Splats + Vector Arrows):**
  - **Wi-Fi (2.4 / 5 / 6 GHz):** Continuous connected RSSI (`dBm`) + multi-AP BSSID sweeps with per-network spatial filtering.
  - **Bluetooth LE:** Unthrottled `SCAN_MODE_LOW_LATENCY` advertisement density & proximity RSSI (`dBm`).
  - **3D Uncalibrated EMF (`μT`):** `TYPE_MAGNETIC_FIELD_UNCALIBRATED` rotated by ARCore's 6-DoF pose into true world-space magnetic flux vectors `(Bx, By, Bz)` + magnitude.
  - **Luminosity (`Lux`):** Log-scaled ambient illuminance mapping (`TYPE_LIGHT`).
  - **Micro-Barometer (`hPa`):** Relative pressure differential mapping (`TYPE_PRESSURE`) for elevation and room-to-room HVAC pressure drops.
  - **GNSS / Cellular (`dB-Hz` / `dBm`):** Top-4 satellite `C/N0` indoor penetration + 5G/LTE fallback.
- **Dual Viewing Modes:**
  - **AR X-Ray:** Live camera pass-through overlaid with volumetric 3D sensor splats and wall depth points.
  - **3D Map (Dollhouse):** Touch orbit, zoom, pan, Y-axis ceiling slice slider, live phone frustum, and walk breadcrumb trail.
- **Scientific Export:** One-tap `.ply` point cloud export (`*_structure.ply` + `*_sensors.ply`) compatible with CloudCompare, MeshLab, Blender, and Python.

## Recommended Pixel Setup

For unthrottled multi-AP Wi-Fi scanning while walking:
1. **Settings → About phone → tap Build number 7 times**
2. **Settings → System → Developer options → Wi-Fi scan throttling → OFF**

## Headless Build

```powershell
.\gradlew.bat testDebugUnitTest assembleDebug
```

APK output: `app\build\outputs\apk\debug\app-debug.apk`
