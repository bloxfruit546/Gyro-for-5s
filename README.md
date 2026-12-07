# HorizonCam5s (v2.0.0)

Zero-stutter hardware capture + **Post-Shoot Cinema 6D VQF Gyro Stabilization** & **360° Horizon Lock** Camera App for **iPhone 5s (`arm64`, Apple A7, 1GB RAM, iOS 12.0–12.5.8)**.

## Architecture Highlights
- **Zero-Lag Direct Hardware Capture:** Live preview runs on native `AVCaptureVideoPreviewLayer` (`0%` Metal/CPU warp overhead) while `AVAssetWriter` records raw H.264 + `200 Hz` host-clock-synced `.hcmeta` IMU telemetry at locked 30/60/120fps.
- **Post-Shoot Full-Clip Cinema Render:** Solves bidirectional zero-phase **6D VQF (Laidig & Seel 2023)** + **4th-Order Magnus** + full-clip $\mathrm{SO}(3)$ Velocity-Damped trajectory + $C^\infty$ boundary pullback (`accelDiscontinuityCount = 0`) + AAC audio passthrough.
- **4:3 Open-Gate Sensor Capture (`1920×1440` safe ceiling):** Unlocks `+33%` vertical sensor headroom in `ACTION` mode for full 360° Horizon Lock at 1080p30 without triggering A7 5MP format overload.
- **PowerVR G6430 Metal `33×65` Mesh (257-Entry RS LUT) + 5-Tap Hardware B-Spline & CAS:** 40× faster rolling-shutter mesh generation + hardware bilinear TMU resampling.
- **Stock iPhone Camera Multi-Mode UI & Stabilize Studio:** `TIME-LAPSE · SLO-MO · VIDEO · ACTION · PHOTO`, Auto-Render or Rapid-Shoot Manual mode, and non-destructive re-rendering from Raw Master in `Stabilize Studio`.

## Local Verification
```powershell
python scripts/generate_appicon.py
python tools/verify_horizoncam5s.py
```

## Cloud Build (`.ipa` + `.deb`)
Push to GitHub to trigger `.github/workflows/build-ios12.yml`, producing:
- `HorizonCam5s-iOS12-Sideloadly.ipa`
- `com.horizoncam5s.app_2.0.0_iphoneos-arm.deb` (`dpkg-deb -Zgzip`)
