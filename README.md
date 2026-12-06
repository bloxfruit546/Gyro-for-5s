# HorizonCam5s (v1.0.0)

Real-time **6D VQF Gyro Stabilization** + **360° Horizon Lock** Camera App for **iPhone 5s (`arm64`, Apple A7, 1GB RAM, iOS 12.0–12.5.8)**.

## Architecture Highlights
- **6D VQF (Laidig & Seel 2023) + 4th-Order Magnus Integration:** Decouples strapdown gyro integration from almost-inertial gravity estimation with automatic stationary bias tracking and centrifugal cornering rejection.
- **400 ms Lookahead $\mathrm{SO}(3)$ Velocity-Damped Solver + $C^\infty$ Boundary Control:** Eliminates boundary acceleration discontinuities (`accelDiscontinuityCount = 0` on `02_running` vs `124` in `GyroStabilizer5s` v1.6.0) with predictive AutoBoost Zoom.
- **4:3 Open-Gate Sensor Capture:** Unlocks `+33%` vertical sensor headroom in `ACTION` mode for full 360° Horizon Lock at 1080p30.
- **PowerVR G6430 Metal `33×65` Mesh + 5-Tap Hardware B-Spline & CAS:** Solves 64-row rolling shutter and Brown-Conrady distortion on CPU (`< 0.08 ms`) and renders via hardware bilinear TMU taps (`~2.0 ms/frame`).
- **Stock iPhone Camera Multi-Mode UI:** `TIME-LAPSE · SLO-MO · VIDEO · ACTION · PHOTO`, direct save to `Photos`, Still Snap while Recording, and optional `.hcmeta` Ultra Re-Stabilize.

## Local Verification
```powershell
python scripts/generate_appicon.py
python tools/verify_horizoncam5s.py
```

## Cloud Build (`.ipa` + `.deb`)
Push to GitHub to trigger `.github/workflows/build-ios12-release.yml`, producing:
- `HorizonCam5s-iOS12-Sideloadly.ipa`
- `com.horizoncam5s.app_1.0.0_iphoneos-arm.deb` (`dpkg-deb -Zgzip`)
