# HorizonCam5s (v3.0.0 Super-Edition)

Zero-stutter hardware capture + **Post-Shoot Cinema L1 Gyro Stabilization**, **Closed-Loop Visual-Inertial Calibration**, **360° Horizon Lock**, **8MP Anti-Shake Leveled Photo/Square**, and **Virtual-Gyro Photos Importer** for **iPhone 5s (`arm64`, Apple A7, 1GB RAM, iOS 12.0–12.5.8)**.

## Architecture Highlights
- **Zero-Lag Direct Hardware Capture:** Live preview runs on native `AVCaptureVideoPreviewLayer` with 60Hz `CADisplayLink` Artificial Horizon HUD, 3×3 Grid, Tap-to-Focus + Vertical Sun EV Slider, Adaptive ISO-Tiered Anti-Blur `activeMaxExposureDuration`, and `1x / 1.5x / 2x` framing zoom.
- **Capture-to-Render Dual Workflow:** Auto-render post-shoot Cinema stabilization on `STOP`, plus one-tap **`Để Render sau (Quay tiếp)`** deferring takes into a persistent background queue (`HCRenderQueueManager`) and re-opening the viewfinder in `< 0.1s`.
- **Cinema L1 Optimal Path & Closed-Loop Refiner (`CoreStabilizer` C++17):**
  - 6D VQF (Laidig & Seel 2023) + 4th-Order Magnus + Bidirectional Zero-Phase Inclination + Cornering Guard.
  - 7-step Closed-Loop Visual-Inertial `CalibrationRefiner` (linear clock drift $a + b\cdot t$, Huber-Deming 3-axis gyro scale/bias, RS readout & focal refinement).
  - `ConstrainedPathOptimizer` (7-diagonal Banded $LDL^T$ $O(N)$ IRLS + 40-iter Over-Relaxed ADMM) + $160\times90$ `TranslationalStabilizer2D` footstep bounce polish.
- **PowerVR G6430 Metal `iOS_GPUFamily1` Pipeline:** 64-slice Rolling-Shutter LUTs + 8×8 Clamped Lanczos-4 + 4:2:0 Chroma Siting + Sub-1Hz CAS + 3-Frame Gain-Matched Temporal Edge Fill.
- **8MP Anti-Shake Horizon-Leveled Photo & Square (`PHOTO` / `SQUARE`):** `< 140 ms` Gyro local-minimum shutter + 360°/±45° Metal Lanczos-4 & Brown-Conrady leveling on both Rear (`3264×2448` / `2448×2448`) and Front cameras.
- **Import & Stabilize Existing Photos Videos (`VirtualGyroEngine`):** 3-level Pyramidal LK + 80-iter 3-DOF RANSAC generates `.hcmeta` (`HCM1`) sidecars for any video in iOS Photos.
- **Slo-Mo 120fps + `0.25x` Stretch & 8s Static IMU Calibrator:** Hardware fast-readout `7.4 ms` capture with AAC audio + `Stabilize Studio` A/B toggle and batch queue runner.

## Local Verification
```powershell
python scripts/generate_appicon.py
python tools/verify_horizoncam5s.py
```

## Cloud Build (`.ipa` + `.deb`)
Push to GitHub to trigger `.github/workflows/build-ios12.yml`, producing:
- `HorizonCam5s-iOS12-Sideloadly.ipa`
- `com.horizoncam5s.app_3.0.0_iphoneos-arm.deb` (`dpkg-deb -Zgzip`)
