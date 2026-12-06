import MetalKit
import UIKit

final class HCCameraViewController: UIViewController {
    private let camera = HCCameraController()

    private let mtkView: MTKView = {
        let v = MTKView()
        v.translatesAutoresizingMaskIntoConstraints = false
        v.backgroundColor = .black
        v.framebufferOnly = true
        v.isPaused = true
        v.enableSetNeedsDisplay = false
        return v
    }()

    private let topBar = HCTopControlBar()
    private let quickDrawer = HCQuickDrawerView()
    private let modeDial = HCModeDialView()

    private let bottomDeck: UIView = {
        let v = UIView()
        v.translatesAutoresizingMaskIntoConstraints = false
        v.backgroundColor = UIColor(white: 0.0, alpha: 0.58)
        return v
    }()

    private let shutterOuterRing: UIView = {
        let v = UIView()
        v.translatesAutoresizingMaskIntoConstraints = false
        v.layer.cornerRadius = 33
        v.layer.borderWidth = 3.5
        v.layer.borderColor = UIColor.white.cgColor
        v.isUserInteractionEnabled = false
        return v
    }()

    private let shutterButton: UIButton = {
        let b = UIButton(type: .custom)
        b.translatesAutoresizingMaskIntoConstraints = false
        b.backgroundColor = UIColor(red: 0.96, green: 0.18, blue: 0.18, alpha: 1.0)
        b.layer.cornerRadius = 26
        return b
    }()

    private let thumbnailButton: UIButton = {
        let b = UIButton(type: .custom)
        b.translatesAutoresizingMaskIntoConstraints = false
        b.backgroundColor = UIColor(white: 0.15, alpha: 0.9)
        b.layer.cornerRadius = 6
        b.layer.borderWidth = 1.2
        b.layer.borderColor = UIColor(white: 1.0, alpha: 0.35).cgColor
        b.clipsToBounds = true
        b.imageView?.contentMode = .scaleAspectFill
        return b
    }()

    private let flipOrSnapButton: UIButton = {
        let b = UIButton(type: .custom)
        b.translatesAutoresizingMaskIntoConstraints = false
        b.backgroundColor = UIColor(white: 0.16, alpha: 0.85)
        b.layer.cornerRadius = 21
        b.setImage(HCVectorIcons.flipCameraIcon(), for: .normal)
        return b
    }()

    private let zoomBar = UIStackView()
    private var zoomButtons: [UIButton] = []

    private let horizonCrosshair: UIView = {
        let v = UIView()
        v.translatesAutoresizingMaskIntoConstraints = false
        v.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 0.85)
        v.isUserInteractionEnabled = false
        return v
    }()

    private let focusReticle: UIView = {
        let v = UIView(frame: CGRect(x: 0, y: 0, width: 64, height: 64))
        v.layer.borderColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0).cgColor
        v.layer.borderWidth = 1.6
        v.alpha = 0.0
        v.isUserInteractionEnabled = false
        return v
    }()

    private let aeAfLockBanner: UILabel = {
        let l = UILabel()
        l.translatesAutoresizingMaskIntoConstraints = false
        l.text = "AE/AF LOCK"
        l.font = UIFont.systemFont(ofSize: 10, weight: .heavy)
        l.textColor = .black
        l.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 0.95)
        l.textAlignment = .center
        l.layer.cornerRadius = 4
        l.clipsToBounds = true
        l.isHidden = true
        return l
    }()

    private let telemetryPill: UILabel = {
        let l = UILabel()
        l.translatesAutoresizingMaskIntoConstraints = false
        l.font = UIFont.monospacedDigitSystemFont(ofSize: 9.5, weight: .semibold)
        l.textColor = UIColor(white: 0.92, alpha: 0.9)
        l.backgroundColor = UIColor(white: 0.0, alpha: 0.50)
        l.textAlignment = .center
        l.layer.cornerRadius = 8
        l.clipsToBounds = true
        l.text = "VQF 360° · 4:3 · 1.0x"
        return l
    }()

    private var isDrawerExpanded = false
    private var isLevelVisible = true
    private var latestTake: HCRecordedTake?
    private var isRecordingUI = false

    override var supportedInterfaceOrientations: UIInterfaceOrientationMask { .portrait }
    override var prefersStatusBarHidden: Bool { true }

    override func viewDidLoad() {
        super.viewDidLoad()
        view.backgroundColor = .black
        mtkView.device = camera.stabilizerBridge.metalDevice
        camera.previewView = mtkView
        camera.delegate = self

        setupLayout()
        setupGestures()
    }

    override func viewWillAppear(_ animated: Bool) {
        super.viewWillAppear(animated)
        HCPhotosManager.requestAuthorizationIfNeeded { _ in }
        camera.start()
    }

    override func viewWillDisappear(_ animated: Bool) {
        super.viewWillDisappear(animated)
        if !isRecordingUI {
            camera.stop()
        }
    }

    private func setupLayout() {
        topBar.translatesAutoresizingMaskIntoConstraints = false
        topBar.delegate = self
        quickDrawer.translatesAutoresizingMaskIntoConstraints = false
        quickDrawer.delegate = self
        quickDrawer.isHidden = true
        modeDial.translatesAutoresizingMaskIntoConstraints = false
        modeDial.delegate = self

        view.addSubview(mtkView)
        view.addSubview(horizonCrosshair)
        view.addSubview(focusReticle)
        view.addSubview(topBar)
        view.addSubview(quickDrawer)
        view.addSubview(aeAfLockBanner)
        view.addSubview(telemetryPill)
        view.addSubview(bottomDeck)

        setupZoomBar()
        view.addSubview(zoomBar)

        bottomDeck.addSubview(modeDial)
        bottomDeck.addSubview(shutterOuterRing)
        bottomDeck.addSubview(shutterButton)
        bottomDeck.addSubview(thumbnailButton)
        bottomDeck.addSubview(flipOrSnapButton)

        shutterButton.addTarget(self, action: #selector(handleShutterTap), for: .touchUpInside)
        thumbnailButton.addTarget(self, action: #selector(handleThumbnailTap), for: .touchUpInside)
        flipOrSnapButton.addTarget(self, action: #selector(handleFlipOrSnapTap), for: .touchUpInside)

        let guide = view.safeAreaLayoutGuide
        NSLayoutConstraint.activate([
            mtkView.topAnchor.constraint(equalTo: view.topAnchor),
            mtkView.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            mtkView.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            mtkView.bottomAnchor.constraint(equalTo: view.bottomAnchor),

            topBar.topAnchor.constraint(equalTo: guide.topAnchor),
            topBar.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            topBar.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            topBar.heightAnchor.constraint(equalToConstant: 44),

            quickDrawer.topAnchor.constraint(equalTo: topBar.bottomAnchor, constant: 6),
            quickDrawer.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 8),
            quickDrawer.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -8),
            quickDrawer.heightAnchor.constraint(equalToConstant: 70),

            aeAfLockBanner.topAnchor.constraint(equalTo: topBar.bottomAnchor, constant: 8),
            aeAfLockBanner.centerXAnchor.constraint(equalTo: view.centerXAnchor),
            aeAfLockBanner.widthAnchor.constraint(equalToConstant: 88),
            aeAfLockBanner.heightAnchor.constraint(equalToConstant: 20),

            horizonCrosshair.centerXAnchor.constraint(equalTo: mtkView.centerXAnchor),
            horizonCrosshair.centerYAnchor.constraint(equalTo: mtkView.centerYAnchor),
            horizonCrosshair.widthAnchor.constraint(equalToConstant: 56),
            horizonCrosshair.heightAnchor.constraint(equalToConstant: 1.5),

            telemetryPill.bottomAnchor.constraint(equalTo: zoomBar.topAnchor, constant: -6),
            telemetryPill.centerXAnchor.constraint(equalTo: view.centerXAnchor),
            telemetryPill.heightAnchor.constraint(equalToConstant: 18),
            telemetryPill.widthAnchor.constraint(greaterThanOrEqualToConstant: 168),

            zoomBar.bottomAnchor.constraint(equalTo: bottomDeck.topAnchor, constant: -8),
            zoomBar.centerXAnchor.constraint(equalTo: view.centerXAnchor),
            zoomBar.heightAnchor.constraint(equalToConstant: 28),

            bottomDeck.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            bottomDeck.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            bottomDeck.bottomAnchor.constraint(equalTo: view.bottomAnchor),
            bottomDeck.topAnchor.constraint(equalTo: guide.bottomAnchor, constant: -112),

            modeDial.topAnchor.constraint(equalTo: bottomDeck.topAnchor, constant: 6),
            modeDial.leadingAnchor.constraint(equalTo: bottomDeck.leadingAnchor),
            modeDial.trailingAnchor.constraint(equalTo: bottomDeck.trailingAnchor),
            modeDial.heightAnchor.constraint(equalToConstant: 24),

            shutterOuterRing.centerXAnchor.constraint(equalTo: bottomDeck.centerXAnchor),
            shutterOuterRing.topAnchor.constraint(equalTo: modeDial.bottomAnchor, constant: 6),
            shutterOuterRing.widthAnchor.constraint(equalToConstant: 66),
            shutterOuterRing.heightAnchor.constraint(equalToConstant: 66),

            shutterButton.centerXAnchor.constraint(equalTo: shutterOuterRing.centerXAnchor),
            shutterButton.centerYAnchor.constraint(equalTo: shutterOuterRing.centerYAnchor),
            shutterButton.widthAnchor.constraint(equalToConstant: 52),
            shutterButton.heightAnchor.constraint(equalToConstant: 52),

            thumbnailButton.leadingAnchor.constraint(equalTo: bottomDeck.leadingAnchor, constant: 20),
            thumbnailButton.centerYAnchor.constraint(equalTo: shutterOuterRing.centerYAnchor),
            thumbnailButton.widthAnchor.constraint(equalToConstant: 44),
            thumbnailButton.heightAnchor.constraint(equalToConstant: 44),

            flipOrSnapButton.trailingAnchor.constraint(equalTo: bottomDeck.trailingAnchor, constant: -20),
            flipOrSnapButton.centerYAnchor.constraint(equalTo: shutterOuterRing.centerYAnchor),
            flipOrSnapButton.widthAnchor.constraint(equalToConstant: 42),
            flipOrSnapButton.heightAnchor.constraint(equalToConstant: 42)
        ])
    }

    private func setupZoomBar() {
        zoomBar.translatesAutoresizingMaskIntoConstraints = false
        zoomBar.axis = .horizontal
        zoomBar.spacing = 8
        let levels: [(String, Double)] = [("1x", 1.0), ("1.5x", 1.5), ("2x", 2.0)]
        for (idx, item) in levels.enumerated() {
            let b = UIButton(type: .system)
            b.tag = idx
            b.setTitle(item.0, for: .normal)
            b.titleLabel?.font = UIFont.monospacedDigitSystemFont(ofSize: 11, weight: .bold)
            b.backgroundColor = UIColor(white: 0.08, alpha: 0.72)
            b.layer.cornerRadius = 13
            b.contentEdgeInsets = UIEdgeInsets(top: 4, left: 9, bottom: 4, right: 9)
            b.addTarget(self, action: #selector(handleZoomTap(_:)), for: .touchUpInside)
            zoomBar.addArrangedSubview(b)
            zoomButtons.append(b)
        }
        updateZoomPills(selectedIdx: 0)
    }

    private func updateZoomPills(selectedIdx: Int) {
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        for (i, b) in zoomButtons.enumerated() {
            b.setTitleColor(i == selectedIdx ? yellow : .white, for: .normal)
        }
    }

    private func setupGestures() {
        let tap = UITapGestureRecognizer(target: self, action: #selector(handleViewfinderTap(_:)))
        mtkView.addGestureRecognizer(tap)

        let lp = UILongPressGestureRecognizer(target: self, action: #selector(handleViewfinderLongPress(_:)))
        lp.minimumPressDuration = 0.45
        mtkView.addGestureRecognizer(lp)

        let swipeLeft = UISwipeGestureRecognizer(target: self, action: #selector(handleSwipeLeft))
        swipeLeft.direction = .left
        mtkView.addGestureRecognizer(swipeLeft)

        let swipeRight = UISwipeGestureRecognizer(target: self, action: #selector(handleSwipeRight))
        swipeRight.direction = .right
        mtkView.addGestureRecognizer(swipeRight)
    }

    @objc private func handleShutterTap() {
        camera.toggleRecordOrCapturePhoto()
    }

    @objc private func handleThumbnailTap() {
        guard let take = latestTake else { return }
        let pvc = HCPreviewPlayerViewController(take: take, horizonMode: camera.currentHorizonMode)
        let nav = UINavigationController(rootViewController: pvc)
        present(nav, animated: true, completion: nil)
    }

    @objc private func handleFlipOrSnapTap() {
        if isRecordingUI {
            camera.captureCurrentStillPhoto()
        } else {
            camera.flipCamera()
        }
    }

    @objc private func handleZoomTap(_ sender: UIButton) {
        let factors = [1.0, 1.5, 2.0]
        let f = factors[min(factors.count - 1, max(0, sender.tag))]
        updateZoomPills(selectedIdx: sender.tag)
        camera.setUserZoom(f)
    }

    @objc private func handleViewfinderTap(_ gr: UITapGestureRecognizer) {
        let pt = gr.location(in: mtkView)
        showFocusReticle(at: pt, locked: false)
        let norm = CGPoint(x: pt.x / max(1, mtkView.bounds.width), y: pt.y / max(1, mtkView.bounds.height))
        camera.focusAndExpose(atNormalizedPoint: norm, lockAeAf: false)
    }

    @objc private func handleViewfinderLongPress(_ gr: UILongPressGestureRecognizer) {
        guard gr.state == .began else { return }
        let pt = gr.location(in: mtkView)
        showFocusReticle(at: pt, locked: true)
        let norm = CGPoint(x: pt.x / max(1, mtkView.bounds.width), y: pt.y / max(1, mtkView.bounds.height))
        camera.focusAndExpose(atNormalizedPoint: norm, lockAeAf: true)
    }

    @objc private func handleSwipeLeft() {
        if !isRecordingUI { modeDial.stepMode(delta: 1) }
    }

    @objc private func handleSwipeRight() {
        if !isRecordingUI { modeDial.stepMode(delta: -1) }
    }

    private func showFocusReticle(at point: CGPoint, locked: Bool) {
        aeAfLockBanner.isHidden = !locked
        focusReticle.center = point
        focusReticle.transform = CGAffineTransform(scaleX: 1.35, y: 1.35)
        focusReticle.alpha = 1.0
        UIView.animate(withDuration: 0.22, animations: {
            self.focusReticle.transform = .identity
        }) { _ in
            if !locked {
                UIView.animate(withDuration: 0.35, delay: 1.0, options: [], animations: {
                    self.focusReticle.alpha = 0.25
                }, completion: nil)
            }
        }
    }

    private func updateShutterAppearance(isRecording: Bool) {
        isRecordingUI = isRecording
        UIView.animate(withDuration: 0.18) {
            if self.camera.currentMode == .photo {
                self.shutterButton.backgroundColor = .white
                self.shutterButton.transform = .identity
                self.shutterButton.layer.cornerRadius = 26
            } else if isRecording {
                self.shutterButton.backgroundColor = UIColor(red: 0.96, green: 0.18, blue: 0.18, alpha: 1.0)
                self.shutterButton.transform = CGAffineTransform(scaleX: 0.54, y: 0.54)
                self.shutterButton.layer.cornerRadius = 10
            } else {
                self.shutterButton.backgroundColor = UIColor(red: 0.96, green: 0.18, blue: 0.18, alpha: 1.0)
                self.shutterButton.transform = .identity
                self.shutterButton.layer.cornerRadius = 26
            }
        }
        if isRecording {
            flipOrSnapButton.setImage(nil, for: .normal)
            flipOrSnapButton.backgroundColor = .white
        } else {
            flipOrSnapButton.setImage(HCVectorIcons.flipCameraIcon(), for: .normal)
            flipOrSnapButton.backgroundColor = UIColor(white: 0.16, alpha: 0.85)
        }
    }
}

extension HCCameraViewController: HCTopControlBarDelegate, HCQuickDrawerDelegate, HCModeDialDelegate, HCCameraControllerDelegate {
    func topBarDidTapTorch() {
        topBar.updateTorch(active: camera.toggleTorch())
    }

    func topBarDidTapHorizonLock() {
        let mode = camera.cycleHorizonMode()
        topBar.updateHorizonMode(mode)
    }

    func topBarDidTapFormat() {
        let opt = camera.cycleVideoFormatOption()
        topBar.updateFormatOption(opt, openGateActive: camera.openGateActive)
    }

    func topBarDidTapDrawerToggle() {
        isDrawerExpanded.toggle()
        quickDrawer.isHidden = !isDrawerExpanded
        topBar.updateDrawerExpanded(isDrawerExpanded)
    }

    func drawerDidSelectPreset(_ preset: HCActionPreset) {
        camera.setActionPreset(preset)
    }

    func drawerDidSelectShutterCap(_ cap: HCShutterCapOption) {
        camera.setShutterCap(cap)
    }

    func drawerDidToggleGrid(_ enabled: Bool) {
        isLevelVisible = enabled
        horizonCrosshair.isHidden = !enabled
    }

    func drawerDidToggleUltraSidecar(_ enabled: Bool) {
        camera.setSaveUltraSidecar(enabled)
    }

    func modeDialDidSelectMode(_ mode: HCCameraMode) {
        camera.setCameraMode(mode)
        topBar.updateHorizonMode(camera.currentHorizonMode)
        topBar.updateFormatOption(camera.currentFormatOption, openGateActive: camera.openGateActive)
        updateShutterAppearance(isRecording: false)
    }

    func cameraControllerDidUpdateTelemetry(
        iso: Float,
        exposureDenom: Int,
        horizonRollDeg: Double,
        zoomUsed: Double,
        ramMB: Double,
        isRecording: Bool,
        recordingDurationSec: Double,
        openGateActive: Bool,
        screenQuadrantDeg: Int32
    ) {
        if isRecording != isRecordingUI {
            updateShutterAppearance(isRecording: isRecording)
        }
        topBar.updateRecording(isRecording: isRecording, durationSec: recordingDurationSec)
        topBar.updateFormatOption(camera.currentFormatOption, openGateActive: openGateActive)

        let angle: CGFloat
        switch screenQuadrantDeg {
        case 90: angle = .pi / 2.0
        case 270: angle = -.pi / 2.0
        case 180: angle = .pi
        default: angle = 0.0
        }
        let iconTransform = CGAffineTransform(rotationAngle: angle)
        UIView.animate(withDuration: 0.25) {
            self.topBar.applyIconRotation(iconTransform)
            self.flipOrSnapButton.transform = iconTransform
            self.thumbnailButton.transform = iconTransform
        }

        let ogTag = openGateActive ? "4:3" : "16:9"
        telemetryPill.text = String(format: "ISO %.0f · 1/%d · %@ · %.2fx · %.0fMB", iso, exposureDenom, ogTag, zoomUsed, ramMB)

        if isLevelVisible {
            let levelColor = abs(horizonRollDeg) < 0.8
                ? UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 0.95)
                : UIColor(white: 1.0, alpha: 0.65)
            horizonCrosshair.backgroundColor = levelColor
        }
    }

    func cameraControllerDidFinishTake(_ take: HCRecordedTake?, savedToPhotos: Bool) {
        updateShutterAppearance(isRecording: false)
        topBar.updateRecording(isRecording: false, durationSec: 0.0)
        if let t = take {
            latestTake = t
            if let img = t.thumbnail {
                thumbnailButton.setImage(img, for: .normal)
            }
            telemetryPill.text = savedToPhotos ? "Saved to Photos" : "Saved Locally"
        }
    }

    func cameraControllerDidCapturePhoto(_ image: UIImage?, savedToPhotos: Bool) {
        if let img = image {
            thumbnailButton.setImage(img, for: .normal)
            telemetryPill.text = savedToPhotos ? "Photo Saved to Photos" : "Photo Error"
        }
    }
}
