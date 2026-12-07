import AVFoundation
import UIKit

private final class HCCameraPreviewView: UIView {
    override class var layerClass: AnyClass {
        return AVCaptureVideoPreviewLayer.self
    }

    var previewLayer: AVCaptureVideoPreviewLayer {
        return layer as! AVCaptureVideoPreviewLayer
    }
}

private final class HCHorizonGuideOverlayView: UIView {
    private let frameGuideLayer = CAShapeLayer()
    private let gridLayer = CAShapeLayer()
    private let horizonBarLayer = CAShapeLayer()
    private let centerReticleLayer = CAShapeLayer()
    var showRuleOfThirdsGrid = true {
        didSet { gridLayer.isHidden = !showRuleOfThirdsGrid }
    }

    override init(frame: CGRect) {
        super.init(frame: frame)
        isUserInteractionEnabled = false
        backgroundColor = .clear

        gridLayer.fillColor = UIColor.clear.cgColor
        gridLayer.strokeColor = UIColor(white: 1.0, alpha: 0.18).cgColor
        gridLayer.lineWidth = 0.75
        layer.addSublayer(gridLayer)

        frameGuideLayer.fillColor = UIColor.clear.cgColor
        frameGuideLayer.strokeColor = UIColor(white: 1.0, alpha: 0.36).cgColor
        frameGuideLayer.lineWidth = 1.2
        frameGuideLayer.lineDashPattern = [5, 4]
        layer.addSublayer(frameGuideLayer)

        horizonBarLayer.fillColor = UIColor.clear.cgColor
        horizonBarLayer.strokeColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 0.92).cgColor
        horizonBarLayer.lineWidth = 2.0
        horizonBarLayer.lineCap = .round
        layer.addSublayer(horizonBarLayer)

        centerReticleLayer.fillColor = UIColor.clear.cgColor
        centerReticleLayer.strokeColor = UIColor(white: 1.0, alpha: 0.65).cgColor
        centerReticleLayer.lineWidth = 1.4
        layer.addSublayer(centerReticleLayer)
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    override func layoutSubviews() {
        super.layoutSubviews()
        let cx = bounds.midX
        let cy = bounds.midY

        let gp = UIBezierPath()
        for f in [CGFloat(1.0 / 3.0), CGFloat(2.0 / 3.0)] {
            gp.move(to: CGPoint(x: bounds.width * f, y: 0))
            gp.addLine(to: CGPoint(x: bounds.width * f, y: bounds.height))
            gp.move(to: CGPoint(x: 0, y: bounds.height * f))
            gp.addLine(to: CGPoint(x: bounds.width, y: bounds.height * f))
        }
        gridLayer.path = gp.cgPath

        let safeW = bounds.width * 0.72
        let safeH = bounds.height * 0.62
        frameGuideLayer.bounds = CGRect(x: -safeW * 0.5, y: -safeH * 0.5, width: safeW, height: safeH)
        frameGuideLayer.position = CGPoint(x: cx, y: cy)
        frameGuideLayer.path = UIBezierPath(roundedRect: frameGuideLayer.bounds, cornerRadius: 8).cgPath

        horizonBarLayer.bounds = CGRect(x: -54, y: -12, width: 108, height: 24)
        horizonBarLayer.position = CGPoint(x: cx, y: cy)
        let hp = UIBezierPath()
        hp.move(to: CGPoint(x: -48, y: 0))
        hp.addLine(to: CGPoint(x: -14, y: 0))
        hp.move(to: CGPoint(x: 14, y: 0))
        hp.addLine(to: CGPoint(x: 48, y: 0))
        horizonBarLayer.path = hp.cgPath

        centerReticleLayer.bounds = CGRect(x: -10, y: -10, width: 20, height: 20)
        centerReticleLayer.position = CGPoint(x: cx, y: cy)
        let cp = UIBezierPath()
        cp.move(to: CGPoint(x: -8, y: 0))
        cp.addLine(to: CGPoint(x: 8, y: 0))
        cp.move(to: CGPoint(x: 0, y: -5))
        cp.addLine(to: CGPoint(x: 0, y: 5))
        centerReticleLayer.path = cp.cgPath
    }

    func update(rollDeg: Double, horizonMode: HCHorizonLockModeObjC) {
        let active = (horizonMode != .off)
        horizonBarLayer.isHidden = !active
        frameGuideLayer.isHidden = !active
        guard active else { return }

        let rad = CGFloat(-rollDeg * Double.pi / 180.0)
        CATransaction.begin()
        CATransaction.setDisableActions(true)
        let rot = CGAffineTransform(rotationAngle: rad)
        horizonBarLayer.setAffineTransform(rot)
        frameGuideLayer.setAffineTransform(rot)
        let isLevel = abs(rollDeg) < 1.2
        horizonBarLayer.strokeColor = isLevel
            ? UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 0.96).cgColor
            : UIColor(white: 1.0, alpha: 0.85).cgColor
        frameGuideLayer.strokeColor = isLevel
            ? UIColor(red: 0.30, green: 0.90, blue: 0.55, alpha: 0.55).cgColor
            : UIColor(white: 1.0, alpha: 0.32).cgColor
        CATransaction.commit()
    }
}

private final class HCPostRenderOverlayView: UIView {
    var onCancel: (() -> Void)?
    var onDeferToQueue: (() -> Void)?

    private let cardView: UIView = {
        let v = UIView()
        v.translatesAutoresizingMaskIntoConstraints = false
        v.backgroundColor = UIColor(white: 0.08, alpha: 0.94)
        v.layer.cornerRadius = 14
        v.layer.borderWidth = 1.0
        v.layer.borderColor = UIColor(white: 1.0, alpha: 0.16).cgColor
        return v
    }()

    private let titleLabel: UILabel = {
        let l = UILabel()
        l.translatesAutoresizingMaskIntoConstraints = false
        l.text = "RENDERING STABILIZATION"
        l.font = UIFont.systemFont(ofSize: 12, weight: .heavy)
        l.textColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        l.textAlignment = .center
        return l
    }()

    private let detailLabel: UILabel = {
        let l = UILabel()
        l.translatesAutoresizingMaskIntoConstraints = false
        l.text = "Preparing 6D VQF + 33x65 Metal Warp..."
        l.font = UIFont.monospacedDigitSystemFont(ofSize: 11, weight: .semibold)
        l.textColor = .white
        l.textAlignment = .center
        return l
    }()

    private let progressBar: UIProgressView = {
        let p = UIProgressView(progressViewStyle: .default)
        p.translatesAutoresizingMaskIntoConstraints = false
        p.progressTintColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        p.trackTintColor = UIColor(white: 1.0, alpha: 0.20)
        return p
    }()

    private let deferButton: UIButton = {
        let b = UIButton(type: .system)
        b.translatesAutoresizingMaskIntoConstraints = false
        b.setTitle("Để Render sau (Quay tiếp)", for: .normal)
        b.setTitleColor(.black, for: .normal)
        b.titleLabel?.font = UIFont.systemFont(ofSize: 12, weight: .heavy)
        b.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        b.layer.cornerRadius = 8
        return b
    }()

    private let cancelButton: UIButton = {
        let b = UIButton(type: .system)
        b.translatesAutoresizingMaskIntoConstraints = false
        b.setTitle("Hủy (Lưu bản gốc)", for: .normal)
        b.setTitleColor(.white, for: .normal)
        b.titleLabel?.font = UIFont.systemFont(ofSize: 11.5, weight: .bold)
        b.backgroundColor = UIColor(white: 0.22, alpha: 1.0)
        b.layer.cornerRadius = 8
        return b
    }()

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = UIColor(white: 0.0, alpha: 0.68)
        isHidden = true

        addSubview(cardView)
        cardView.addSubview(titleLabel)
        cardView.addSubview(detailLabel)
        cardView.addSubview(progressBar)
        cardView.addSubview(deferButton)
        cardView.addSubview(cancelButton)

        deferButton.addTarget(self, action: #selector(handleDefer), for: .touchUpInside)
        cancelButton.addTarget(self, action: #selector(handleCancel), for: .touchUpInside)

        NSLayoutConstraint.activate([
            cardView.centerXAnchor.constraint(equalTo: centerXAnchor),
            cardView.centerYAnchor.constraint(equalTo: centerYAnchor),
            cardView.widthAnchor.constraint(equalToConstant: 272),

            titleLabel.topAnchor.constraint(equalTo: cardView.topAnchor, constant: 16),
            titleLabel.leadingAnchor.constraint(equalTo: cardView.leadingAnchor, constant: 12),
            titleLabel.trailingAnchor.constraint(equalTo: cardView.trailingAnchor, constant: -12),

            detailLabel.topAnchor.constraint(equalTo: titleLabel.bottomAnchor, constant: 8),
            detailLabel.leadingAnchor.constraint(equalTo: cardView.leadingAnchor, constant: 12),
            detailLabel.trailingAnchor.constraint(equalTo: cardView.trailingAnchor, constant: -12),

            progressBar.topAnchor.constraint(equalTo: detailLabel.bottomAnchor, constant: 12),
            progressBar.leadingAnchor.constraint(equalTo: cardView.leadingAnchor, constant: 16),
            progressBar.trailingAnchor.constraint(equalTo: cardView.trailingAnchor, constant: -16),

            deferButton.topAnchor.constraint(equalTo: progressBar.bottomAnchor, constant: 14),
            deferButton.leadingAnchor.constraint(equalTo: cardView.leadingAnchor, constant: 20),
            deferButton.trailingAnchor.constraint(equalTo: cardView.trailingAnchor, constant: -20),
            deferButton.heightAnchor.constraint(equalToConstant: 36),

            cancelButton.topAnchor.constraint(equalTo: deferButton.bottomAnchor, constant: 8),
            cancelButton.leadingAnchor.constraint(equalTo: cardView.leadingAnchor, constant: 20),
            cancelButton.trailingAnchor.constraint(equalTo: cardView.trailingAnchor, constant: -20),
            cancelButton.heightAnchor.constraint(equalToConstant: 32),
            cancelButton.bottomAnchor.constraint(equalTo: cardView.bottomAnchor, constant: -14)
        ])
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    func showStart(durationSec: Double) {
        progressBar.progress = 0.0
        detailLabel.text = String(format: "Solving full-clip (%.1fs)...", durationSec)
        isHidden = false
    }

    func update(progress: Double, doneFrames: Int, totalFrames: Int) {
        progressBar.progress = Float(progress)
        detailLabel.text = String(format: "%d%%  (%d / %d frames)", Int(progress * 100.0), doneFrames, totalFrames)
    }

    func hideOverlay() {
        isHidden = true
    }

    @objc private func handleDefer() {
        detailLabel.text = "Đang đẩy vào Hàng đợi..."
        onDeferToQueue?()
    }

    @objc private func handleCancel() {
        detailLabel.text = "Cancelling & saving raw..."
        onCancel?()
    }
}

final class HCCameraViewController: UIViewController {
    private let camera = HCCameraController()

    private let previewView: HCCameraPreviewView = {
        let v = HCCameraPreviewView()
        v.translatesAutoresizingMaskIntoConstraints = false
        v.backgroundColor = .black
        return v
    }()

    private let horizonGuide = HCHorizonGuideOverlayView()
    private let postRenderOverlay = HCPostRenderOverlayView()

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

    private let focusReticle: UIView = {
        let v = UIView(frame: CGRect(x: 0, y: 0, width: 64, height: 64))
        v.layer.borderColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0).cgColor
        v.layer.borderWidth = 1.6
        v.alpha = 0.0
        v.isUserInteractionEnabled = false
        return v
    }()

    private let evSlider: UISlider = {
        let s = UISlider()
        s.minimumValue = -2.0
        s.maximumValue = 2.0
        s.value = 0.0
        s.minimumTrackTintColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        s.maximumTrackTintColor = UIColor(white: 1.0, alpha: 0.35)
        s.transform = CGAffineTransform(rotationAngle: -.pi / 2.0)
        s.frame = CGRect(x: 0, y: 0, width: 26, height: 104)
        s.alpha = 0.0
        return s
    }()

    private let queueBadgeLabel: UILabel = {
        let l = UILabel()
        l.translatesAutoresizingMaskIntoConstraints = false
        l.font = UIFont.monospacedDigitSystemFont(ofSize: 10, weight: .heavy)
        l.textColor = .black
        l.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        l.textAlignment = .center
        l.layer.cornerRadius = 9
        l.clipsToBounds = true
        l.isHidden = true
        return l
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
        l.text = "200Hz VQF · Post-Render · 1.0x"
        return l
    }()

    private var isDrawerExpanded = false
    private var isLevelVisible = true
    private var latestTake: HCRecordedTake?
    private var latestPhotoPreview: UIImage?
    private var isRecordingUI = false
    private var displayLink: CADisplayLink?

    override var supportedInterfaceOrientations: UIInterfaceOrientationMask { .portrait }
    override var prefersStatusBarHidden: Bool { true }

    override func viewDidLoad() {
        super.viewDidLoad()
        view.backgroundColor = .black

        previewView.previewLayer.session = camera.session
        previewView.previewLayer.videoGravity = .resizeAspectFill
        if let conn = previewView.previewLayer.connection, conn.isVideoOrientationSupported {
            conn.videoOrientation = .portrait
        }

        camera.delegate = self
        postRenderOverlay.onDeferToQueue = { [weak self] in
            self?.camera.deferActivePostRenderToQueue()
        }
        postRenderOverlay.onCancel = { [weak self] in
            self?.camera.cancelActivePostRender()
        }

        latestTake = HCLookaheadRecorder.loadPersistedTakes().first
        if let img = latestTake?.thumbnail {
            thumbnailButton.setImage(img, for: .normal)
        }
        updateQueueBadge(HCRenderQueueManager.shared.pendingCount)

        setupLayout()
        setupGestures()
    }

    override func viewWillAppear(_ animated: Bool) {
        super.viewWillAppear(animated)
        HCPhotosManager.requestAuthorizationIfNeeded { _ in }
        camera.start()
        startHudDisplayLink()
        updateQueueBadge(HCRenderQueueManager.shared.pendingCount)
    }

    override func viewWillDisappear(_ animated: Bool) {
        super.viewWillDisappear(animated)
        stopHudDisplayLink()
        if !isRecordingUI {
            camera.stop()
        }
    }

    private func startHudDisplayLink() {
        stopHudDisplayLink()
        let dl = CADisplayLink(target: self, selector: #selector(handleDisplayLinkTick))
        dl.preferredFramesPerSecond = 60
        dl.add(to: .main, forMode: .common)
        displayLink = dl
    }

    private func stopHudDisplayLink() {
        displayLink?.invalidate()
        displayLink = nil
    }

    @objc private func handleDisplayLinkTick() {
        guard isLevelVisible else { return }
        let hostNow = CMTimeGetSeconds(CMClockGetTime(CMClockGetHostTimeClock()))
        camera.stabilizerBridge.refreshTelemetry(forTimestamp: hostNow)
        horizonGuide.update(rollDeg: camera.stabilizerBridge.currentViewfinderRollDeg, horizonMode: camera.currentHorizonMode)
    }

    private func updateQueueBadge(_ count: Int) {
        queueBadgeLabel.isHidden = (count <= 0)
        if count > 0 {
            queueBadgeLabel.text = "\(count)"
        }
    }

    private func setupLayout() {
        horizonGuide.translatesAutoresizingMaskIntoConstraints = false
        postRenderOverlay.translatesAutoresizingMaskIntoConstraints = false
        topBar.translatesAutoresizingMaskIntoConstraints = false
        topBar.delegate = self
        quickDrawer.translatesAutoresizingMaskIntoConstraints = false
        quickDrawer.delegate = self
        quickDrawer.isHidden = true
        modeDial.translatesAutoresizingMaskIntoConstraints = false
        modeDial.delegate = self

        view.addSubview(previewView)
        view.addSubview(horizonGuide)
        view.addSubview(focusReticle)
        evSlider.addTarget(self, action: #selector(handleEvChanged), for: .valueChanged)
        view.addSubview(evSlider)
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
        bottomDeck.addSubview(queueBadgeLabel)
        bottomDeck.addSubview(flipOrSnapButton)
        view.addSubview(postRenderOverlay)

        shutterButton.addTarget(self, action: #selector(handleShutterTap), for: .touchUpInside)
        thumbnailButton.addTarget(self, action: #selector(handleThumbnailTap), for: .touchUpInside)
        flipOrSnapButton.addTarget(self, action: #selector(handleFlipOrSnapTap), for: .touchUpInside)

        let guide = view.safeAreaLayoutGuide
        NSLayoutConstraint.activate([
            previewView.topAnchor.constraint(equalTo: view.topAnchor),
            previewView.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            previewView.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            previewView.bottomAnchor.constraint(equalTo: view.bottomAnchor),

            horizonGuide.topAnchor.constraint(equalTo: topBar.bottomAnchor),
            horizonGuide.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            horizonGuide.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            horizonGuide.bottomAnchor.constraint(equalTo: bottomDeck.topAnchor),

            postRenderOverlay.topAnchor.constraint(equalTo: view.topAnchor),
            postRenderOverlay.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            postRenderOverlay.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            postRenderOverlay.bottomAnchor.constraint(equalTo: view.bottomAnchor),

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

            telemetryPill.bottomAnchor.constraint(equalTo: zoomBar.topAnchor, constant: -6),
            telemetryPill.centerXAnchor.constraint(equalTo: view.centerXAnchor),
            telemetryPill.heightAnchor.constraint(equalToConstant: 18),
            telemetryPill.widthAnchor.constraint(greaterThanOrEqualToConstant: 182),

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

            queueBadgeLabel.topAnchor.constraint(equalTo: thumbnailButton.topAnchor, constant: -5),
            queueBadgeLabel.trailingAnchor.constraint(equalTo: thumbnailButton.trailingAnchor, constant: 5),
            queueBadgeLabel.widthAnchor.constraint(greaterThanOrEqualToConstant: 18),
            queueBadgeLabel.heightAnchor.constraint(equalToConstant: 18),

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
        previewView.addGestureRecognizer(tap)

        let lp = UILongPressGestureRecognizer(target: self, action: #selector(handleViewfinderLongPress(_:)))
        lp.minimumPressDuration = 0.45
        previewView.addGestureRecognizer(lp)

        let swipeLeft = UISwipeGestureRecognizer(target: self, action: #selector(handleSwipeLeft))
        swipeLeft.direction = .left
        previewView.addGestureRecognizer(swipeLeft)

        let swipeRight = UISwipeGestureRecognizer(target: self, action: #selector(handleSwipeRight))
        swipeRight.direction = .right
        previewView.addGestureRecognizer(swipeRight)
    }

    @objc private func handleShutterTap() {
        camera.toggleRecordOrCapturePhoto()
    }

    @objc private func handleThumbnailTap() {
        let pvc = HCPreviewPlayerViewController(
            take: latestTake,
            photoPreview: (camera.currentMode.isPhotoLike ? latestPhotoPreview : nil),
            horizonMode: camera.currentHorizonMode,
            preset: camera.currentPreset
        )
        let nav = UINavigationController(rootViewController: pvc)
        present(nav, animated: true, completion: nil)
    }

    @objc private func handleEvChanged() {
        camera.setExposureTargetBias(evSlider.value)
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
        let pt = gr.location(in: previewView)
        showFocusReticle(at: pt, locked: false)
        let norm = previewView.previewLayer.captureDevicePointConverted(fromLayerPoint: pt)
        camera.focusAndExpose(atNormalizedPoint: norm, lockAeAf: false)
    }

    @objc private func handleViewfinderLongPress(_ gr: UILongPressGestureRecognizer) {
        guard gr.state == .began else { return }
        let pt = gr.location(in: previewView)
        showFocusReticle(at: pt, locked: true)
        let norm = previewView.previewLayer.captureDevicePointConverted(fromLayerPoint: pt)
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
        evSlider.center = CGPoint(x: min(view.bounds.width - 22, point.x + 48), y: point.y)
        focusReticle.transform = CGAffineTransform(scaleX: 1.35, y: 1.35)
        focusReticle.alpha = 1.0
        evSlider.alpha = 1.0
        UIView.animate(withDuration: 0.22, animations: {
            self.focusReticle.transform = .identity
        }) { _ in
            if !locked {
                UIView.animate(withDuration: 0.35, delay: 1.8, options: [.allowUserInteraction], animations: {
                    self.focusReticle.alpha = 0.25
                    self.evSlider.alpha = 0.15
                }, completion: nil)
            }
        }
    }

    private func updateShutterAppearance(isRecording: Bool) {
        isRecordingUI = isRecording
        UIView.animate(withDuration: 0.18) {
            if self.camera.currentMode.isPhotoLike {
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
        horizonGuide.isHidden = !enabled
        horizonGuide.showRuleOfThirdsGrid = quickDrawer.showsRuleOfThirdsGrid
    }

    func drawerDidToggleAutoRender(_ enabled: Bool) {
        camera.setAutoRenderAfterStop(enabled)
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
        viewfinderRollDeg: Double,
        uiRotationRad: Double,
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

        let iconTransform = CGAffineTransform(rotationAngle: CGFloat(uiRotationRad))
        UIView.animate(withDuration: 0.25) {
            self.topBar.applyIconRotation(iconTransform)
            self.flipOrSnapButton.transform = iconTransform
            self.thumbnailButton.transform = iconTransform
        }

        let ogTag = camera.currentMode.isPhotoLike ? "8MP" : (openGateActive ? "4:3" : "16:9")
        telemetryPill.text = String(format: "ISO %.0f · 1/%d · %@ · %.2fx · %.0fMB", iso, exposureDenom, ogTag, zoomUsed, ramMB)

        if isLevelVisible {
            horizonGuide.update(rollDeg: viewfinderRollDeg, horizonMode: camera.currentHorizonMode)
        }
    }

    func cameraControllerDidBeginPostRender(totalDurationSec: Double) {
        shutterButton.isEnabled = false
        modeDial.isUserInteractionEnabled = false
        postRenderOverlay.showStart(durationSec: totalDurationSec)
    }

    func cameraControllerDidUpdatePostRender(progress: Double, doneFrames: Int, totalFrames: Int) {
        postRenderOverlay.update(progress: progress, doneFrames: doneFrames, totalFrames: totalFrames)
    }

    func cameraControllerDidDeferTakeToQueue(_ take: HCRecordedTake) {
        shutterButton.isEnabled = true
        modeDial.isUserInteractionEnabled = true
        postRenderOverlay.hideOverlay()
        updateShutterAppearance(isRecording: false)
        topBar.updateRecording(isRecording: false, durationSec: 0.0)
        latestTake = take
        if let img = take.thumbnail {
            thumbnailButton.setImage(img, for: .normal)
        }
        updateQueueBadge(HCRenderQueueManager.shared.pendingCount)
        telemetryPill.text = "Đã thêm vào Hàng đợi (\(HCRenderQueueManager.shared.pendingCount)) · Sẵn sàng quay"
    }

    func cameraControllerDidFinishTake(_ take: HCRecordedTake?, savedToPhotos: Bool, avgZoom: Double, maxHorErrDeg: Double) {
        shutterButton.isEnabled = true
        modeDial.isUserInteractionEnabled = true
        postRenderOverlay.hideOverlay()
        updateShutterAppearance(isRecording: false)
        topBar.updateRecording(isRecording: false, durationSec: 0.0)
        if let t = take {
            latestTake = t
            if let img = t.thumbnail {
                thumbnailButton.setImage(img, for: .normal)
            }
            if t.stabilizedMovURL != nil {
                telemetryPill.text = String(format: "%@ · %.2fx · %.2f°", savedToPhotos ? "Stabilized & Saved" : "Stabilized", avgZoom, maxHorErrDeg)
            } else {
                telemetryPill.text = savedToPhotos ? "Raw Saved to Photos" : "Raw Saved Locally"
            }
        }
    }

    func cameraControllerDidCapturePhoto(_ image: UIImage?, savedToPhotos: Bool) {
        if let img = image {
            latestPhotoPreview = img
            thumbnailButton.setImage(img, for: .normal)
            telemetryPill.text = savedToPhotos ? "8MP Horizon-Locked Saved" : "8MP Captured"
        }
    }
}
