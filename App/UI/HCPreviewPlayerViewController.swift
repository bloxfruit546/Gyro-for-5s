import AVKit
import CoreMotion
import UIKit

final class HCPreviewPlayerViewController: UIViewController {
    private var takes: [HCRecordedTake] = []
    private var currentTake: HCRecordedTake?
    private var photoPreview: UIImage?
    private var selectedHorizonMode: HCHorizonLockModeObjC
    private var selectedPreset: HCActionPreset
    private let postProcessor = HCUltraPostProcessor()
    private let videoImporter = HCPhotosVideoImporter()
    private var playerVC: AVPlayerViewController?
    private var isRendering = false
    private var showingRaw = false
    private var playbackRateQuarter = false

    private let takeStripScroll = UIScrollView()
    private let takeStripStack = UIStackView()
    private let batchQueueButton = UIButton(type: .system)
    private let previewContainer = UIView()
    private let photoImageView = UIImageView()
    private let abToggleButton = UIButton(type: .system)
    private let slowPlayButton = UIButton(type: .system)

    private let controlsScroll = UIScrollView()
    private let horizonControl = UISegmentedControl(items: ["HL OFF", "HL ±45°", "HL 360°"])
    private let presetControl = UISegmentedControl(items: ["Daily", "Action", "Moto", "Cinema", "Gimbal", "Lock"])
    private let edgeControl = UISegmentedControl(items: ["Temporal 3F", "Mirror", "Black"])
    private let tiltSlider = UISlider()
    private let pitchSlider = UISlider()
    private let yawSlider = UISlider()
    private let rollSlider = UISlider()
    private let tiltLabel = UILabel()
    private let pitchLabel = UILabel()
    private let yawLabel = UILabel()
    private let rollLabel = UILabel()
    private let fixedCropSwitch = UISwitch()
    private let footstep2DSwitch = UISwitch()
    private let slomoQuarterSwitch = UISwitch()

    private let renderButton: UIButton = {
        let b = UIButton(type: .system)
        b.translatesAutoresizingMaskIntoConstraints = false
        b.setTitle("RENDER & LƯU PHOTOS", for: .normal)
        b.setTitleColor(.black, for: .normal)
        b.titleLabel?.font = UIFont.systemFont(ofSize: 13, weight: .heavy)
        b.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        b.layer.cornerRadius = 8
        return b
    }()

    private let statusLabel: UILabel = {
        let l = UILabel()
        l.translatesAutoresizingMaskIntoConstraints = false
        l.font = UIFont.monospacedDigitSystemFont(ofSize: 10.5, weight: .semibold)
        l.textColor = UIColor(white: 0.92, alpha: 1.0)
        l.textAlignment = .center
        l.numberOfLines = 1
        return l
    }()

    init(
        take: HCRecordedTake?,
        photoPreview: UIImage? = nil,
        horizonMode: HCHorizonLockModeObjC,
        preset: HCActionPreset = .smoothDaily
    ) {
        self.currentTake = take
        self.photoPreview = photoPreview
        self.selectedHorizonMode = horizonMode
        self.selectedPreset = preset
        super.init(nibName: nil, bundle: nil)
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    override func viewDidLoad() {
        super.viewDidLoad()
        view.backgroundColor = UIColor(red: 0.04, green: 0.04, blue: 0.05, alpha: 1.0)
        title = "Stabilize Studio"

        navigationItem.leftBarButtonItem = UIBarButtonItem(title: "Đóng", style: .done, target: self, action: #selector(handleDone))
        let importItem = UIBarButtonItem(title: "+ Nhập", style: .plain, target: self, action: #selector(handleImportVideo))
        let calibItem = UIBarButtonItem(title: "Calib 8s", style: .plain, target: self, action: #selector(handleCalib8s))
        let shareItem = UIBarButtonItem(barButtonSystemItem: .action, target: self, action: #selector(handleShare))
        navigationItem.rightBarButtonItems = [shareItem, calibItem, importItem]

        HCRenderQueueManager.shared.delegate = self
        reloadTakesList(selecting: currentTake)
        setupStudioLayout()
        applyPresetValuesToControls(selectedPreset)
        bindCurrentMedia()
    }

    private func reloadTakesList(selecting preferred: HCRecordedTake?) {
        var list = HCLookaheadRecorder.loadPersistedTakes()
        if let p = preferred, !list.contains(where: { $0.uuid == p.uuid }) {
            list.insert(p, at: 0)
        }
        takes = list
        if let p = preferred {
            currentTake = list.first(where: { $0.uuid == p.uuid }) ?? p
        } else if currentTake == nil {
            currentTake = list.first
        }
        rebuildTakeStrip()
        updateBatchQueueButton()
    }

    private func setupStudioLayout() {
        let guide = view.safeAreaLayoutGuide
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)

        takeStripScroll.translatesAutoresizingMaskIntoConstraints = false
        takeStripScroll.showsHorizontalScrollIndicator = false
        takeStripStack.translatesAutoresizingMaskIntoConstraints = false
        takeStripStack.axis = .horizontal
        takeStripStack.spacing = 6
        takeStripScroll.addSubview(takeStripStack)

        batchQueueButton.translatesAutoresizingMaskIntoConstraints = false
        batchQueueButton.titleLabel?.font = UIFont.systemFont(ofSize: 11, weight: .heavy)
        batchQueueButton.backgroundColor = UIColor(red: 0.16, green: 0.36, blue: 0.90, alpha: 1.0)
        batchQueueButton.setTitleColor(.white, for: .normal)
        batchQueueButton.layer.cornerRadius = 6
        batchQueueButton.addTarget(self, action: #selector(handleRunBatchQueue), for: .touchUpInside)

        previewContainer.translatesAutoresizingMaskIntoConstraints = false
        previewContainer.backgroundColor = .black

        let pvc = AVPlayerViewController()
        addChild(pvc)
        pvc.view.translatesAutoresizingMaskIntoConstraints = false
        previewContainer.addSubview(pvc.view)
        pvc.didMove(toParent: self)
        self.playerVC = pvc

        photoImageView.translatesAutoresizingMaskIntoConstraints = false
        photoImageView.contentMode = .scaleAspectFit
        photoImageView.isHidden = true
        previewContainer.addSubview(photoImageView)

        abToggleButton.translatesAutoresizingMaskIntoConstraints = false
        abToggleButton.setTitle("Chống Rung", for: .normal)
        abToggleButton.titleLabel?.font = UIFont.systemFont(ofSize: 10, weight: .bold)
        abToggleButton.setTitleColor(yellow, for: .normal)
        abToggleButton.backgroundColor = UIColor(white: 0.08, alpha: 0.78)
        abToggleButton.layer.cornerRadius = 6
        abToggleButton.contentEdgeInsets = UIEdgeInsets(top: 4, left: 8, bottom: 4, right: 8)
        abToggleButton.addTarget(self, action: #selector(handleToggleAB), for: .touchUpInside)
        previewContainer.addSubview(abToggleButton)

        slowPlayButton.translatesAutoresizingMaskIntoConstraints = false
        slowPlayButton.setTitle("1.0x", for: .normal)
        slowPlayButton.titleLabel?.font = UIFont.monospacedDigitSystemFont(ofSize: 10, weight: .bold)
        slowPlayButton.setTitleColor(.white, for: .normal)
        slowPlayButton.backgroundColor = UIColor(white: 0.08, alpha: 0.78)
        slowPlayButton.layer.cornerRadius = 6
        slowPlayButton.contentEdgeInsets = UIEdgeInsets(top: 4, left: 8, bottom: 4, right: 8)
        slowPlayButton.addTarget(self, action: #selector(handleTogglePlaySpeed), for: .touchUpInside)
        previewContainer.addSubview(slowPlayButton)

        controlsScroll.translatesAutoresizingMaskIntoConstraints = false
        let controlsStack = UIStackView()
        controlsStack.translatesAutoresizingMaskIntoConstraints = false
        controlsStack.axis = .vertical
        controlsStack.spacing = 6
        controlsScroll.addSubview(controlsStack)

        horizonControl.selectedSegmentIndex = Int(selectedHorizonMode.rawValue)
        horizonControl.tintColor = yellow

        presetControl.selectedSegmentIndex = selectedPreset.rawValue
        presetControl.tintColor = UIColor(red: 0.30, green: 0.90, blue: 0.55, alpha: 1.0)
        presetControl.setTitleTextAttributes([.font: UIFont.systemFont(ofSize: 9.5, weight: .semibold)], for: .normal)
        presetControl.addTarget(self, action: #selector(handlePresetChanged), for: .valueChanged)

        edgeControl.selectedSegmentIndex = 0
        edgeControl.tintColor = UIColor(white: 0.8, alpha: 1.0)
        edgeControl.setTitleTextAttributes([.font: UIFont.systemFont(ofSize: 9.5, weight: .semibold)], for: .normal)

        controlsStack.addArrangedSubview(horizonControl)
        controlsStack.addArrangedSubview(presetControl)
        controlsStack.addArrangedSubview(makeSliderRow(titleLabel: tiltLabel, slider: tiltSlider, minVal: -5.0, maxVal: 5.0, val: 0.0, tag: 0))
        controlsStack.addArrangedSubview(makeSliderRow(titleLabel: pitchLabel, slider: pitchSlider, minVal: 0.0, maxVal: 0.99, val: 0.80, tag: 1))
        controlsStack.addArrangedSubview(makeSliderRow(titleLabel: yawLabel, slider: yawSlider, minVal: 0.0, maxVal: 0.99, val: 0.85, tag: 2))
        controlsStack.addArrangedSubview(makeSliderRow(titleLabel: rollLabel, slider: rollSlider, minVal: 0.0, maxVal: 0.99, val: 0.90, tag: 3))
        controlsStack.addArrangedSubview(edgeControl)

        let togglesRow = UIStackView()
        togglesRow.axis = .horizontal
        togglesRow.distribution = .fillEqually
        togglesRow.spacing = 6
        fixedCropSwitch.isOn = false
        footstep2DSwitch.isOn = true
        slomoQuarterSwitch.isOn = true
        togglesRow.addArrangedSubview(makeSwitchChip(title: "Fixed Crop", toggle: fixedCropSwitch))
        togglesRow.addArrangedSubview(makeSwitchChip(title: "Khử nảy 2D", toggle: footstep2DSwitch))
        togglesRow.addArrangedSubview(makeSwitchChip(title: "0.25x SloMo", toggle: slomoQuarterSwitch))
        controlsStack.addArrangedSubview(togglesRow)

        view.addSubview(takeStripScroll)
        view.addSubview(batchQueueButton)
        view.addSubview(previewContainer)
        view.addSubview(statusLabel)
        view.addSubview(controlsScroll)
        view.addSubview(renderButton)

        renderButton.addTarget(self, action: #selector(handleRenderTap), for: .touchUpInside)

        NSLayoutConstraint.activate([
            takeStripScroll.topAnchor.constraint(equalTo: guide.topAnchor, constant: 4),
            takeStripScroll.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 10),
            takeStripScroll.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -10),
            takeStripScroll.heightAnchor.constraint(equalToConstant: 44),

            takeStripStack.topAnchor.constraint(equalTo: takeStripScroll.topAnchor),
            takeStripStack.bottomAnchor.constraint(equalTo: takeStripScroll.bottomAnchor),
            takeStripStack.leadingAnchor.constraint(equalTo: takeStripScroll.leadingAnchor),
            takeStripStack.trailingAnchor.constraint(equalTo: takeStripScroll.trailingAnchor),
            takeStripStack.heightAnchor.constraint(equalTo: takeStripScroll.heightAnchor),

            batchQueueButton.topAnchor.constraint(equalTo: takeStripScroll.bottomAnchor, constant: 4),
            batchQueueButton.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 12),
            batchQueueButton.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -12),
            batchQueueButton.heightAnchor.constraint(equalToConstant: 26),

            previewContainer.topAnchor.constraint(equalTo: batchQueueButton.bottomAnchor, constant: 4),
            previewContainer.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            previewContainer.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            previewContainer.heightAnchor.constraint(equalTo: view.heightAnchor, multiplier: 0.34),

            pvc.view.topAnchor.constraint(equalTo: previewContainer.topAnchor),
            pvc.view.leadingAnchor.constraint(equalTo: previewContainer.leadingAnchor),
            pvc.view.trailingAnchor.constraint(equalTo: previewContainer.trailingAnchor),
            pvc.view.bottomAnchor.constraint(equalTo: previewContainer.bottomAnchor),

            photoImageView.topAnchor.constraint(equalTo: previewContainer.topAnchor),
            photoImageView.leadingAnchor.constraint(equalTo: previewContainer.leadingAnchor),
            photoImageView.trailingAnchor.constraint(equalTo: previewContainer.trailingAnchor),
            photoImageView.bottomAnchor.constraint(equalTo: previewContainer.bottomAnchor),

            abToggleButton.topAnchor.constraint(equalTo: previewContainer.topAnchor, constant: 8),
            abToggleButton.trailingAnchor.constraint(equalTo: previewContainer.trailingAnchor, constant: -10),

            slowPlayButton.topAnchor.constraint(equalTo: previewContainer.topAnchor, constant: 8),
            slowPlayButton.leadingAnchor.constraint(equalTo: previewContainer.leadingAnchor, constant: 10),

            statusLabel.topAnchor.constraint(equalTo: previewContainer.bottomAnchor, constant: 4),
            statusLabel.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 10),
            statusLabel.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -10),
            statusLabel.heightAnchor.constraint(equalToConstant: 16),

            controlsScroll.topAnchor.constraint(equalTo: statusLabel.bottomAnchor, constant: 4),
            controlsScroll.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 12),
            controlsScroll.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -12),
            controlsScroll.bottomAnchor.constraint(equalTo: renderButton.topAnchor, constant: -6),

            controlsStack.topAnchor.constraint(equalTo: controlsScroll.topAnchor),
            controlsStack.leadingAnchor.constraint(equalTo: controlsScroll.leadingAnchor),
            controlsStack.trailingAnchor.constraint(equalTo: controlsScroll.trailingAnchor),
            controlsStack.bottomAnchor.constraint(equalTo: controlsScroll.bottomAnchor),
            controlsStack.widthAnchor.constraint(equalTo: controlsScroll.widthAnchor),

            renderButton.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 12),
            renderButton.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -12),
            renderButton.bottomAnchor.constraint(equalTo: guide.bottomAnchor, constant: -8),
            renderButton.heightAnchor.constraint(equalToConstant: 38)
        ])
    }

    private func makeSliderRow(titleLabel: UILabel, slider: UISlider, minVal: Float, maxVal: Float, val: Float, tag: Int) -> UIView {
        let row = UIStackView()
        row.axis = .horizontal
        row.spacing = 6
        titleLabel.font = UIFont.monospacedDigitSystemFont(ofSize: 10, weight: .semibold)
        titleLabel.textColor = .white
        titleLabel.widthAnchor.constraint(equalToConstant: 78).isActive = true
        slider.minimumValue = minVal
        slider.maximumValue = maxVal
        slider.value = val
        slider.tag = tag
        slider.minimumTrackTintColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        slider.addTarget(self, action: #selector(handleSliderChanged(_:)), for: .valueChanged)
        row.addArrangedSubview(titleLabel)
        row.addArrangedSubview(slider)
        return row
    }

    private func makeSwitchChip(title: String, toggle: UISwitch) -> UIView {
        let box = UIView()
        box.backgroundColor = UIColor(white: 0.12, alpha: 1.0)
        box.layer.cornerRadius = 6
        let lbl = UILabel()
        lbl.translatesAutoresizingMaskIntoConstraints = false
        lbl.text = title
        lbl.font = UIFont.systemFont(ofSize: 9.5, weight: .bold)
        lbl.textColor = .white
        toggle.translatesAutoresizingMaskIntoConstraints = false
        toggle.transform = CGAffineTransform(scaleX: 0.72, y: 0.72)
        box.addSubview(lbl)
        box.addSubview(toggle)
        NSLayoutConstraint.activate([
            lbl.leadingAnchor.constraint(equalTo: box.leadingAnchor, constant: 5),
            lbl.centerYAnchor.constraint(equalTo: box.centerYAnchor),
            toggle.trailingAnchor.constraint(equalTo: box.trailingAnchor, constant: 4),
            toggle.centerYAnchor.constraint(equalTo: box.centerYAnchor),
            box.heightAnchor.constraint(equalToConstant: 28)
        ])
        return box
    }

    private func rebuildTakeStrip() {
        for v in takeStripStack.arrangedSubviews {
            takeStripStack.removeArrangedSubview(v)
            v.removeFromSuperview()
        }
        for (idx, t) in takes.enumerated() {
            let b = UIButton(type: .custom)
            b.tag = idx
            b.layer.cornerRadius = 6
            b.clipsToBounds = true
            b.layer.borderWidth = (t.uuid == currentTake?.uuid && photoPreview == nil) ? 2.0 : 1.0
            b.layer.borderColor = (t.uuid == currentTake?.uuid && photoPreview == nil)
                ? UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0).cgColor
                : UIColor(white: 1.0, alpha: 0.25).cgColor
            b.setImage(t.thumbnail, for: .normal)
            b.imageView?.contentMode = .scaleAspectFill
            b.backgroundColor = UIColor(white: 0.16, alpha: 1.0)
            b.widthAnchor.constraint(equalToConstant: 44).isActive = true
            b.addTarget(self, action: #selector(handleSelectTake(_:)), for: .touchUpInside)
            takeStripStack.addArrangedSubview(b)
        }
    }

    private func updateBatchQueueButton() {
        let pending = HCRenderQueueManager.shared.pendingCount
        batchQueueButton.isHidden = (pending <= 0)
        if pending > 0 {
            batchQueueButton.setTitle("RENDER HÀNG ĐỢI (\(pending) CLIP)", for: .normal)
        }
    }

    private func bindCurrentMedia() {
        if let photo = photoPreview {
            photoImageView.image = photo
            photoImageView.isHidden = false
            playerVC?.view.isHidden = true
            playerVC?.player?.pause()
            abToggleButton.isHidden = true
            slowPlayButton.isHidden = true
            renderButton.isEnabled = false
            statusLabel.text = "Ảnh tĩnh 8MP đã khóa chân trời 360°"
            return
        }
        photoImageView.isHidden = true
        playerVC?.view.isHidden = false
        renderButton.isEnabled = (currentTake != nil)

        guard let t = currentTake else {
            statusLabel.text = "Chưa có video — Nhấn '+ Nhập' để chọn từ Photos"
            abToggleButton.isHidden = true
            slowPlayButton.isHidden = true
            return
        }

        let playURL = (showingRaw || t.stabilizedMovURL == nil) ? t.rawMovURL : (t.stabilizedMovURL ?? t.rawMovURL)
        playerVC?.player = AVPlayer(url: playURL)
        playerVC?.player?.play()
        if t.isSloMo && playbackRateQuarter {
            playerVC?.player?.rate = 0.25
        }
        abToggleButton.isHidden = (t.stabilizedMovURL == nil)
        abToggleButton.setTitle(showingRaw ? "Đang xem: Gốc" : "Chống Rung", for: .normal)
        slowPlayButton.isHidden = !t.isSloMo
        slomoQuarterSwitch.isEnabled = t.isSloMo

        let tag = (t.stabilizedMovURL != nil) ? "Đã Chống Rung" : (t.isImported ? "Đã Nhập (Virtual Gyro)" : "Raw Master")
        statusLabel.text = String(format: "%@ (%.1fs · %.0ffps)", tag, t.durationSec, t.nominalFps)
    }

    private func applyPresetValuesToControls(_ preset: HCActionPreset) {
        let tmp = HCStabilizeParamsObjC()
        preset.apply(to: tmp)
        pitchSlider.value = Float(tmp.pitchSmoothness >= 0 ? tmp.pitchSmoothness : tmp.smoothness)
        yawSlider.value = Float(tmp.yawSmoothness >= 0 ? tmp.yawSmoothness : tmp.smoothness)
        rollSlider.value = Float(tmp.rollSmoothness >= 0 ? tmp.rollSmoothness : tmp.smoothness)
        fixedCropSwitch.isOn = tmp.fixedCropZoom
        footstep2DSwitch.isOn = tmp.enableTranslational2D
        refreshSliderLabels()
    }

    private func refreshSliderLabels() {
        tiltLabel.text = String(format: "Nghiêng %+.1f°", tiltSlider.value)
        pitchLabel.text = String(format: "Pitch %.2f", pitchSlider.value)
        yawLabel.text = String(format: "Yaw   %.2f", yawSlider.value)
        rollLabel.text = String(format: "Roll  %.2f", rollSlider.value)
    }

    @objc private func handleSliderChanged(_ sender: UISlider) {
        refreshSliderLabels()
    }

    @objc private func handlePresetChanged() {
        if let p = HCActionPreset(rawValue: presetControl.selectedSegmentIndex) {
            selectedPreset = p
            applyPresetValuesToControls(p)
        }
    }

    @objc private func handleSelectTake(_ sender: UIButton) {
        guard sender.tag < takes.count else { return }
        photoPreview = nil
        showingRaw = false
        currentTake = takes[sender.tag]
        rebuildTakeStrip()
        bindCurrentMedia()
    }

    @objc private func handleToggleAB() {
        showingRaw.toggle()
        bindCurrentMedia()
    }

    @objc private func handleTogglePlaySpeed() {
        playbackRateQuarter.toggle()
        slowPlayButton.setTitle(playbackRateQuarter ? "0.25x" : "1.0x", for: .normal)
        playerVC?.player?.rate = playbackRateQuarter ? 0.25 : 1.0
    }

    @objc private func handleImportVideo() {
        videoImporter.presentPicker(from: self, progress: { [weak self] frac in
            self?.statusLabel.text = String(format: "Đang phân tích Virtual Gyro... %d%%", Int(frac * 100.0))
        }, completion: { [weak self] imported in
            guard let self = self else { return }
            if let t = imported {
                self.photoPreview = nil
                self.showingRaw = false
                self.reloadTakesList(selecting: t)
                self.bindCurrentMedia()
            } else {
                self.statusLabel.text = "Không thể nhập video đã chọn"
            }
        })
    }

    @objc private func handleRunBatchQueue() {
        statusLabel.text = "Đang render hàng loạt..."
        HCRenderQueueManager.shared.processAllQueuedTakes()
    }

    @objc private func handleCalib8s() {
        let alert = UIAlertController(
            title: "Hiệu chuẩn IMU 8 giây",
            message: "Đặt iPhone 5s nằm yên trên mặt bàn phẳng rồi bấm Bắt đầu.",
            preferredStyle: .alert
        )
        alert.addAction(UIAlertAction(title: "Hủy", style: .cancel, handler: nil))
        alert.addAction(UIAlertAction(title: "Bắt đầu", style: .default, handler: { [weak self] _ in
            self?.run8sTableCalibration()
        }))
        present(alert, animated: true, completion: nil)
    }

    private func run8sTableCalibration() {
        let mm = CMMotionManager()
        guard mm.isGyroAvailable else {
            statusLabel.text = "Không tìm thấy cảm biến Gyro"
            return
        }
        mm.gyroUpdateInterval = 1.0 / 120.0
        var samples: [(Double, Double, Double)] = []
        let lock = NSLock()
        statusLabel.text = "Đang đo độ trôi tĩnh 8.0s — Giữ máy thật yên..."

        let opQ = OperationQueue()
        opQ.maxConcurrentOperationCount = 1
        mm.startGyroUpdates(to: opQ) { data, _ in
            guard let d = data else { return }
            lock.lock()
            samples.append((d.rotationRate.x, d.rotationRate.y, d.rotationRate.z))
            lock.unlock()
        }

        DispatchQueue.main.asyncAfter(deadline: .now() + 8.0) { [weak self] in
            mm.stopGyroUpdates()
            lock.lock()
            let captured = samples
            lock.unlock()
            guard captured.count >= 50 else {
                self?.statusLabel.text = "Mẫu đo không đủ"
                return
            }
            let n = Double(captured.count)
            let meanX = captured.reduce(0.0) { $0 + $1.0 } / n
            let meanY = captured.reduce(0.0) { $0 + $1.1 } / n
            let meanZ = captured.reduce(0.0) { $0 + $1.2 } / n
            let stdX = sqrt(captured.reduce(0.0) { $0 + pow($1.0 - meanX, 2) } / n)
            let stdY = sqrt(captured.reduce(0.0) { $0 + pow($1.1 - meanY, 2) } / n)
            let stdZ = sqrt(captured.reduce(0.0) { $0 + pow($1.2 - meanZ, 2) } / n)
            let maxStd = max(stdX, max(stdY, stdZ))
            if maxStd > 0.015 {
                self?.statusLabel.text = String(format: "Máy bị rung (std=%.4f), thử lại trên bàn phẳng", maxStd)
                return
            }
            UserDefaults.standard.set([meanX, meanY, meanZ], forKey: "hc_calibrated_ios_bias")
            self?.statusLabel.text = String(format: "Calib OK! Bias=(%.4f, %.4f, %.4f)", meanX, meanY, meanZ)
        }
    }

    @objc private func handleDone() {
        if isRendering {
            postProcessor.cancelCurrentRender()
        }
        dismiss(animated: true, completion: nil)
    }

    @objc private func handleShare() {
        if let photo = photoPreview {
            let avc = UIActivityViewController(activityItems: [photo], applicationActivities: nil)
            present(avc, animated: true, completion: nil)
            return
        }
        guard let t = currentTake else { return }
        let avc = UIActivityViewController(activityItems: [t.movURL], applicationActivities: nil)
        present(avc, animated: true, completion: nil)
    }

    @objc private func handleRenderTap() {
        guard var t = currentTake else { return }
        if isRendering {
            postProcessor.cancelCurrentRender()
            statusLabel.text = "Đang hủy..."
            return
        }

        if let hMode = HCHorizonLockModeObjC(rawValue: horizonControl.selectedSegmentIndex) {
            selectedHorizonMode = hMode
        }
        if let p = HCActionPreset(rawValue: presetControl.selectedSegmentIndex) {
            selectedPreset = p
        }

        let params = HCStabilizeParamsObjC()
        selectedPreset.apply(to: params)
        params.horizonMode = selectedHorizonMode
        params.horizonTiltOffsetDeg = Double(tiltSlider.value)
        params.pitchSmoothness = Double(pitchSlider.value)
        params.yawSmoothness = Double(yawSlider.value)
        params.rollSmoothness = Double(rollSlider.value)
        params.fixedCropZoom = fixedCropSwitch.isOn
        params.autoBoostZoom = !fixedCropSwitch.isOn
        params.enableTranslational2D = footstep2DSwitch.isOn
        params.edgeFillMode = (edgeControl.selectedSegmentIndex == 0) ? 1 : (edgeControl.selectedSegmentIndex == 1 ? 2 : 0)
        params.rollingShutterCorrection = true
        params.casSharpenStrength = 0.50

        isRendering = true
        renderButton.setTitle("HỦY RENDER", for: .normal)
        renderButton.backgroundColor = UIColor(red: 0.90, green: 0.22, blue: 0.22, alpha: 1.0)
        renderButton.setTitleColor(.white, for: .normal)

        postProcessor.renderStabilizedTake(
            t,
            params: params,
            saveToPhotos: true,
            exportSloMoQuarterSpeed: t.isSloMo && slomoQuarterSwitch.isOn,
            protectedUUIDs: HCRenderQueueManager.shared.protectedTakeUUIDs,
            progress: { [weak self] frac, done, total in
                self?.statusLabel.text = String(format: "Cinema L1 + Lanczos-4... %d%% (%d/%d)", Int(frac * 100.0), done, total)
            },
            completion: { [weak self] outURL, saved, avgZoom, maxHorErr in
                guard let self = self else { return }
                self.isRendering = false
                self.renderButton.setTitle("RENDER & LƯU PHOTOS", for: .normal)
                self.renderButton.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
                self.renderButton.setTitleColor(.black, for: .normal)

                if let url = outURL {
                    t.stabilizedMovURL = url
                    HCLookaheadRecorder.registerTake(t)
                    self.currentTake = t
                    self.showingRaw = false
                    self.reloadTakesList(selecting: t)
                    self.bindCurrentMedia()
                    let stats = self.postProcessor.lastRenderStats
                    let offStr = stats.map { String(format: "Sync %.1fms · ", $0.solvedOffsetMs) } ?? ""
                    self.statusLabel.text = String(format: "%@%@ · %.2fx · %.2f°", offStr, saved ? "Đã lưu Photos" : "Đã Render", avgZoom, maxHorErr)
                } else {
                    self.statusLabel.text = "Render đã hủy hoặc thất bại"
                }
            }
        )
    }
}

extension HCPreviewPlayerViewController: HCRenderQueueDelegate {
    func renderQueueDidUpdateCount(_ pendingCount: Int) {
        updateBatchQueueButton()
    }

    func renderQueueDidUpdateProgress(uuid: String, progress: Double, index: Int, total: Int) {
        statusLabel.text = String(format: "Hàng đợi [%d/%d]: %d%%", index, total, Int(progress * 100.0))
    }

    func renderQueueDidFinishAll(completedCount: Int) {
        reloadTakesList(selecting: currentTake)
        bindCurrentMedia()
        statusLabel.text = "Hoàn tất hàng đợi (\(completedCount) clip đã lưu Photos)"
    }
}
