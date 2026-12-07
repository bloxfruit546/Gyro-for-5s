import AVKit
import UIKit

final class HCPreviewPlayerViewController: UIViewController {
    private var take: HCRecordedTake
    private var selectedHorizonMode: HCHorizonLockModeObjC
    private var selectedPreset: HCActionPreset
    private let postProcessor = HCUltraPostProcessor()
    private var playerVC: AVPlayerViewController?
    private var isRendering = false

    private let horizonControl = UISegmentedControl(items: ["HL OFF", "HL ±45°", "HL 360°"])
    private let presetControl = UISegmentedControl(items: ["Daily", "Run", "Moto", "Cinema"])

    private let renderButton: UIButton = {
        let b = UIButton(type: .system)
        b.translatesAutoresizingMaskIntoConstraints = false
        b.setTitle("RENDER & SAVE TO PHOTOS", for: .normal)
        b.setTitleColor(.black, for: .normal)
        b.titleLabel?.font = UIFont.systemFont(ofSize: 13, weight: .heavy)
        b.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        b.layer.cornerRadius = 8
        return b
    }()

    private let statusLabel: UILabel = {
        let l = UILabel()
        l.translatesAutoresizingMaskIntoConstraints = false
        l.font = UIFont.monospacedDigitSystemFont(ofSize: 11, weight: .semibold)
        l.textColor = .white
        l.textAlignment = .center
        return l
    }()

    init(
        take: HCRecordedTake,
        horizonMode: HCHorizonLockModeObjC,
        preset: HCActionPreset = .smoothDaily
    ) {
        self.take = take
        self.selectedHorizonMode = horizonMode
        self.selectedPreset = preset
        super.init(nibName: nil, bundle: nil)
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    override func viewDidLoad() {
        super.viewDidLoad()
        view.backgroundColor = .black
        title = "Stabilize Studio"

        navigationItem.leftBarButtonItem = UIBarButtonItem(barButtonSystemItem: .done, target: self, action: #selector(handleDone))
        navigationItem.rightBarButtonItem = UIBarButtonItem(barButtonSystemItem: .action, target: self, action: #selector(handleShare))

        let pvc = AVPlayerViewController()
        pvc.player = AVPlayer(url: take.movURL)
        addChild(pvc)
        pvc.view.translatesAutoresizingMaskIntoConstraints = false
        view.addSubview(pvc.view)
        pvc.didMove(toParent: self)
        self.playerVC = pvc

        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        horizonControl.translatesAutoresizingMaskIntoConstraints = false
        horizonControl.selectedSegmentIndex = Int(selectedHorizonMode.rawValue)
        horizonControl.tintColor = yellow

        presetControl.translatesAutoresizingMaskIntoConstraints = false
        presetControl.selectedSegmentIndex = selectedPreset.rawValue
        presetControl.tintColor = UIColor(red: 0.30, green: 0.90, blue: 0.55, alpha: 1.0)

        view.addSubview(statusLabel)
        view.addSubview(horizonControl)
        view.addSubview(presetControl)
        view.addSubview(renderButton)

        renderButton.addTarget(self, action: #selector(handleRenderTap), for: .touchUpInside)
        let tag = (take.stabilizedMovURL != nil) ? "Stabilized" : "Raw Master"
        statusLabel.text = String(format: "%@ (%.1fs) — Re-render anytime from Raw", tag, take.durationSec)

        let guide = view.safeAreaLayoutGuide
        NSLayoutConstraint.activate([
            pvc.view.topAnchor.constraint(equalTo: guide.topAnchor),
            pvc.view.leadingAnchor.constraint(equalTo: view.leadingAnchor),
            pvc.view.trailingAnchor.constraint(equalTo: view.trailingAnchor),
            pvc.view.bottomAnchor.constraint(equalTo: statusLabel.topAnchor, constant: -6),

            statusLabel.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 12),
            statusLabel.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -12),
            statusLabel.bottomAnchor.constraint(equalTo: horizonControl.topAnchor, constant: -6),
            statusLabel.heightAnchor.constraint(equalToConstant: 18),

            horizonControl.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 16),
            horizonControl.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -16),
            horizonControl.bottomAnchor.constraint(equalTo: presetControl.topAnchor, constant: -6),
            horizonControl.heightAnchor.constraint(equalToConstant: 26),

            presetControl.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 16),
            presetControl.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -16),
            presetControl.bottomAnchor.constraint(equalTo: renderButton.topAnchor, constant: -8),
            presetControl.heightAnchor.constraint(equalToConstant: 26),

            renderButton.leadingAnchor.constraint(equalTo: view.leadingAnchor, constant: 16),
            renderButton.trailingAnchor.constraint(equalTo: view.trailingAnchor, constant: -16),
            renderButton.bottomAnchor.constraint(equalTo: guide.bottomAnchor, constant: -10),
            renderButton.heightAnchor.constraint(equalToConstant: 40)
        ])

        pvc.player?.play()
    }

    @objc private func handleDone() {
        if isRendering {
            postProcessor.cancelCurrentRender()
        }
        dismiss(animated: true, completion: nil)
    }

    @objc private func handleShare() {
        let avc = UIActivityViewController(activityItems: [take.movURL], applicationActivities: nil)
        present(avc, animated: true, completion: nil)
    }

    @objc private func handleRenderTap() {
        if isRendering {
            postProcessor.cancelCurrentRender()
            statusLabel.text = "Cancelling..."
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
        params.autoBoostZoom = true
        params.rollingShutterCorrection = true
        params.casSharpenStrength = 0.50

        isRendering = true
        horizonControl.isEnabled = false
        presetControl.isEnabled = false
        renderButton.setTitle("CANCEL RENDER", for: .normal)
        renderButton.backgroundColor = UIColor(red: 0.90, green: 0.22, blue: 0.22, alpha: 1.0)
        renderButton.setTitleColor(.white, for: .normal)

        postProcessor.renderStabilizedTake(
            take,
            params: params,
            saveToPhotos: true,
            progress: { [weak self] frac, done, total in
                self?.statusLabel.text = String(format: "Cinema Rendering... %d%% (%d/%d)", Int(frac * 100.0), done, total)
            },
            completion: { [weak self] outURL, saved, avgZoom, maxHorErr in
                guard let self = self else { return }
                self.isRendering = false
                self.horizonControl.isEnabled = true
                self.presetControl.isEnabled = true
                self.renderButton.setTitle("RENDER & SAVE TO PHOTOS", for: .normal)
                self.renderButton.backgroundColor = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
                self.renderButton.setTitleColor(.black, for: .normal)

                if let url = outURL {
                    self.take.stabilizedMovURL = url
                    self.playerVC?.player = AVPlayer(url: url)
                    self.playerVC?.player?.play()
                    self.statusLabel.text = String(format: "%@ · %.2fx · %.2f° horErr", saved ? "Saved to Photos" : "Rendered", avgZoom, maxHorErr)
                } else {
                    self.statusLabel.text = "Render cancelled or failed"
                }
            }
        )
    }
}
