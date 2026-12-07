import UIKit

protocol HCTopControlBarDelegate: AnyObject {
    func topBarDidTapTorch()
    func topBarDidTapHorizonLock()
    func topBarDidTapFormat()
    func topBarDidTapDrawerToggle()
}

final class HCTopControlBar: UIView {
    weak var delegate: HCTopControlBarDelegate?

    private let torchButton = UIButton(type: .custom)
    private let horizonButton = UIButton(type: .system)
    private let formatButton = UIButton(type: .system)
    private let chevronButton = UIButton(type: .custom)
    private let recTimerLabel = UILabel()

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = UIColor(white: 0.0, alpha: 0.55)
        setupViews()
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    private func setupViews() {
        torchButton.translatesAutoresizingMaskIntoConstraints = false
        torchButton.setImage(HCVectorIcons.torchIcon(active: false), for: .normal)
        torchButton.addTarget(self, action: #selector(handleTorch), for: .touchUpInside)

        horizonButton.translatesAutoresizingMaskIntoConstraints = false
        horizonButton.titleLabel?.font = UIFont.monospacedDigitSystemFont(ofSize: 11, weight: .bold)
        horizonButton.layer.cornerRadius = 11
        horizonButton.backgroundColor = UIColor(white: 0.16, alpha: 0.85)
        horizonButton.contentEdgeInsets = UIEdgeInsets(top: 4, left: 8, bottom: 4, right: 8)
        horizonButton.addTarget(self, action: #selector(handleHorizon), for: .touchUpInside)

        formatButton.translatesAutoresizingMaskIntoConstraints = false
        formatButton.titleLabel?.font = UIFont.monospacedDigitSystemFont(ofSize: 11, weight: .bold)
        formatButton.setTitleColor(.white, for: .normal)
        formatButton.backgroundColor = UIColor(white: 0.16, alpha: 0.85)
        formatButton.layer.cornerRadius = 11
        formatButton.contentEdgeInsets = UIEdgeInsets(top: 4, left: 8, bottom: 4, right: 8)
        formatButton.addTarget(self, action: #selector(handleFormat), for: .touchUpInside)

        chevronButton.translatesAutoresizingMaskIntoConstraints = false
        chevronButton.setImage(HCVectorIcons.chevronIcon(expanded: false), for: .normal)
        chevronButton.addTarget(self, action: #selector(handleDrawer), for: .touchUpInside)

        recTimerLabel.translatesAutoresizingMaskIntoConstraints = false
        recTimerLabel.font = UIFont.monospacedDigitSystemFont(ofSize: 13, weight: .bold)
        recTimerLabel.textColor = .white
        recTimerLabel.backgroundColor = UIColor(red: 0.90, green: 0.12, blue: 0.14, alpha: 0.92)
        recTimerLabel.textAlignment = .center
        recTimerLabel.layer.cornerRadius = 4
        recTimerLabel.clipsToBounds = true
        recTimerLabel.text = "00:00"
        recTimerLabel.isHidden = true

        addSubview(torchButton)
        addSubview(horizonButton)
        addSubview(chevronButton)
        addSubview(formatButton)
        addSubview(recTimerLabel)

        NSLayoutConstraint.activate([
            torchButton.leadingAnchor.constraint(equalTo: leadingAnchor, constant: 10),
            torchButton.centerYAnchor.constraint(equalTo: centerYAnchor),
            torchButton.widthAnchor.constraint(equalToConstant: 32),
            torchButton.heightAnchor.constraint(equalToConstant: 32),

            horizonButton.leadingAnchor.constraint(equalTo: torchButton.trailingAnchor, constant: 6),
            horizonButton.centerYAnchor.constraint(equalTo: centerYAnchor),
            horizonButton.heightAnchor.constraint(equalToConstant: 24),

            chevronButton.centerXAnchor.constraint(equalTo: centerXAnchor),
            chevronButton.centerYAnchor.constraint(equalTo: centerYAnchor),
            chevronButton.widthAnchor.constraint(equalToConstant: 30),
            chevronButton.heightAnchor.constraint(equalToConstant: 30),

            recTimerLabel.centerXAnchor.constraint(equalTo: centerXAnchor),
            recTimerLabel.centerYAnchor.constraint(equalTo: centerYAnchor),
            recTimerLabel.widthAnchor.constraint(equalToConstant: 64),
            recTimerLabel.heightAnchor.constraint(equalToConstant: 22),

            formatButton.trailingAnchor.constraint(equalTo: trailingAnchor, constant: -10),
            formatButton.centerYAnchor.constraint(equalTo: centerYAnchor),
            formatButton.heightAnchor.constraint(equalToConstant: 24)
        ])

        updateHorizonMode(.lock360)
        updateFormatOption(.openGate4x3, openGateActive: true)
    }

    func updateTorch(active: Bool) {
        torchButton.setImage(HCVectorIcons.torchIcon(active: active), for: .normal)
    }

    func updateHorizonMode(_ mode: HCHorizonLockModeObjC) {
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        switch mode {
        case .off:
            horizonButton.setTitle("HL OFF", for: .normal)
            horizonButton.setTitleColor(UIColor(white: 0.78, alpha: 1.0), for: .normal)
        case .level45:
            horizonButton.setTitle("HL ±45°", for: .normal)
            horizonButton.setTitleColor(yellow, for: .normal)
        case .lock360:
            horizonButton.setTitle("HL 360°", for: .normal)
            horizonButton.setTitleColor(yellow, for: .normal)
        @unknown default:
            break
        }
    }

    func updateFormatOption(_ opt: HCVideoFormatOption, openGateActive: Bool) {
        if opt == .openGate4x3 && !openGateActive {
            formatButton.setTitle("HD · 30", for: .normal)
        } else {
            formatButton.setTitle(opt.badgeText, for: .normal)
        }
    }

    func updateDrawerExpanded(_ expanded: Bool) {
        chevronButton.setImage(HCVectorIcons.chevronIcon(expanded: expanded), for: .normal)
    }

    func updateRecording(isRecording: Bool, durationSec: Double) {
        recTimerLabel.isHidden = !isRecording
        chevronButton.isHidden = isRecording
        if isRecording {
            let total = Int(durationSec)
            let m = total / 60
            let s = total % 60
            recTimerLabel.text = String(format: "%02d:%02d", m, s)
        }
    }

    func applyIconRotation(_ transform: CGAffineTransform) {
        torchButton.transform = transform
        chevronButton.transform = transform
    }

    @objc private func handleTorch() { delegate?.topBarDidTapTorch() }
    @objc private func handleHorizon() { delegate?.topBarDidTapHorizonLock() }
    @objc private func handleFormat() { delegate?.topBarDidTapFormat() }
    @objc private func handleDrawer() { delegate?.topBarDidTapDrawerToggle() }
}
