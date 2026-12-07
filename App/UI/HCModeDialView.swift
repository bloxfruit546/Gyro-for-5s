import UIKit

protocol HCModeDialDelegate: AnyObject {
    func modeDialDidSelectMode(_ mode: HCCameraMode)
}

final class HCModeDialView: UIView {
    weak var delegate: HCModeDialDelegate?

    private let stackView = UIStackView()
    private var buttons: [UIButton] = []
    private(set) var selectedMode: HCCameraMode = .action

    override init(frame: CGRect) {
        super.init(frame: frame)
        setupButtons()
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    private func setupButtons() {
        stackView.translatesAutoresizingMaskIntoConstraints = false
        stackView.axis = .horizontal
        stackView.alignment = .center
        stackView.distribution = .equalSpacing
        stackView.spacing = 10
        addSubview(stackView)

        NSLayoutConstraint.activate([
            stackView.centerXAnchor.constraint(equalTo: centerXAnchor),
            stackView.centerYAnchor.constraint(equalTo: centerYAnchor),
            stackView.leadingAnchor.constraint(greaterThanOrEqualTo: leadingAnchor, constant: 6),
            stackView.trailingAnchor.constraint(lessThanOrEqualTo: trailingAnchor, constant: -6)
        ])

        for mode in HCCameraMode.allCases {
            let btn = UIButton(type: .system)
            btn.tag = mode.rawValue
            btn.setTitle(mode.title, for: .normal)
            btn.titleLabel?.font = UIFont.systemFont(ofSize: 10.5, weight: .bold)
            btn.addTarget(self, action: #selector(handleModeTap(_:)), for: .touchUpInside)
            stackView.addArrangedSubview(btn)
            buttons.append(btn)
        }
        setSelectedMode(.action, notify: false)
    }

    func setSelectedMode(_ mode: HCCameraMode, notify: Bool) {
        selectedMode = mode
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        for btn in buttons {
            let isSel = (btn.tag == mode.rawValue)
            btn.setTitleColor(isSel ? yellow : UIColor(white: 0.72, alpha: 1.0), for: .normal)
            btn.titleLabel?.font = UIFont.systemFont(ofSize: isSel ? 11.5 : 10.0, weight: isSel ? .heavy : .semibold)
        }
        if notify {
            delegate?.modeDialDidSelectMode(mode)
        }
    }

    func stepMode(delta: Int) {
        let all = HCCameraMode.allCases
        guard let curIdx = all.firstIndex(of: selectedMode) else { return }
        let nextIdx = max(0, min(all.count - 1, curIdx + delta))
        if nextIdx != curIdx {
            setSelectedMode(all[nextIdx], notify: true)
        }
    }

    @objc private func handleModeTap(_ sender: UIButton) {
        if let mode = HCCameraMode(rawValue: sender.tag) {
            setSelectedMode(mode, notify: true)
        }
    }
}
