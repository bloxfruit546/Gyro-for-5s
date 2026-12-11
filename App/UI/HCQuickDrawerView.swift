import UIKit

protocol HCQuickDrawerDelegate: AnyObject {
    func drawerDidSelectPreset(_ preset: HCActionPreset)
    func drawerDidSelectShutterCap(_ cap: HCShutterCapOption)
    func drawerDidToggleGrid(_ enabled: Bool)
    func drawerDidToggleAutoRender(_ enabled: Bool)
}

final class HCQuickDrawerView: UIView {
    weak var delegate: HCQuickDrawerDelegate?

    private let presetControl = UISegmentedControl(items: ["Daily", "Action", "Moto", "Cinema", "Gimbal", "Lock"])
    private let shutterControl = UISegmentedControl(items: ["Auto", "1/200", "1/400"])
    private let gridButton = UIButton(type: .system)
    private let autoRenderButton = UIButton(type: .system)

    private var gridModeState = 2 // 0=OFF, 1=Level, 2=Level+3x3
    private var isAutoRenderOn = true

    override init(frame: CGRect) {
        super.init(frame: frame)
        backgroundColor = UIColor(white: 0.05, alpha: 0.82)
        layer.cornerRadius = 12
        clipsToBounds = true
        setupViews()
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    private func setupViews() {
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        presetControl.translatesAutoresizingMaskIntoConstraints = false
        presetControl.selectedSegmentIndex = 1
        presetControl.tintColor = yellow
        presetControl.setTitleTextAttributes([.font: UIFont.systemFont(ofSize: 9.5, weight: .semibold)], for: .normal)
        presetControl.addTarget(self, action: #selector(handlePreset), for: .valueChanged)

        shutterControl.translatesAutoresizingMaskIntoConstraints = false
        shutterControl.selectedSegmentIndex = 0
        shutterControl.tintColor = UIColor(red: 0.30, green: 0.90, blue: 0.55, alpha: 1.0)
        shutterControl.setTitleTextAttributes([.font: UIFont.systemFont(ofSize: 9.5, weight: .semibold)], for: .normal)
        shutterControl.addTarget(self, action: #selector(handleShutter), for: .valueChanged)

        gridButton.translatesAutoresizingMaskIntoConstraints = false
        gridButton.setTitle("HUD+3x3", for: .normal)
        gridButton.titleLabel?.font = UIFont.systemFont(ofSize: 10.0, weight: .bold)
        gridButton.setTitleColor(yellow, for: .normal)
        gridButton.backgroundColor = UIColor(white: 0.16, alpha: 0.9)
        gridButton.layer.cornerRadius = 6
        gridButton.addTarget(self, action: #selector(handleGrid), for: .touchUpInside)

        autoRenderButton.translatesAutoresizingMaskIntoConstraints = false
        autoRenderButton.setTitle("Auto Render: ON", for: .normal)
        autoRenderButton.titleLabel?.font = UIFont.systemFont(ofSize: 10.0, weight: .bold)
        autoRenderButton.setTitleColor(yellow, for: .normal)
        autoRenderButton.backgroundColor = UIColor(white: 0.16, alpha: 0.9)
        autoRenderButton.layer.cornerRadius = 6
        autoRenderButton.addTarget(self, action: #selector(handleAutoRender), for: .touchUpInside)

        addSubview(presetControl)
        addSubview(shutterControl)
        addSubview(gridButton)
        addSubview(autoRenderButton)

        NSLayoutConstraint.activate([
            presetControl.topAnchor.constraint(equalTo: topAnchor, constant: 8),
            presetControl.leadingAnchor.constraint(equalTo: leadingAnchor, constant: 8),
            presetControl.trailingAnchor.constraint(equalTo: trailingAnchor, constant: -8),
            presetControl.heightAnchor.constraint(equalToConstant: 24),

            shutterControl.topAnchor.constraint(equalTo: presetControl.bottomAnchor, constant: 6),
            shutterControl.leadingAnchor.constraint(equalTo: leadingAnchor, constant: 8),
            shutterControl.widthAnchor.constraint(equalToConstant: 140),
            shutterControl.heightAnchor.constraint(equalToConstant: 24),

            gridButton.centerYAnchor.constraint(equalTo: shutterControl.centerYAnchor),
            gridButton.leadingAnchor.constraint(equalTo: shutterControl.trailingAnchor, constant: 6),
            gridButton.heightAnchor.constraint(equalToConstant: 24),

            autoRenderButton.centerYAnchor.constraint(equalTo: shutterControl.centerYAnchor),
            autoRenderButton.leadingAnchor.constraint(equalTo: gridButton.trailingAnchor, constant: 6),
            autoRenderButton.trailingAnchor.constraint(equalTo: trailingAnchor, constant: -8),
            autoRenderButton.widthAnchor.constraint(equalTo: gridButton.widthAnchor, multiplier: 1.35),
            autoRenderButton.heightAnchor.constraint(equalToConstant: 24)
        ])
    }

    @objc private func handlePreset() {
        if let p = HCActionPreset(rawValue: presetControl.selectedSegmentIndex) {
            delegate?.drawerDidSelectPreset(p)
        }
    }

    @objc private func handleShutter() {
        let opts: [HCShutterCapOption] = [.auto, .cap200, .cap400]
        let idx = min(opts.count - 1, max(0, shutterControl.selectedSegmentIndex))
        delegate?.drawerDidSelectShutterCap(opts[idx])
    }

    @objc private func handleGrid() {
        gridModeState = (gridModeState + 1) % 3
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        switch gridModeState {
        case 2:
            gridButton.setTitle("HUD+3x3", for: .normal)
            gridButton.setTitleColor(yellow, for: .normal)
            delegate?.drawerDidToggleGrid(true)
        case 1:
            gridButton.setTitle("Level: ON", for: .normal)
            gridButton.setTitleColor(yellow, for: .normal)
            delegate?.drawerDidToggleGrid(true)
        default:
            gridButton.setTitle("HUD: OFF", for: .normal)
            gridButton.setTitleColor(.white, for: .normal)
            delegate?.drawerDidToggleGrid(false)
        }
    }

    var showsRuleOfThirdsGrid: Bool {
        return gridModeState == 2
    }

    @objc private func handleAutoRender() {
        isAutoRenderOn.toggle()
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        autoRenderButton.setTitle(isAutoRenderOn ? "Auto Render: ON" : "Render: Manual", for: .normal)
        autoRenderButton.setTitleColor(isAutoRenderOn ? yellow : .white, for: .normal)
        delegate?.drawerDidToggleAutoRender(isAutoRenderOn)
    }
}
