import UIKit

protocol HCQuickDrawerDelegate: AnyObject {
    func drawerDidSelectPreset(_ preset: HCActionPreset)
    func drawerDidSelectShutterCap(_ cap: HCShutterCapOption)
    func drawerDidToggleGrid(_ enabled: Bool)
    func drawerDidToggleUltraSidecar(_ enabled: Bool)
}

final class HCQuickDrawerView: UIView {
    weak var delegate: HCQuickDrawerDelegate?

    private let presetControl = UISegmentedControl(items: ["Daily", "Run", "Moto POV"])
    private let shutterControl = UISegmentedControl(items: ["Auto", "1/200", "1/400"])
    private let gridButton = UIButton(type: .system)
    private let ultraButton = UIButton(type: .system)

    private var isGridOn = true
    private var isUltraMetaOn = false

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
        presetControl.selectedSegmentIndex = 0
        presetControl.tintColor = yellow
        presetControl.addTarget(self, action: #selector(handlePreset), for: .valueChanged)

        shutterControl.translatesAutoresizingMaskIntoConstraints = false
        shutterControl.selectedSegmentIndex = 1
        shutterControl.tintColor = UIColor(red: 0.30, green: 0.90, blue: 0.55, alpha: 1.0)
        shutterControl.addTarget(self, action: #selector(handleShutter), for: .valueChanged)

        gridButton.translatesAutoresizingMaskIntoConstraints = false
        gridButton.setTitle("Level: ON", for: .normal)
        gridButton.titleLabel?.font = UIFont.systemFont(ofSize: 10.5, weight: .bold)
        gridButton.setTitleColor(yellow, for: .normal)
        gridButton.backgroundColor = UIColor(white: 0.16, alpha: 0.9)
        gridButton.layer.cornerRadius = 6
        gridButton.addTarget(self, action: #selector(handleGrid), for: .touchUpInside)

        ultraButton.translatesAutoresizingMaskIntoConstraints = false
        ultraButton.setTitle("Ultra Meta: OFF", for: .normal)
        ultraButton.titleLabel?.font = UIFont.systemFont(ofSize: 10.5, weight: .bold)
        ultraButton.setTitleColor(.white, for: .normal)
        ultraButton.backgroundColor = UIColor(white: 0.16, alpha: 0.9)
        ultraButton.layer.cornerRadius = 6
        ultraButton.addTarget(self, action: #selector(handleUltra), for: .touchUpInside)

        addSubview(presetControl)
        addSubview(shutterControl)
        addSubview(gridButton)
        addSubview(ultraButton)

        NSLayoutConstraint.activate([
            presetControl.topAnchor.constraint(equalTo: topAnchor, constant: 8),
            presetControl.leadingAnchor.constraint(equalTo: leadingAnchor, constant: 8),
            presetControl.trailingAnchor.constraint(equalTo: trailingAnchor, constant: -8),
            presetControl.heightAnchor.constraint(equalToConstant: 24),

            shutterControl.topAnchor.constraint(equalTo: presetControl.bottomAnchor, constant: 6),
            shutterControl.leadingAnchor.constraint(equalTo: leadingAnchor, constant: 8),
            shutterControl.widthAnchor.constraint(equalToConstant: 146),
            shutterControl.heightAnchor.constraint(equalToConstant: 24),

            gridButton.centerYAnchor.constraint(equalTo: shutterControl.centerYAnchor),
            gridButton.leadingAnchor.constraint(equalTo: shutterControl.trailingAnchor, constant: 6),
            gridButton.heightAnchor.constraint(equalToConstant: 24),

            ultraButton.centerYAnchor.constraint(equalTo: shutterControl.centerYAnchor),
            ultraButton.leadingAnchor.constraint(equalTo: gridButton.trailingAnchor, constant: 6),
            ultraButton.trailingAnchor.constraint(equalTo: trailingAnchor, constant: -8),
            ultraButton.widthAnchor.constraint(equalTo: gridButton.widthAnchor, multiplier: 1.25),
            ultraButton.heightAnchor.constraint(equalToConstant: 24)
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
        isGridOn.toggle()
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        gridButton.setTitle(isGridOn ? "Level: ON" : "Level: OFF", for: .normal)
        gridButton.setTitleColor(isGridOn ? yellow : .white, for: .normal)
        delegate?.drawerDidToggleGrid(isGridOn)
    }

    @objc private func handleUltra() {
        isUltraMetaOn.toggle()
        let yellow = UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0)
        ultraButton.setTitle(isUltraMetaOn ? "Ultra Meta: ON" : "Ultra Meta: OFF", for: .normal)
        ultraButton.setTitleColor(isUltraMetaOn ? yellow : .white, for: .normal)
        delegate?.drawerDidToggleUltraSidecar(isUltraMetaOn)
    }
}
