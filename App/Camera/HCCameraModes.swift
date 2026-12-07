import Foundation

enum HCCameraMode: Int, CaseIterable {
    case timeLapse = 0
    case sloMo = 1
    case video = 2
    case action = 3
    case photo = 4

    var title: String {
        switch self {
        case .timeLapse: return "TIME-LAPSE"
        case .sloMo: return "SLO-MO"
        case .video: return "VIDEO"
        case .action: return "ACTION"
        case .photo: return "PHOTO"
        }
    }

    var isVideoLike: Bool {
        return self != .photo
    }
}

enum HCVideoFormatOption: Int {
    case hd1080p30 = 0
    case hd720p60 = 1
    case openGate4x3 = 2

    var badgeText: String {
        switch self {
        case .hd1080p30: return "HD · 30"
        case .hd720p60: return "HD · 60"
        case .openGate4x3: return "4:3 MAX"
        }
    }

    var width: Int32 {
        switch self {
        case .hd1080p30: return 1920
        case .hd720p60: return 1280
        case .openGate4x3: return 1920
        }
    }

    var height: Int32 {
        switch self {
        case .hd1080p30: return 1080
        case .hd720p60: return 720
        case .openGate4x3: return 1080
        }
    }

    var nominalFps: Double {
        switch self {
        case .hd1080p30, .openGate4x3: return 30.0
        case .hd720p60: return 60.0
        }
    }
}

enum HCActionPreset: Int, CaseIterable {
    case smoothDaily = 0
    case runSport = 1
    case motoPOV = 2
    case cinemaLock = 3

    var label: String {
        switch self {
        case .smoothDaily: return "Daily"
        case .runSport: return "Run"
        case .motoPOV: return "Moto"
        case .cinemaLock: return "Cinema"
        }
    }

    func apply(to params: HCStabilizeParamsObjC) {
        switch self {
        case .smoothDaily:
            params.smoothness = 0.78
            params.velocityDamping = 1.05
            params.maxZoomCap = 1.38
            params.motoMode = false
        case .runSport:
            params.smoothness = 0.86
            params.velocityDamping = 1.15
            params.maxZoomCap = 1.52
            params.motoMode = false
        case .motoPOV:
            params.smoothness = 0.90
            params.velocityDamping = 0.95
            params.maxZoomCap = 1.60
            params.motoMode = true
        case .cinemaLock:
            params.smoothness = 0.94
            params.velocityDamping = 0.85
            params.maxZoomCap = 1.55
            params.motoMode = false
        }
    }
}

enum HCShutterCapOption: Int, CaseIterable {
    case auto = 0
    case cap200 = 200
    case cap400 = 400

    var label: String {
        switch self {
        case .auto: return "Auto"
        case .cap200: return "1/200"
        case .cap400: return "1/400"
        }
    }
}
