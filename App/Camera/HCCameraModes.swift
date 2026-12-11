import Foundation

enum HCCameraMode: Int, CaseIterable {
    case timeLapse = 0
    case sloMo = 1
    case video = 2
    case action = 3
    case photo = 4
    case square = 5

    var title: String {
        switch self {
        case .timeLapse: return "TIME-LAPSE"
        case .sloMo: return "SLO-MO"
        case .video: return "VIDEO"
        case .action: return "ACTION"
        case .photo: return "PHOTO"
        case .square: return "SQUARE"
        }
    }

    var isPhotoLike: Bool {
        return self == .photo || self == .square
    }

    var isVideoLike: Bool {
        return !isPhotoLike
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
    case actionPro = 1
    case motoPOV = 2
    case cinemaLock = 3
    case ultraGimbal = 4
    case steadicam = 5

    var label: String {
        switch self {
        case .smoothDaily: return "Daily"
        case .actionPro: return "Action"
        case .motoPOV: return "Moto"
        case .cinemaLock: return "Cinema"
        case .ultraGimbal: return "Gimbal"
        case .steadicam: return "Lock"
        }
    }

    func apply(to params: HCStabilizeParamsObjC) {
        params.useL1OptimalPath = true
        params.enableClosedLoopRefiner = true
        switch self {
        case .smoothDaily:
            params.smoothness = 0.80
            params.pitchSmoothness = 0.80
            params.yawSmoothness = 0.82
            params.rollSmoothness = 0.88
            params.velocityDamping = 1.05
            params.maxZoomCap = 1.38
            params.motoMode = false
            params.enableTranslational2D = true
            params.fixedCropZoom = false
        case .actionPro:
            params.smoothness = 0.89
            params.pitchSmoothness = 0.88
            params.yawSmoothness = 0.90
            params.rollSmoothness = 0.94
            params.velocityDamping = 1.05
            params.maxZoomCap = 1.58
            params.motoMode = false
            params.enableTranslational2D = true
            params.fixedCropZoom = false
        case .motoPOV:
            params.smoothness = 0.92
            params.pitchSmoothness = 0.94
            params.yawSmoothness = 0.74
            params.rollSmoothness = 0.98
            params.velocityDamping = 0.95
            params.maxZoomCap = 1.65
            params.motoMode = true
            params.enableTranslational2D = false
            params.fixedCropZoom = false
        case .cinemaLock:
            params.smoothness = 0.94
            params.pitchSmoothness = 0.94
            params.yawSmoothness = 0.92
            params.rollSmoothness = 0.96
            params.velocityDamping = 0.85
            params.maxZoomCap = 1.56
            params.motoMode = false
            params.enableTranslational2D = true
            params.fixedCropZoom = false
        case .ultraGimbal:
            params.smoothness = 0.93
            params.pitchSmoothness = 0.93
            params.yawSmoothness = 0.92
            params.rollSmoothness = 0.97
            params.velocityDamping = 0.95
            params.maxZoomCap = 1.95
            params.motoMode = false
            params.enableTranslational2D = true
            params.fixedCropZoom = false
        case .steadicam:
            params.smoothness = 0.97
            params.pitchSmoothness = 0.97
            params.yawSmoothness = 0.97
            params.rollSmoothness = 0.98
            params.velocityDamping = 0.80
            params.maxZoomCap = 2.15
            params.motoMode = false
            params.enableTranslational2D = true
            params.fixedCropZoom = true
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
