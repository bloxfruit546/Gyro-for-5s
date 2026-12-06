import UIKit

enum HCVectorIcons {
    static func torchIcon(active: Bool, size: CGSize = CGSize(width: 22, height: 22)) -> UIImage {
        return render(size: size) { ctx, rect in
            let color = active ? UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0) : UIColor.white
            color.setFill()
            color.setStroke()
            let path = UIBezierPath()
            path.move(to: CGPoint(x: rect.width * 0.56, y: rect.height * 0.08))
            path.addLine(to: CGPoint(x: rect.width * 0.24, y: rect.height * 0.54))
            path.addLine(to: CGPoint(x: rect.width * 0.48, y: rect.height * 0.54))
            path.addLine(to: CGPoint(x: rect.width * 0.42, y: rect.height * 0.92))
            path.addLine(to: CGPoint(x: rect.width * 0.76, y: rect.height * 0.44))
            path.addLine(to: CGPoint(x: rect.width * 0.52, y: rect.height * 0.44))
            path.close()
            path.fill()
        }
    }

    static func flipCameraIcon(size: CGSize = CGSize(width: 26, height: 26)) -> UIImage {
        return render(size: size) { _, rect in
            UIColor.white.setStroke()
            let c = CGPoint(x: rect.midX, y: rect.midY)
            let r = min(rect.width, rect.height) * 0.34
            let arc1 = UIBezierPath(arcCenter: c, radius: r, startAngle: -.pi * 0.85, endAngle: -.pi * 0.12, clockwise: true)
            arc1.lineWidth = 2.0
            arc1.lineCapStyle = .round
            arc1.stroke()

            let arc2 = UIBezierPath(arcCenter: c, radius: r, startAngle: .pi * 0.15, endAngle: .pi * 0.88, clockwise: true)
            arc2.lineWidth = 2.0
            arc2.lineCapStyle = .round
            arc2.stroke()

            let dot = UIBezierPath(ovalIn: CGRect(x: c.x - 2.2, y: c.y - 2.2, width: 4.4, height: 4.4))
            UIColor.white.setFill()
            dot.fill()
        }
    }

    static func horizonLockIcon(mode: HCHorizonLockModeObjC, size: CGSize = CGSize(width: 20, height: 20)) -> UIImage {
        return render(size: size) { _, rect in
            let active = (mode != .off)
            let col = active ? UIColor(red: 1.0, green: 0.84, blue: 0.04, alpha: 1.0) : UIColor(white: 0.85, alpha: 1.0)
            col.setStroke()
            col.setFill()

            let c = CGPoint(x: rect.midX, y: rect.midY)
            let r = min(rect.width, rect.height) * 0.38
            let ring = UIBezierPath(ovalIn: CGRect(x: c.x - r, y: c.y - r, width: r * 2, height: r * 2))
            ring.lineWidth = 1.6
            ring.stroke()

            let line = UIBezierPath()
            line.move(to: CGPoint(x: c.x - r * 0.85, y: c.y))
            line.addLine(to: CGPoint(x: c.x + r * 0.85, y: c.y))
            line.lineWidth = 1.8
            line.stroke()

            if mode == .lock360 {
                let dot = UIBezierPath(ovalIn: CGRect(x: c.x - 2.2, y: c.y - 2.2, width: 4.4, height: 4.4))
                dot.fill()
            }
        }
    }

    static func chevronIcon(expanded: Bool, size: CGSize = CGSize(width: 18, height: 18)) -> UIImage {
        return render(size: size) { _, rect in
            UIColor.white.setStroke()
            let p = UIBezierPath()
            if expanded {
                p.move(to: CGPoint(x: rect.width * 0.22, y: rect.height * 0.62))
                p.addLine(to: CGPoint(x: rect.width * 0.50, y: rect.height * 0.34))
                p.addLine(to: CGPoint(x: rect.width * 0.78, y: rect.height * 0.62))
            } else {
                p.move(to: CGPoint(x: rect.width * 0.22, y: rect.height * 0.38))
                p.addLine(to: CGPoint(x: rect.width * 0.50, y: rect.height * 0.66))
                p.addLine(to: CGPoint(x: rect.width * 0.78, y: rect.height * 0.38))
            }
            p.lineWidth = 2.0
            p.lineCapStyle = .round
            p.lineJoinStyle = .round
            p.stroke()
        }
    }

    private static func render(size: CGSize, draw: (CGContext, CGRect) -> Void) -> UIImage {
        UIGraphicsBeginImageContextWithOptions(size, false, 0.0)
        defer { UIGraphicsEndImageContext() }
        if let ctx = UIGraphicsGetCurrentContext() {
            draw(ctx, CGRect(origin: .zero, size: size))
        }
        return UIGraphicsGetImageFromCurrentImageContext() ?? UIImage()
    }
}
