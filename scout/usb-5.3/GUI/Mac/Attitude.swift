import Foundation

struct PoseReading {
    var heading: Double? = nil
    var elevation: Double? = nil
    var calibrationLeft: Double? = nil
    var state: String = "OFFLINE"
    var canZero = false
    var gyroOnly = false
}

private typealias Vec = SIMD3<Double>

private extension SIMD3 where Scalar == Double {
    func dot(_ b: Self) -> Double { x*b.x + y*b.y + z*b.z }
    func cross(_ b: Self) -> Self { Self(y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x) }
    var length: Double { sqrt(dot(self)) }
    var unit: Self { self / length }
    // Shortest rotation between two unit vectors, away from the antipode.
    func transported(from u: Self, to v: Self) -> Self {
        let k = u.cross(v), d = k.cross(self)
        return self + d + k.cross(d) / (1 + u.dot(v))
    }
}

// Passive estimator in the sensor frame. The reference has no time limit.
// V22's stacked circular boards sit across the cylinder. Its two ends are
// sensor +Z and -Z. The higher end defines forward when the body is tilted.
struct Attitude {
    private static let radians = Double.pi / 180
    // Heading is the azimuth of the projected body axis. Its horizontal
    // length tends to zero at 90°. Use one cutoff for display and zeroing.
    static let headingCutoff = 85.0

    private static func elevationDegrees(_ direction: Vec) -> Double {
        let degrees = asin(min(1, abs(direction.z))) / radians
        // Keep the inclusive endpoint stable across floating-point rotations.
        return abs(degrees - headingCutoff) < 1e-10 ? headingCutoff : degrees
    }

    private static let calibrationMS: UInt32 = 3_000
    private static let sideThreshold = sin(3 * radians)
    private var upperEnd = 0
    private var referenceEnd = 0
    private(set) var reading = PoseReading()
    private var boot: UInt32?
    private var stamp: UInt32 = 0
    private var received = 0.0
    private var samples = 0
    private var since: UInt32 = 0
    private var meanA = Vec.zero, bias = Vec.zero
    private var up = Vec.zero, ref = Vec.zero, previousRate = Vec.zero
    private var quietRate = Vec.zero
    private var aligned = false
    private(set) var calibrating = false
    private var priorBias: Vec?
    private var zero: Double?
    private var dynamic = false
    private var lost = false

    mutating func reset() { self = Attitude() }

    private mutating func invalidate(_ state: String) {
        let wasTracking = lost || zero != nil || calibrating
        reset()
        lost = wasTracking
        reading.state = state
    }

    private var fresh: Bool { ProcessInfo.processInfo.systemUptime - received < 0.16 }

    // Always learn a fresh three-axis bias *after* the click. No serial writes.
    mutating func beginCalibration() -> Bool {
        guard reading.canZero, fresh, !calibrating else { return false }
        priorBias = aligned ? bias : nil
        aligned = false; calibrating = true; samples = 0
        // A level re-zero keeps the last unambiguous end, just as on Jetson.
        zero = nil; referenceEnd = 0; dynamic = false; lost = false
        quietRate = .zero
        reading = PoseReading(calibrationLeft: 3, state: "CALIBRATING")
        return true
    }

    mutating func cancelCalibration() {
        if calibrating { reset() }
    }

    mutating func update(_ f: Frame) {
        guard f.imu else { invalidate("NO IMU"); return }
        let a = Vec(f.data[0], f.data[1], f.data[2])
        let g = Vec(f.data[3], f.data[4], f.data[5])
        let gravity = a.length
        guard abs(g.x) < 1900, abs(g.y) < 1900, abs(g.z) < 1900 else {
            invalidate("DISTURBED")
            return
        }
        let now = ProcessInfo.processInfo.systemUptime
        let elapsed = f.ms &- stamp
        if let boot {
            if f.boot != boot || elapsed > 120 || now - received > 0.25 {
                invalidate("DISTURBED")
            } else if elapsed == 0 {
                return
            }
        }
        boot = f.boot
        stamp = f.ms
        received = now
        let quietCandidate = f.idle && gravity > 0.94 && gravity < 1.06
        if !aligned {
            align(a, g, quiet: quietCandidate)
            return
        }

        // During free fall and impact acceleration is not a gravity reference.
        // Keep integrating all valid gyro samples until a quiet landing.
        let dt = Double(elapsed) * 0.001
        let rate = g - bias
        let delta = (previousRate + rate) * (-0.5 * Self.radians * dt)
        previousRate = rate
        let theta = delta.length
        let s = theta > 1e-6 ? sin(theta)/theta : 1
        let c = theta > 1e-6 ? (1 - cos(theta))/(theta*theta) : 0.5
        func rotate(_ v: Vec) -> Vec {
            let w = delta.cross(v)
            return v + w * s + delta.cross(w) * c
        }
        up = rotate(up).unit
        ref = rotate(ref)

        let moving = rate.length >= 1.1
        quietRate = moving ? .zero : quietRate + (rate - quietRate) * (dt / (0.1 + dt))
        if gravity <= 0.40 || gravity >= 1.75 { dynamic = true }
        if !quietCandidate || moving || quietRate.length >= 0.55 || (a - meanA).length > 0.03 {
            since = stamp
            meanA = a
        }
        let still = quietCandidate && stamp &- since >= 550
        if still {
            let measured = a.unit
            guard up.dot(measured) >= 0.97 else { invalidate("DISTURBED"); return }
            let corrected = (up + (measured - up) * (dt / (0.16 + dt))).unit
            ref = ref.transported(from: up, to: corrected)
            up = corrected
            dynamic = false
        }
        ref = (ref - up * ref.dot(up)).unit
        publish(still: still)
    }

    private mutating func align(_ a: Vec, _ g: Vec, quiet: Bool) {
        let duration: UInt32 = calibrating ? Self.calibrationMS : 2_000
        let acceptable = quiet && g.length <= 3
        let vertical = acceptable && Self.elevationDegrees(a.unit) >= Self.headingCutoff
        let state = calibrating ? (vertical ? "LOWER NOSE" : "CALIBRATING") : (lost ? "SIGNAL LOST" : "WARMING UP")
        let interrupted = samples > 0 && ((a - meanA).length > 0.03 || (g - bias).length > 1.1)
        reading = PoseReading(calibrationLeft: calibrating ? Double(duration)*0.001 : nil,
                              state: state, canZero: !calibrating && !lost && !interrupted && acceptable && !vertical)
        guard acceptable, !(calibrating && vertical) else { samples = 0; return }
        if let priorBias, (g - priorBias).length >= 1.2 { samples = 0; return }
        if samples == 0 || interrupted {
            meanA = a; bias = g; since = stamp; samples = 1
        } else {
            samples += 1
            meanA += (a - meanA) / Double(samples)
            bias += (g - bias) / Double(samples)
        }
        if let priorBias, samples >= 8, (bias-priorBias).length > 0.55 { samples = 0; return }
        let age = stamp &- since
        // Also require enough distinct reports; a gap is not a stationary sample.
        let progress = min(age, UInt32(samples-1) * 55, duration)
        if calibrating { reading.calibrationLeft = Double(duration-progress)*0.001 }
        guard progress == duration else { return }
        // Even individually valid samples may average to a vertical axis.
        if calibrating && Self.elevationDegrees(meanA.unit) >= Self.headingCutoff {
            samples = 0
            reading.calibrationLeft = Double(duration) * 0.001
            reading.state = "LOWER NOSE"
            return
        }
        up = meanA.unit
        let seed = abs(up.x) < 0.8 ? Vec(1,0,0) : Vec(0,1,0)
        ref = (seed - up * seed.dot(up)).unit
        previousRate = g - bias
        aligned = true
        if calibrating {
            zero = bearing()
            // The user may have switched ends while waiting for a steady pose.
            referenceEnd = abs(up.z) >= Self.sideThreshold ? (up.z > 0 ? 1 : -1) : upperEnd
            calibrating = false
            priorBias = nil
        }
        publish(still: true)
    }

    // ref × up points right, so clockwise turns viewed from above are positive.
    private func bearing() -> Double {
        atan2(ref.cross(up).z, ref.z) / Self.radians
    }

    private mutating func publish(still: Bool) {
        let elevation = Self.elevationDegrees(up)
        reading = PoseReading(elevation: elevation, state: lost ? "RECALIBRATE" : "READY",
                              canZero: still, gyroOnly: dynamic)
        // Keep the last reliable sign near level. After a horizontal zero the
        // first rise identifies the reference end as well as the current end.
        if abs(up.z) >= Self.sideThreshold {
            upperEnd = up.z > 0 ? 1 : -1
            if zero != nil && referenceEnd == 0 { referenceEnd = upperEnd }
        }
        if elevation >= Self.headingCutoff {
            reading.state = "VERTICAL"; reading.canZero = false
            return
        }
        guard let zero else { return }
        let turn = bearing() - zero + (upperEnd == referenceEnd ? 0 : 180)
        reading.heading = (turn + 540).truncatingRemainder(dividingBy: 360) - 180
        reading.state = dynamic ? "GYRO ONLY" : (still ? "STEADY" : "TRACKING")
    }
}
