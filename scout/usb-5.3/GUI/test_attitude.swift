// Offline. Build with Mac/Protocol.swift and Mac/Attitude.swift.
// An optional argument replays a stationary USB capture through the same parser.
import Foundation

private typealias V = SIMD3<Double>

private func check(_ value: Bool, _ description: String, line: UInt = #line) {
    if !value { fatalError("line \(line) • \(description)") }
}

private func near(_ value: Double?, _ expected: Double, _ tolerance: Double = 1e-7, line: UInt = #line) {
    check(abs((value ?? .nan) - expected) < tolerance, "\(String(describing: value)) vs \(expected)", line: line)
}

private struct Stream {
    var pose = Attitude()
    var ms: UInt32 = 0
    var reading: PoseReading { pose.reading }

    // Test trajectories use body X forward, Z up. Rotate to the sensor
    // frame so body X lies on PCB Z and body Z lies on PCB Y.
    private func sensor(_ v: V) -> V { V(v.y,v.z,v.x) }

    mutating func feed(_ n: Int = 1, up: V = V(0,0,1), dps: V = .zero,
                       dt: UInt32 = 50, boot: UInt32 = 507, imu: Bool = true, busy: Axis? = nil) {
        let a = sensor(up) * 1000
        let g = (sensor(dps) + V(-0.1, 0.3, -1.1)) * 10 // Fixed gyro bias
        let raw = [a.x,a.y,a.z,g.x,g.y,g.z].map { String(Int($0.rounded())) }.joined(separator: " ")
        let ids = "\(busy == .wheel ? 1 : 0) 0 0 \(busy == .loading ? 2 : 0) 0 0 \(busy == .servo ? 3 : 0)"
        for _ in 0..<n {
            ms &+= dt
            let line = "V22B100L80 \(boot) \(ms) 2195 0 1 IDLE \(ids) \(imu ? 1 : 0) \(raw) \(busy == .servo ? 80 : 0)"
            pose.update(Frame(line)!)
        }
    }

    mutating func align() {
        feed()
        check(reading.canZero && pose.beginCalibration(), "one click on first idle sample")
        near(reading.calibrationLeft, 3)
        feed(60)
        check(reading.heading == nil && pose.calibrating, "2.95 s is too short")
        near(reading.calibrationLeft, 0.05)
        feed()
        near(reading.heading, 0)
        check(!pose.calibrating && reading.state=="STEADY","automatic start after 3s")
    }

    mutating func blocked(_ at: UInt = #line) {
        check(!reading.canZero && !pose.beginCalibration(), "block calibration at \(at) [\(reading.state)]")
    }
}

@main struct AttitudeTests {
    static func mounting() {
        for sign in [-1.0,1.0] {
            for degrees in [0.0, 2, 20, 30, 45, 60, 79, 80, 81, 84, 84.9, 85.1, 90] {
                var v = Stream()
                v.blocked()
                let r = degrees * .pi / 180
                // Include roll. No manual teaching or configuration file.
                let gravity = V(sign*sin(r), 0.8*cos(r), 0.6*cos(r))
                v.feed(45,up:gravity)
                near(v.reading.elevation,degrees,0.06)
                check(v.reading.heading == nil, "need reference for heading")
                if degrees >= 85 {
                    check(v.reading.state == "VERTICAL","vertical")
                    v.blocked()
                    continue
                }
                check(v.pose.beginCalibration(),"one click")
                v.feed(61,up:gravity)
                near(v.reading.elevation,degrees,0.06)
                near(v.reading.heading,0)
                v.feed(20,up:gravity,dps:gravity * -110)
                v.blocked()
                v.feed(25,up:gravity)
                near(v.reading.heading,110,0.5)
                near(v.reading.elevation,degrees,0.06)
                v.pose.reset()
                check(v.reading.elevation == nil && v.reading.heading == nil,"clear angles")
            }
            var s = Stream()
            s.align()
            // Start level. First rise establishes which end was forward.
            func pitch(_ change:Double) {
                s.feed(20,up:.zero,dps:V(0,-change*sign,0))
                s.feed(up:.zero)
            }
            pitch(15)
            near(s.reading.elevation,15)
            near(s.reading.heading,0)
            pitch(-17)
            near(s.reading.elevation,2)
            near(s.reading.heading,0)
            pitch(4); pitch(-4)
            near(s.reading.heading,0)
            pitch(-8)
            near(s.reading.elevation,10)
            near(abs(s.reading.heading ?? .nan),180)
            pitch(20)
            near(s.reading.heading,0)
            pitch(-10)
            s.feed(32)
            check(s.pose.beginCalibration(), "re-zero level after confirmed rise")
            s.feed(61)
            near(s.reading.heading,0)
            pitch(-15)
            near(abs(s.reading.heading ?? .nan),180)
        }
        print("PASS both ends 0–90°, rolled pose, +110° turn, first rise, 3° hysteresis, 180° end swap, level re-zero")
    }

    static func geometry() {
        var s = Stream()
        s.align()
        s.feed(20, dps: V(0,0,90))
        near(s.reading.heading, -87.75) // half interval at onset
        s.feed()
        near(s.reading.heading, -90)
        s.feed(20, dps: V(0,0,110))
        s.feed(14)
        near(s.reading.heading, 160)
        check(s.pose.beginCalibration(), "re-zero")
        s.feed(61)
        s.feed(dps: V(0,0,-100), dt: 40)
        s.feed(dps: V(0,0,-100), dt: 100)
        s.feed(dt: 60)
        near(s.reading.heading, 15) // actual dt, including a dropped report
        let tilt = 5.0 * Double.pi / 180
        let inclined = V(sin(tilt), 0, cos(tilt))
        s.feed(up: inclined)
        s.blocked()
        s.feed(45, up: inclined)
        near(s.reading.elevation, 5, 0.05)
        near(s.reading.heading, 15)
        for sign in [-1.0, 1.0] {
            var v = Stream()
            v.align()
            // Carry a nonzero bearing through the entire vertical interval.
            v.feed(20, dps: V(0,0,-37))
            v.feed(15)
            near(v.reading.heading,37)
            var lastPitch = 0.0
            for pitch in [80.0, 84.9, 85.0, 85.1, 90.0, 85.0, 84.9, 80.0, 0.0] {
                v.feed(20, up:.zero, dps: V(0,(lastPitch-pitch)*sign,0))
                v.feed(up:.zero)
                lastPitch = pitch
                near(v.reading.elevation,pitch,1e-5)
                if pitch >= 85 {
                    check(v.reading.state == "VERTICAL" && v.reading.heading == nil &&
                          !v.pose.beginCalibration(), "inclusive 85° cutoff")
                } else {
                    near(v.reading.heading,37)
                }
            }
            v.feed(20)
            near(v.reading.heading,37)

            // Calibrating at 84.9° is allowed. A vertical sample restarts
            // the hold and a later change of upper end still zeros correctly.
            let a = 84.9 * Double.pi / 180
            let tilted = V(sign*sin(a), 0, cos(a))
            var u = Stream()
            u.feed(45, up:tilted)
            check(u.pose.beginCalibration(), "calibration below cutoff")
            u.feed(50, up:tilted)
            u.feed(up:V(sign,0,0))
            check(u.reading.state == "LOWER NOSE" && u.reading.heading == nil, "vertical interrupted hold")
            near(u.reading.calibrationLeft,3)
            u.feed(61, up:V(-tilted.x,0,tilted.z))
            near(u.reading.heading,0)
            near(u.reading.elevation,84.9,0.06)
        }
        print("PASS counterclockwise, wrap, irregular dt, tilt-only gravity correction")
        print("PASS both ends: +37° at 80/84.9°, hidden 85–90°, +37° on return, calibration below 85°")
    }

    static func continuity() {
        var s = Stream()
        s.ms = UInt32.max - 2_250
        s.align()
        s.feed(20, dps: V(0,0,-50))
        s.feed(1200)
        near(s.reading.heading, 50)
        near(s.reading.elevation, 0)
        // Pure yaw before, during and after flight. No second calibration.
        s.feed(9, up: .zero, dps: V(0,0,-90))
        check(s.reading.gyroOnly && !s.reading.canZero, "airborne")
        s.feed(up: V(0,0,5), dps: V(0,0,-90))
        check(s.reading.state == "GYRO ONLY", "landing impact")
        s.feed(15)
        near(s.reading.heading, 95)
        s.feed(1200)
        near(s.reading.heading, 95)
        check(s.reading.state=="STEADY", "recovered without zeroing")
        for event in 0..<6 {
            var v = s
            switch event {
            case 0: v.feed(imu: false)
            case 1: v.feed(dps: V(1950,0,0))
            case 2: v.feed(dt: 121)
            case 3: v.feed(boot: 508)
            case 4: v.feed(dt: .max)
            default: v.feed(13, up: V(1,0,0))
            }
            v.blocked()
            check(v.reading.heading == nil && v.reading.elevation == nil, "clear stale angles")
            v.feed(41)
            check(v.reading.state == "RECALIBRATE" && v.reading.heading == nil, "no stale zero after recovery")
        }
        Thread.sleep(forTimeInterval: 0.27)
        check(!s.pose.beginCalibration(), "no stale calibration")
        s.feed()
        check(s.reading.heading == nil, "host gap invalidates zero")
        print("PASS 120+ s without expiry, UInt32 rollover, +50° before jump, +95° after simulated landing, clipping and link faults")
    }

    static func motion() {
        var s = Stream()
        s.feed(50, dps: V(9,0,0))
        s.blocked()
        s.feed(50, up: V(0,0,1.2))
        s.blocked()
        for _ in 0..<25 {
            s.feed(up: V(0.1,0,0.995))
            s.feed(up: V(-0.1,0,0.995))
        }
        s.blocked()
        for axis in Axis.allCases {
            s.feed(50, busy: axis)
            s.blocked()
        }
        s.align()
        for axis in Axis.allCases {
            s.feed(busy: axis)
            s.blocked()
            s.feed(10)
            s.blocked()
            s.feed()
            check(s.reading.canZero, "quiet hold elapsed")
        }
        s.feed(20, dps: V(0,0,0.8))
        s.blocked()
        s.feed(20)
        check(s.pose.beginCalibration() && s.reading.heading == nil, "recalibration clears heading")
        print("PASS motion, idle interval, output status, slow sustained turn and recalibration")
    }

    static func oneClick() {
        var b = Stream()
        b.feed(50)
        check(b.pose.beginCalibration(), "automatic Z axis")
        b.feed(41)
        b.feed(1,dps: V(15,0,0))
        near(b.reading.calibrationLeft,3)
        b.feed(59)
        check(b.reading.heading == nil, "motion resets countdown")
        b.feed(2)
        near(b.reading.heading,0)
        near(b.reading.elevation,0)
        b.feed(20,dps: V(0,0,-90)); b.feed(14)
        near(b.reading.heading,90)
        b.feed(20,dps: V(0,30,0)); b.feed(1,up:V(-0.5,0,0.866))
        near(b.reading.heading,90,0.01)
        b.feed(18,up:V(-0.5,0,0.866))
        check(b.pose.beginCalibration(),"recalibrate")
        b.feed(20,up:V(-0.5,0,0.866))
        b.feed(imu:false)
        check(!b.pose.calibrating && b.reading.heading == nil,"loss aborts")
        print("PASS one-click heading and elevation, motion restarts calibration, tilt compensation, loss during calibration")
    }

    static func replay(_ path: String) throws {
        var pose = Attitude()
        var start: UInt32?, last: UInt32?, elapsed: UInt32?
        var n = 0, steady = 0
        for row in try String(contentsOfFile: path, encoding: .utf8).split(whereSeparator: \.isNewline) {
            guard let f = Frame(String(row)) else { continue }
            if let last, f.ms &- last > 120 { start = f.ms; elapsed = nil }
            if start == nil { start = f.ms }
            last = f.ms
            pose.update(f)
            n += 1
            if n == 1 {check(pose.beginCalibration(), "USB calibration")}
            if elapsed == nil && pose.reading.heading != nil { elapsed = f.ms &- start! }
            if pose.reading.state == "STEADY" { steady += 1 }
        }
        guard let elapsed, pose.reading.state == "STEADY", let heading = pose.reading.heading else {
            fatalError("Capture did not settle")
        }
        near(pose.reading.elevation,47.9,0.1)
        print("PASS replay \(n) frames, zero after \(elapsed) ms, \(steady) steady, final relative angle \(heading)°")
    }

    static func main() throws {
        mounting()
        geometry()
        continuity()
        motion()
        oneClick()
        for path in CommandLine.arguments.dropFirst() { try replay(path) }
    }
}
