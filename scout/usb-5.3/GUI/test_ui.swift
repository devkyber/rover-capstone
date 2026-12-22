// Standalone AppKit integration tests. Compile with -D BENCH_OFFLINE and
// Mac/{Drawing,Panel,Protocol,Controller}.swift. Do not include the app entry point.
// No windows, event posting, serial discovery, device access or physical motion.
import AppKit

#if BENCH_OFFLINE
// Satisfy Controller.findPort's references without linking any IOKit or POSIX serial code.
final class SerialLink {
    static func ports() -> [String] { fatalError("No hardware discovery in offline tests") }
    var isOpen:Bool { fatalError() }
    func connect(_ path:String) throws { fatalError() }
    func close() { fatalError() }
    func send(_ line:String) throws { fatalError() }
    func readLines() throws -> [String] { fatalError() }
}
#endif

private func check(_ condition: Bool, _ name: String, line: UInt = #line) {
    if !condition { fatalError("UI test line \(line) • \(name)") }
}

private final class MockTransport: Transport {
    enum Broken:Error { case unplugged }
    var isOpen=false
    var readError=false
    var writeError=false
    var queue=[String]()
    var sent=[String]()
    func connect(_ path:String) throws {
        check(path == "mock","unexpected port")
        isOpen=true
    }
    func close() { isOpen=false;queue=[] }
    func send(_ line:String) throws {
        guard isOpen && !writeError else {throw Broken.unplugged}
        sent.append(line)
    }
    func readLines() throws -> [String] {
        guard isOpen && !readError else {throw Broken.unplugged}
        defer {queue=[]}
        return queue
    }
}

@MainActor private final class Rig {
    let ui=Panel()
    let port=MockTransport()
    let c: Controller
    var ms=1000
    var servoOff:Bool {ui.servoKeys.count==4 && ui.servoKeys.allSatisfy{!$0.enabled}}
    var servoReady:Bool {ui.servoKeys.count==4 && ui.servoKeys.allSatisfy{$0.enabled}}
    init(ready:Bool=true) {
        c=Controller(ui,port)
        check(ui.window == nil && !ui.live && !ui.starts[0].enabled && servoOff,"offline controls")
        c.setForeground(true)
        c.connect("mock")
        if ready {
            report()
            check(!ui.starts[0].enabled,"first buffered frame must not enable motion")
            c.last=c.now-0.05;c.since=c.now-0.1
            report()
        }
    }
    func report(_ w:UInt32=0, _ l:UInt32=0, _ s:UInt32=0, mv:Int=7310, ok:Int=1,
                fault:Int=1, imu:Int=1, reason:String="IDLE", boot:Int=770, step:Int=50, angle:Int=0) {
        ms += step
        port.queue.append("V22B100L80 \(boot) \(ms) \(mv) \(ok) \(fault) \(reason) \(w) -14 \(w==0 ? 0:14600) \(l) 47 \(l==0 ? 0:14000) \(s) \(imu) 123 -901 400 -15 133 17 \(angle)")
        c.tick()
    }
    func click(_ button:Key) {
        check(button.enabled && button.action != nil,"enabled action for \(button.label)")
        button.action?()
    }
    func start(_ a:Axis)->UInt32 {
        precondition(a != .servo)
        return request(ui.starts[a.rawValue],code:a.code)
    }
    func request(_ key:Key,code:String)->UInt32 {
        let before=port.sent.count
        click(key)
        check(port.sent.count==before+1,"one output for one click")
        let fields=port.sent.last!.split(separator:" ")
        check(fields.count==4 && fields[0]==Substring(code) && fields[1]=="770" && Int(fields[2])==ms,"command framing")
        guard let id=UInt32(fields[3]),id != 0 else {fatalError("ID missing")}
        return id
    }
    func ackStop() {
        port.queue.append("ACK 0 STOP")
        report(reason:"STOP")
        check(!c.awaitingStop && !c.leases.active,"stop acknowledged and observed idle")
    }
    func renderInMemory() {
        // Exercise the panel's display formatting without creating an NSWindow.
        let bitmap=NSBitmapImageRep(bitmapDataPlanes:nil,pixelsWide:Int(ui.bounds.width),pixelsHigh:Int(ui.bounds.height),bitsPerSample:8,
            samplesPerPixel:4,hasAlpha:true,isPlanar:false,colorSpaceName:.deviceRGB,bytesPerRow:0,bitsPerPixel:0)!
        let ctx=NSGraphicsContext(bitmapImageRep:bitmap)!
        NSGraphicsContext.saveGraphicsState()
        NSGraphicsContext.current=ctx
        ui.draw(ui.bounds)
        NSGraphicsContext.restoreGraphicsState()
        check(ui.window == nil,"panel should remain offscreen")
    }
}

@main @MainActor struct ControllerUITests {
    static func controls() {
        let r=Rig()
        check(r.port.sent.isEmpty && r.ui.live && r.ui.starts.allSatisfy{$0.enabled},"no motion on connect")
        let wheel=r.start(.wheel)
        check(!r.ui.starts[0].enabled && r.ui.starts[1].enabled && r.servoOff,"independent starts")
        let loader=r.start(.loading)
        check(wheel != loader,"distinct IDs")
        r.c.beat=0
        r.report(wheel,loader)
        check(Set(r.port.sent.suffix(2)) == ["K 770 \(r.ms) \(wheel)", "K 770 \(r.ms) \(loader)"],"two independent keeps")
        check(r.ui.f?.counts == [-14,47] && r.ui.f?.left == [14600,14000],"per-motor count and duration")
        r.click(r.ui.stops[0])
        check(r.port.sent.last=="STOPW","wheel stop")
        let start=r.port.sent.count
        r.c.beat=0
        r.report(0,loader)
        check(Array(r.port.sent.dropFirst(start))==["K 770 \(r.ms) \(loader)"],"no keep for stopped wheel")
        check(r.ui.starts[0].enabled && !r.ui.starts[1].enabled && r.servoOff,"loader still running")
        r.click(r.ui.stops[1])
        check(r.port.sent.last=="STOPL","loader stop")
        r.report()
        check(r.servoReady,"servo keys available only when both motors stopped")
        r.click(r.ui.all)
        check(r.port.sent.last=="STOP" && r.servoOff,"stop-all interlock")
        r.ackStop()
        print("PASS simulated buttons, concurrent motors, stop each and stop all")
    }

    static func positions() {
        let r=Rig()
        let expected=[("P",170),("H",80),("R",110),("C",90)]
        check(r.servoReady && r.port.sent.isEmpty,"all four servo buttons available after sync")
        for (i,(op,deg)) in expected.enumerated() {
            let key=r.ui.servoKeys[i]
            check(key.label==["Pull 170°","Lock 80°","Release 110°","Center 90°"][i] && key.position?.rawValue==deg,"correct servo button label")
            check(key.superview===r.ui && r.ui.bounds.contains(key.frame),"button visible in panel")
            for other in r.ui.servoKeys where other !== key {
                check(!other.frame.intersects(key.frame),"distinct button targets")
            }
            r.report()
            let id=r.request(key,code:op)
            let n=r.port.sent.count
            check(r.servoOff && r.ui.starts.allSatisfy{!$0.enabled},"pending servo lockout")
            check(!r.ui.servoKeys.contains{$0.activePulse},"no indication before board confirmation")
            for other in r.ui.servoKeys {other.action?()}
            check(r.port.sent.count==n,"no extra request during pending command")
            r.c.beat=0
            r.report(0,0,id,reason:"SERVO",angle:deg)
            check(r.ui.f?.angle==deg && r.port.sent.last=="K 770 \(r.ms) \(id)","keep only matching angle")
            check(r.ui.servoKeys.filter{$0.activePulse}.map{$0.label} == [key.label],"only matching active button is indicated")
            check(r.ui.starts.allSatisfy{!$0.enabled} && r.servoOff,"servo excludes DC and other presets")
            check(r.ui.message.contains("\(deg)°"),"active command shown")
            r.renderInMemory()
            let count=r.port.sent.count
            r.report(reason:"DONE")
            check(r.servoReady && !r.c.leases.active && r.ui.f?.angle==0 && r.ui.starts.allSatisfy{$0.enabled},"servo completion")
            check(!r.ui.servoKeys.contains{$0.activePulse} && r.ui.message.contains(key.label) && r.ui.message.contains("feedback"),"completed command does not claim measured feedback")
            r.report()
            check(r.port.sent.count==count,"no automatic second command or keep after completion")
        }
        print("PASS independent P/170 H/80 R/110 C/90 actions, command display, exclusion and no automatic movement")
    }

    static func interruptedServo() {
        for (i,(op,deg)) in [("P",170),("H",80),("R",110),("C",90)].enumerated() {
            let r=Rig()
            let id=r.request(r.ui.servoKeys[i],code:op)
            r.report(0,0,id,reason:"SERVO",angle:deg)
            if i==0 {
                r.click(r.ui.all)
            } else if i==1 {
                r.c.setForeground(false)
                r.c.setForeground(true)
            } else {
                r.c.beat=0
                r.report(0,0,id,reason:"SERVO",angle:80)
            }
            check(r.port.sent.last=="STOP" && r.c.awaitingStop && !r.c.leases.active && r.servoOff,"stop all on click, focus loss or angle mismatch")
            let count=r.port.sent.count
            r.ackStop()
            r.report()
            check(r.servoReady && r.port.sent.count==count,"stop confirmed without replay")
        }
        let lost=Rig()
        let id=lost.request(lost.ui.servoKeys[2],code:"R")
        lost.report(0,0,id,reason:"SERVO",angle:110)
        lost.c.last=lost.c.now-0.30
        lost.c.tick()
        check(lost.port.sent.last=="STOP" && !lost.port.isOpen && lost.servoOff && lost.c.retryPath==nil,"stale servo stream closes without reconnect")
        print("PASS Stop all, focus change, unexpected servo angle and link timeout")
    }

    static func focus() {
        let r=Rig()
        let id=r.start(.loading)
        r.report(0,id)
        r.c.setForeground(false)
        check(r.port.sent.last=="STOP" && !r.c.leases.active && r.c.awaitingStop,"focus loss stops all")
        let n=r.port.sent.count
        r.c.setForeground(true)
        r.report(0,id)
        r.report()
        check(!r.ui.starts[1].enabled && r.port.sent.count==n,"idle alone does not acknowledge stop")
        r.ackStop()
        r.c.setForeground(false)
        r.report()
        check(!r.ui.starts[0].enabled && r.ui.message.contains("paused"),"inactive window interlock")
        r.ui.starts[0].action?()
        r.c.setForeground(true)
        r.report()
        check(r.port.sent.count==n && r.ui.starts[0].enabled,"foreground does not restart")
        print("PASS focus loss, stop confirmation and no restart")
    }

    static func display() {
        let r=Rig()
        check(r.ui.f?.data==[0.123,-0.901,0.4,-1.5,13.3,1.7] && r.ui.f?.mv==7310,"sensor and supply display data")
        r.renderInMemory()
        r.report(mv:7000,imu:0)
        check(r.ui.f?.imu==false && r.ui.message.contains("Low input") && !r.ui.starts[0].enabled && r.servoOff,"low voltage and missing IMU")
        r.renderInMemory()
        r.report(mv:8500)
        check(r.ui.message.contains("High input") && r.servoOff,"high voltage")
        r.report(fault:0)
        check(r.ui.message.contains("Driver fault") && !r.ui.starts[1].enabled && r.servoOff,"driver error")
        r.report()
        _=r.start(.loading)
        let count=r.port.sent.count
        r.report(ok:0,reason:"LSTALL")
        check(r.ui.message.contains("stalled") && !r.ui.starts[1].enabled && !r.c.leases.active,"stall latched")
        check(r.port.sent.count==count && r.ui.all.enabled,"no automatic reset of board fault")
        r.renderInMemory()
        r.click(r.ui.all)
        r.ackStop()
        check(r.ui.starts[1].enabled,"manual recovery")
        print("PASS offscreen sensor, missing IMU, power, driver, stall display and recovery")
    }

    static func timeouts() {
        let pending=Rig(ready:false)
        pending.c.since=pending.c.now-2
        pending.c.tick()
        check(!pending.port.isOpen && pending.ui.message.contains("No V22"),"handshake timeout")
        let r=Rig()
        let id=r.start(.wheel)
        r.report(id)
        r.c.last=r.c.now-0.18
        r.c.tick()
        check(r.port.sent.last=="STOP" && r.c.awaitingStop && !r.c.leases.active,"heartbeat timeout")
        r.c.stopTime=r.c.now-0.31
        r.c.tick()
        check(!r.port.isOpen && r.ui.message.contains("Stop not confirmed"),"stop timeout")
        let stalled=Rig()
        _=stalled.start(.loading)
        stalled.c.last=stalled.c.now-0.3
        stalled.report()
        check(!stalled.port.isOpen && !stalled.ui.live && stalled.port.sent.last=="STOP","stale buffered telemetry after UI suspension")
        let old=Rig()
        old.c.last=old.c.now-0.14
        old.ui.starts[0].action?()
        check(old.port.sent.isEmpty,"stale start inhibited")
        print("PASS handshake, telemetry, stop and start timeouts")
    }

    static func disconnect() {
        let oldLock=Rig(ready:false)
        oldLock.port.queue=["V22B100S 770 1070 7310 1 1 IDLE 0 0 0 0 0 0 0 1 123 -901 400 -15 133 17 0"]
        oldLock.c.tick()
        check(!oldLock.port.isOpen && oldLock.port.sent.isEmpty && oldLock.servoOff, "reject 70 degree firmware before sending any command")
        let previous=Rig(ready:false)
        previous.port.queue=["V22B100 770 1070 7310 1 1 IDLE 0 0 0 0 0 0 0 1 123 -901 400 -15 133 17 0"]
        previous.c.tick()
        check(!previous.port.isOpen && previous.port.sent.isEmpty && previous.servoOff,"older three-position firmware cannot accept a center request")
        let thirty=Rig(ready:false)
        thirty.port.queue=["V22B2 770 1070 7310 1 1 IDLE 0 0 0 0 0 0 0 1 123 -901 400 -15 133 17 0"]
        thirty.c.tick()
        check(!thirty.port.isOpen && thirty.port.sent.isEmpty && !thirty.ui.starts[0].enabled && thirty.servoOff, "reject 30% firmware without issuing commands")
        let legacy=Rig(ready:false)
        legacy.port.queue=["V22B 770 1070 7310 1 1 IDLE 0 0 0 0 0 0 0 1 123 -901 400 -15 133 17"]
        legacy.c.tick()
        check(legacy.servoOff && !legacy.port.isOpen && legacy.port.sent.isEmpty,"older firmware recognized without motion")
        let backlog=Rig()
        backlog.report(step:44000)
        check(backlog.port.isOpen && !backlog.ui.starts[0].enabled,"idle gap must inhibit controls")
        backlog.c.last=backlog.c.now-0.05;backlog.c.since=backlog.c.now-0.1
        backlog.report()
        check(backlog.ui.starts[0].enabled && backlog.port.sent.isEmpty,"passive resync after backlog")
        _=backlog.start(.loading)
        backlog.report(step:45000)
        check(!backlog.port.isOpen && backlog.port.sent.last=="STOP" && backlog.c.retryPath==nil,"never retry after an active gap")
        let r=Rig()
        _=r.start(.loading)
        r.click(r.ui.retry) // Already connected, so this must only disconnect.
        check(!r.port.isOpen && !r.ui.live && r.ui.f==nil && r.port.sent.last=="STOP","disconnect releases outputs")
        r.c.connect("mock")
        r.report()
        check(!r.c.leases.active && r.port.sent.count==2,"no replay on reconnect")
        r.port.readError=true
        r.c.tick()
        check(!r.ui.live && !r.port.isOpen && !r.ui.all.enabled,"read failure")
        let failed=Rig()
        failed.port.writeError=true
        failed.click(failed.ui.starts[1])
        check(!failed.port.isOpen && !failed.c.leases.active,"write failure")
        let invalid=Rig()
        invalid.port.queue=["V22B100L80 partial"]
        invalid.c.tick()
        check(!invalid.port.isOpen,"malformed telemetry")
        let reset=Rig()
        reset.report(boot:771)
        check(!reset.port.isOpen,"boot ID change")
        let backwards=Rig()
        backwards.report(step:-1)
        check(!backwards.port.isOpen,"stale timestamp")
        let wrong=Rig()
        wrong.report(785)
        check(wrong.c.awaitingStop && wrong.port.sent==["STOP"],"unowned motion stopped")
        print("PASS disconnect, no replay, link failures, malformed data, restart and stale board state")
    }

    static func flightPanel() {
        let r=Rig()
        func report(_ tail:String, lock:UInt32=0, reason:String="IDLE") {
            r.ms+=50
            let angle=lock==0 ? 0 : 80
            r.port.queue.append("V22B100L80 770 \(r.ms) 7300 1 1 \(reason) 0 1 0 0 9 0 \(lock) 1 0 707 707 0 0 0 \(angle) "+tail)
            r.c.tick()
        }
        check(!r.ui.subviews.compactMap{$0 as? Key}.contains{$0.label=="Zero load"},"no separate load reference button")
        for _ in 0..<55 { report("100 x 0 0 x 0") }
        check(r.ui.session.currentMM==nil && r.ui.session.notice==FlightSession.lockHint && r.port.sent.isEmpty,"no reference on boot")
        func lock(_ before:String,_ after:String) {
            let id=r.request(r.ui.servoKeys[1],code:"H")
            let initial=r.ui.session.currentMM
            for _ in 0..<15 {
                report(before,lock:id,reason:"SERVO")
                check(r.ui.session.currentMM==initial,"no local reset while Lock is active")
            }
            report(after,reason:"DONE")
            check(r.ui.session.currentMM==0,"reference received after pulse")
            check(r.port.sent.allSatisfy{$0.hasPrefix("H ") || $0.hasPrefix("K ")},"only Lock and heartbeats")
        }
        lock("100 x 0 0 x 0","100 0 0 0 x 0")
        let afterLock=r.port.sent.count
        for _ in 0..<12 {report("100 0 0 0 x 0")} // Require the normal 550 ms quiet interval.
        r.click(r.ui.zeroKey)
        for _ in 0..<61 { report("100 0 0 0 x 0") }
        report("263847 263747 0 0 x 1")
        check(abs((r.ui.session.flight?.distance ?? 0)-5.94040)<0.001,"preview with total, not segment")
        let labels=r.ui.plotReadings(r.ui.session.flight)
        check(labels.map{$0.0}==["Bearing","Elevation","Distance"] && labels[2].1=="5.94 m","in-plot launch and landing readouts")
        check(Panel.plot.maxY<Panel.imuCard.minY && r.ui.efficiencyField.isHidden,"separate fixed IMU panel and hidden settings")
        r.click(r.ui.modelKey)
        check(!r.ui.efficiencyField.isHidden && !r.ui.starts[0].enabled && r.servoOff,"model settings do not enable motion")
        check(FlightModel.massGrams==243.2 && r.ui.efficiencyField.stringValue=="63.1","fixed mass and initial conversion")
        r.ui.efficiencyField.stringValue="101"
        report("263847 263747 0 0 x 1")
        check(r.ui.session.flight==nil,"invalid efficiency hides the estimate")
        r.ui.efficiencyField.stringValue="40"
        report("263847 263747 0 0 x 1")
        check(abs((r.ui.session.flight?.distance ?? 0)-3.76571)<0.001,"editable energy conversion")
        r.ui.efficiencyField.stringValue="63.1"
        r.click(r.ui.modelKey)
        check(r.ui.efficiencyField.isHidden && r.servoReady,"restored controls")
        report("263847 263747 0 0 x 1")
        r.renderInMemory()
        let stamp=r.ms+20
        report("123 23 1 \(stamp) 263747 0")
        check(r.ui.session.flight?.id==1,"observed release")
        r.renderInMemory()
        check(r.ui.plotReadings(r.ui.session.flight)[2].1=="5.94 m" && r.port.sent.count==afterLock,"frozen plot and IMU are passive")
        check((r.ui.session.currentMM ?? 0)>0,"release cannot zero the offset")
        lock("123 23 1 \(stamp) 263747 0","123 0 1 \(stamp) 263747 0")
        check(r.ui.session.flight?.id==1 && r.ui.plotReadings(r.ui.session.flight)[2].1=="5.94 m","re-lock preserves release estimate")
        check(r.port.sent.filter{$0.hasPrefix("H ")}.count==2,"exactly two requested locks")
        print("PASS board-only Lock 80° reference, no separate zero command, preserved re-lock estimate, measured displacement, preview and frozen hop, simultaneous 3D and six IMU traces, hidden model settings")
    }

    static func attitudePanel() {
        let r=Rig()
        func observe(_ a:String="-1000 0 0",_ g:String="0 0 0",power:Bool=false) {
            r.ms+=50
            let supply=power ? "7300 1":"2200 0"
            r.port.queue=["V22B100L80 770 \(r.ms) \(supply) 1 IDLE 0 0 0 0 0 0 0 1 \(a) \(g) 0"]
            r.c.tick()
        }
        for _ in 0..<52 {observe()}
        check(r.ui.zeroKey.enabled && r.ui.pose.state=="READY","USB-only setup")
        check(r.ui.pose.heading==nil && r.ui.pose.elevation==0,"auto elevation before zero")
        check(r.servoOff && !r.ui.starts[0].enabled,"sensors independent of actuator power")
        check(r.ui.zeroKey.label=="Calibration","one-click calibration label")
        r.click(r.ui.zeroKey)
        check(r.ui.zeroKey.label=="Cancel" && r.ui.pose.calibrationLeft==3,"countdown start")
        observe(power:true)
        r.ui.starts[0].action?();r.ui.servoKeys[2].action?()
        check(r.servoOff && !r.ui.starts[0].enabled && r.port.sent.isEmpty,"no output during calibration")
        for _ in 0..<60 {observe()}
        check(r.ui.pose.heading==0 && r.ui.pose.elevation==0,"one click for both readings")
        r.click(r.ui.zeroKey)
        r.click(r.ui.zeroKey)
        for _ in 0..<48 {observe()}
        check(r.ui.pose.heading==nil && r.ui.zeroKey.label=="Calibration","cancel countdown")
        for _ in 0..<20 {observe("0 0 1000","0 -900 0")}
        for _ in 0..<22 {observe("0 0 1000")}
        check(abs((r.ui.pose.elevation ?? 0)-90)<0.1,"unsigned elevation at vertical")
        check(r.ui.pose.state=="VERTICAL" && !r.ui.zeroKey.enabled && r.ui.pose.heading==nil,"upright")
        r.renderInMemory()
        for _ in 0..<20 {observe("-1000 0 0","0 900 0")}
        for _ in 0..<22 {observe("-1000 0 0")}
        check(r.ui.zeroKey.enabled && !r.ui.starts[0].enabled && abs(r.ui.pose.elevation ?? 900)<0.1,"lower to horizon")
        r.click(r.ui.zeroKey)
        for _ in 0..<60 {observe("-1000 0 0")}
        check(r.ui.pose.heading==nil && r.ui.pose.calibrationLeft != nil,"countdown not complete")
        r.renderInMemory()
        observe("-1000 0 0")
        check(r.ui.pose.heading==0 && r.ui.pose.calibrationLeft==nil,"forward")
        for _ in 0..<20 {observe("-1000 0 0","450 0 0")}
        check(!r.ui.zeroKey.enabled,"motion blocks calibration")
        for _ in 0..<22 {observe("-1000 0 0")}
        check(abs((r.ui.pose.heading ?? 999)-45)<0.1 && r.ui.pose.state=="STEADY","right turn")
        for _ in 0..<350 {observe("-1000 0 0")}
        for _ in 0..<9 {observe("0 0 0","900 0 0")}
        observe("-4000 0 0","900 0 0")
        check(r.ui.pose.gyroOnly && !r.ui.zeroKey.enabled,"landing impact")
        for _ in 0..<15 {observe("-1000 0 0")}
        check(abs((r.ui.pose.heading ?? 999)-90)<0.1 && r.ui.pose.state=="STEADY","jump retains initial heading beyond 15s")
        r.renderInMemory()
        r.c.last=r.c.now-0.18;r.c.tick()
        check(r.ui.pose.heading==nil && r.ui.pose.elevation==nil && !r.ui.zeroKey.enabled,"stale display cleared")
        r.click(r.ui.retry)
        check(r.ui.pose.state=="OFFLINE","disconnect")
        r.c.connect("mock")
        observe("-1000 0 0")
        r.c.last=r.c.now-0.05;r.c.since=r.c.now-0.1
        for _ in 0..<50 {observe("-1000 0 0")}
        check(r.ui.pose.state=="READY" && r.ui.pose.elevation != nil && r.ui.pose.heading==nil,"elevation available without a stored axis")
        r.click(r.ui.zeroKey)
        r.c.setForeground(false);r.c.setForeground(true)
        for _ in 0..<70 {observe("-1000 0 0")}
        check(r.ui.pose.heading==nil && r.ui.pose.calibrationLeft==nil,"focus loss cancels calibration")
        r.click(r.ui.zeroKey)
        r.report(mv:2200,ok:0,imu:0)
        check(r.ui.pose.state=="NO IMU" && r.ui.pose.heading==nil && r.ui.pose.elevation==nil,"missing IMU")
        check(r.port.sent.isEmpty,"calibration and idle reconnect issue no commands")
        print("PASS USB-only one-click, pause, cancel, automatic upper end, 3 s calibration, +45° turn and +90° after simulated landing, stale data, reconnect, missing IMU, no writes")
    }
    static func main() {
        _=NSApplication.shared
        _=NSApp.setActivationPolicy(.prohibited)
        controls();positions();interruptedServo();focus();display();timeouts();disconnect();attitudePanel();flightPanel()
        check(!NSApp.windows.contains(where:{$0.isVisible}),"no displayed windows")
    }
}
