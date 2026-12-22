import AppKit

protocol Transport:AnyObject{
    var isOpen: Bool {get}
    func connect(_ path:String) throws
    func close()
    func send(_ line:String) throws
    func readLines() throws -> [String]
}
extension SerialLink:Transport {}

final class Controller {
    let ui:Panel
    let link:Transport
    var leases=Leases()
    var foreground=false
    var path=""
    var since=0.0, last=0.0, beat=0.0
    var inSync=false, retryPath:String?, retryAt=0.0
    var awaitingStop=false, stopAck=false, stopTime=0.0
    var lastNote=""
    var onSample:((String)->Void)?
    private var pose=Attitude()
    var now:Double {ProcessInfo.processInfo.systemUptime}
    init(_ panel:Panel,_ transport:Transport){
        ui=panel;link=transport
        ui.zeroKey.action={[weak self] in self?.calibrate()}
        for (i,a) in [Axis.wheel,Axis.loading].enumerated(){
            ui.starts[i].action={[weak self] in self?.start(a)}
            ui.stops[i].action={[weak self] in self?.stop(a)}
        }
        for (key,position) in zip(ui.servoKeys,ServoPosition.allCases){
            key.action={[weak self] in self?.start(.servo,position:position)}
        }
        ui.all.action={[weak self] in self?.halt()}
        ui.retry.action={[weak self] in
            guard let self=self else{return}
            if self.link.isOpen {self.close("Disconnected. Select Reconnect to open USB.")}
            else {self.findPort(user:true)}
        }
    }
    func findPort(user:Bool){
        retryPath=nil
        let candidates=SerialLink.ports()
        guard !candidates.isEmpty else {close("Connect the V22 USB cable, then select Reconnect.");return}
        if candidates.count==1 {connect(candidates[0]);return}
        close("Multiple devices found. Select Reconnect to choose a USB port.")
        guard user else{return}
        let menu=NSMenu(title:"USB port")
        for path in candidates{
            let item=menu.addItem(withTitle:path,action:#selector(choose(_:)),keyEquivalent:"")
            item.target=self
        }
        menu.popUp(positioning:nil,at:NSPoint(x:ui.retry.frame.minX,y:ui.retry.frame.maxY+3),in:ui)
    }
    @objc func choose(_ item:NSMenuItem){connect(item.title)}
    func connect(_ port:String){
        guard !link.isOpen else{return}
        retryPath=nil;inSync=false
        do{
            try link.connect(port)
            clearPose()
            path=port;ui.port=port.replacingOccurrences(of:"/dev/cu.",with:"")
            since=now;last=0;beat=0;lastNote=""
            ui.message="Waiting for V22 Bench firmware."
            ui.refresh()
        }catch{close("Cannot open USB. Close other serial apps and select Reconnect.")}
    }
    func close(_ reason:String, rescan:Bool=false){
        let retry = rescan && !leases.active && !awaitingStop && ui.f?.idle==true
        retryPath=retry ? path:nil
        retryAt=now+1
        inSync=false
        if link.isOpen && (leases.active || ui.f?.idle==false){try? link.send("STOP")}
        link.close();leases.forget();awaitingStop=false;stopAck=false
        ui.port="";ui.message=reason;ui.clear();clearPose()
        update()
    }
    private func clearPose() {
        pose.reset();ui.pose=pose.reading
        ui.session=FlightSession()
    }
    private var canCalibrate:Bool {
        foreground && inSync && link.isOpen && ui.live && !awaitingStop &&
        !leases.active && ui.f?.idle==true && ui.f?.imu==true && now-last<0.13
    }
    private func calibrate(){
        guard canCalibrate,!ui.editingModel else{return}
        if pose.calibrating { pose.cancelCalibration() }
        else if !pose.beginCalibration() { return }
        ui.session.startFrame()
        update()
    }
    func output(_ command:String){
        do{try link.send(command)}
        catch{close("USB write failed. Check the board and reconnect.")}
    }
    func update(){
        ui.leases=leases
        ui.interlock=awaitingStop || !foreground || !inSync
        ui.pose=pose.reading
        if let f=ui.f {
            if f.mv<3000 && !f.ready && f.faultHigh && f.idle && f.imu && ["IDLE","STOP","POWER"].contains(f.reason) {
                ui.message="USB sensors live. Motor and servo controls are disabled at low voltage."
            }
            else if let blocked=f.blocked {ui.message=blocked}
            else if awaitingStop {ui.message="Stopping all outputs…"}
            else if !inSync {ui.message="Checking the live USB stream…"}
            else if !foreground {ui.message="Controls paused. Activate this window to run a test."}
            else if ui.editingModel {ui.message="Finish model settings to resume manual controls."}
            else if let pos=leases.servoTarget{
                ui.message = f.angle==pos.rawValue ? "Servo  ·  \(pos.label) command active." : "Requesting \(pos.label)…"
            }
            else if leases.active {ui.message="Reading motor encoders."}
            else if !lastNote.isEmpty{ui.message=lastNote}
            else if f.reason=="LIMIT" {ui.message="Time limit reached. Final encoder counts are shown."}
            else if f.reason=="DONE" {ui.message="Servo pulse complete. Position is not measured."}
            else {ui.message="Ready. Start runs the selected DC motor at 100% duty."}
        }
        ui.refresh()
    }
    func setForeground(_ visible:Bool){
        foreground=visible
        if !visible {pose.cancelCalibration()}
        if !visible && (leases.active || ui.f?.idle==false){halt()}
        update()
    }
    func start(_ a:Axis,position:ServoPosition?=nil){
        let t=now
        guard foreground,inSync,link.isOpen,ui.live,!awaitingStop,!ui.editingModel,!pose.calibrating,let f=ui.f,
              t-last<0.13,let line=leases.request(a,in:f,id:UInt32.random(in:1...UInt32.max),now:t,position:position) else{return}
        lastNote=""
        output(line);update()
    }
    func stop(_ a:Axis){
        guard ui.live && link.isOpen else{return}
        leases.stop(a,now:now)
        output(a.stop);update()
    }
    func halt(_ note:String="All outputs stopped."){
        pose.cancelCalibration()
        leases.forget()
        if link.isOpen && ui.f != nil{
            lastNote=note;awaitingStop=true;stopAck=false;stopTime=now
            output("STOP")
        }
        update()
    }
    func tick(){
        let t=now
        guard link.isOpen else{
            if let p=retryPath, t>=retryAt {
                retryAt=t+1.5
                if SerialLink.ports()==[p] {connect(p)}
            }
            return
        }
        if ui.f != nil && t-last>0.16 && ui.pose.state != "OFFLINE" {
            clearPose();ui.refresh()
        }
        // Drop buffered data after a suspended UI instead of sustaining an old run.
        if ui.f != nil && t-last>0.25 {
            if leases.active || ui.f?.idle==false || awaitingStop {
                close("USB data timed out. Check power and reconnect.");return
            }
            if t-last>1.5 {close("USB data interrupted. Waiting for the board.",rescan:true);return}
            if inSync {
                inSync=false;since=t;ui.message="Waiting for fresh USB data…";ui.interlock=true
                ui.refresh()
            }
        }
        if awaitingStop && t-stopTime>0.30 {close("Stop not confirmed. Check motor power and USB.");return}
        do{
            let rows=try link.readLines()
            var changed=false
            for row in rows{
                if row.hasPrefix("ACK "){
                    if row=="ACK 0 STOP" && awaitingStop{stopAck=true}
                    if row.hasSuffix(" REJECT") && leases.active{
                        halt("Request rejected. Check the board before restarting.")
                    }
                    continue
                }
                guard let f=Frame(row) else{
                    if !ui.live && row.hasPrefix("V22B"){close("Firmware mismatch. This app requires V22B100L80 with Lock at 80°.");return}
                    if ui.live && row.hasPrefix("V22B"){close("Invalid controller data. Check USB and reconnect.");return}
                    continue
                }
                if let old=ui.f{
                    let d=f.ms &- old.ms
                    if f.boot != old.boot || d>Int32.max {close("Board restarted or stream interrupted. Reconnect to continue.");return}
                    if d==0{continue}
                    if d>250 {
                        guard !leases.active && !awaitingStop && old.idle && f.idle else{
                            close("Controller data interrupted. Check USB and reconnect.");return
                        }
                        // A USB bridge can still have buffered samples from before the app opened.
                        ui.clear();clearPose();inSync=false;since=t
                    }else if t-since>0.09 && t-last<0.16 && t-last>0.012{inSync=true}
                }
                last=t;ui.live=true;ui.add(f);changed=true
                if inSync {
                    pose.update(f)
                    ui.session.observe(f,pose:pose.reading,model:ui.model)
                }
                onSample?(row)
                if awaitingStop{
                    if f.idle && stopAck {awaitingStop=false}
                    continue
                }
                let completed=leases.entries[Axis.servo.rawValue].confirmed ? leases.servoTarget : nil
                if !f.ok && f.idle{
                    // Preserve a board-latched fault for inspection. Only an explicit Stop all clears it.
                    leases.forget();lastNote=""
                }else if !f.ok || !leases.observe(f,now:t) || (!foreground && !f.idle){
                    halt("Unexpected output state. Stopped for inspection.")
                    if !link.isOpen{return}
                }else if let position=completed,f.idle,f.reason=="DONE"{
                    lastNote="\(position.label) pulse complete. Angle feedback is unavailable."
                }
            }
            if !ui.live && t-since>1.75{close("No V22 Bench data. Check the firmware and USB port.");return}
            if leases.active && (t-last>0.16 || !foreground){halt("Stream interrupted. All outputs stopped.")}
            if changed{update()}
            if foreground && !awaitingStop && t-beat>=0.045 && t-last<0.115,
               let f=ui.f,leases.active{
                beat=t
                for line in leases.keep(f){try link.send(line)}
            }
        }catch{close("USB link lost. Check the board and select Reconnect.",rescan:true)}
    }
}
