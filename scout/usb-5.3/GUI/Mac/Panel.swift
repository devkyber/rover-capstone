import AppKit

final class Panel: NSView {
    override var isFlipped:Bool {true}
    override var isOpaque:Bool {true}
    let starts=[Key(R(x:40,y:442,width:175,height:46),"Start","play.fill",.dark),
                Key(R(x:458,y:442,width:175,height:46),"Start","play.fill",.dark)]
    let stops=[Key(R(x:227,y:442,width:175,height:46),"Stop","stop.fill",.outline,true),
               Key(R(x:645,y:442,width:175,height:46),"Stop","stop.fill",.outline,true)]
    let servoKeys:[Key]=ServoPosition.allCases.enumerated().map { i,p in
        let gap:CGFloat=10, count=CGFloat(ServoPosition.allCases.count)
        let width=(362-gap*(count-1))/count
        let key=Key(R(x:458+CGFloat(i)*(width+gap),y:576,width:width,height:60),p.label,"",.dark)
        key.setAccessibilityLabel("Servo "+p.label)
        key.position=p
        return key
    }
    let all=Key(R(x:1168,y:770,width:252,height:48),"Stop all   ·   Space","stop.circle.fill",.dark,true)
    let retry=Key(R(x:1177,y:17,width:145,height:32),"Reconnect","arrow.clockwise",.header)
    let close=Key(R(x:1387,y:17,width:33,height:32),"","xmark",.header)
    let mini=Key(R(x:1345,y:17,width:33,height:32),"","minus",.header)
    let zeroKey=Key(R(x:640,y:689,width:180,height:46),"Calibration","",.dark)
    let modelKey=Key(R(x:1296,y:99,width:104,height:36),"Model","slider.horizontal.3",.outline)
    let efficiencyField=Panel.numberField(1181, String(FlightModel.defaultConversionPercent), "Energy converted to motion in percent")
    var session=FlightSession()
    var editingModel=false
    var orbit=0.0, cameraPitch=26.0
    private var dragAt:P?
    var pose=PoseReading()
    var f:Frame?
    var leases=Leases()
    var traces=[Trace(0.04),Trace(0.04),Trace(0.04),Trace(5),Trace(5),Trace(5),Trace(0.2)]
    var port=""
    var message="Looking for the controller."
    var preview=false
    var live=false
    var interlock=false
    init(){
        super.init(frame:R(x:0,y:0,width:1440,height:838))
        for key in starts+stops+servoKeys+[all,retry,mini,close,zeroKey,modelKey]{ addSubview(key) }
        for (i,motor) in ["wheel","loading"].enumerated(){
            starts[i].setAccessibilityLabel("Start \(motor) motor")
            stops[i].setAccessibilityLabel("Stop \(motor) motor")
        }
        addSubview(efficiencyField)
        efficiencyField.toolTip="Estimated percentage of stored energy converted to motion."
        modelKey.action={[weak self] in
            guard let s=self else{return}
            s.window?.makeFirstResponder(nil)
            if s.editingModel && s.model.issue != nil { NSSound.beep();return }
            s.editingModel.toggle();s.refresh()
        }
        modelKey.toolTip="View fixed mass and adjust estimated energy conversion."
        servoKeys.first{$0.position == .lock}?.toolTip="Lock 80° sets the current position to 0 mm after a complete pulse and a steady encoder."
        close.setAccessibilityLabel("Close")
        mini.setAccessibilityLabel("Minimize")
        refresh()
    }
    required init?(coder:NSCoder){fatalError()}
    override func mouseDown(with e:NSEvent){
        let p=convert(e.locationInWindow,from:nil)
        if p.y<66{window?.performDrag(with:e);return}
        window?.makeFirstResponder(nil)
        if Self.plot.contains(p){
            if e.clickCount==2 {orbit=0;cameraPitch=26;needsDisplay=true}
            else {dragAt=p}
        }
    }
    override func mouseDragged(with e:NSEvent){
        guard let start=dragAt else{return}
        let p=convert(e.locationInWindow,from:nil)
        orbit=(orbit+Double(p.x-start.x)*0.009).truncatingRemainder(dividingBy:2 * .pi)
        cameraPitch=min(85,max(8,cameraPitch+Double(p.y-start.y)*0.34))
        dragAt=p;needsDisplay=true
    }
    override func mouseUp(with e:NSEvent){
        dragAt=nil
    }
    func clear(){
        for i in traces.indices {traces[i].clear()}
        f=nil;live=false
        pose=PoseReading()
    }
    func add(_ next:Frame){
        f=next
        for i in 0..<6{
            if next.imu{traces[i].append(next.data[i])}else{traces[i].clear()}
        }
        traces[6].append(Double(next.mv)/1000.0)
    }
    func refresh(){
        // Calibration is local. Only board telemetry establishes the encoder reference.
        let canCalibrate=live && !interlock && !leases.active && f?.idle==true
        let pending=pose.calibrationLeft != nil
        modelKey.label=editingModel ? "Done" : "Model"
        modelKey.symbol=editingModel ? "" : "slider.horizontal.3"
        modelKey.enabled=(!live || (f?.idle==true && !leases.active)) && !pending
        efficiencyField.isHidden = !editingModel
        efficiencyField.isEnabled = editingModel && modelKey.enabled
        zeroKey.label=pending ? "Cancel" : "Calibration"
        zeroKey.enabled=canCalibrate && !editingModel && (pose.canZero || pending)
        let ok=live && !editingModel && !interlock && f?.ok==true && !pending
        for (i,axis) in [Axis.wheel,Axis.loading].enumerated(){
            starts[i].enabled=ok && !leases.engaged(axis) && !leases.engaged(.servo) && f?.ids[i]==0 && f?.ids[2]==0
            stops[i].enabled=live
        }
        for key in servoKeys{
            key.enabled=ok && !leases.active && f?.idle==true
            key.activePulse=live && f?.angle==key.position?.rawValue && leases.servoTarget==key.position
        }
        all.enabled=live
        let target = live ? "Disconnect":"Reconnect"
        if retry.label != target{retry.symbol=live ? "cable.connector":"arrow.clockwise";retry.label=target}
        needsDisplay=true
    }
    func badge(_ label:String,_ x:CGFloat,_ y:CGFloat,_ active:Bool,_ width:CGFloat=86){
        rect(R(x:x-width,y:y,width:width,height:25),active ? black:canvas,12.5)
        let ink=active ? paper:mid
        let s=NSAttributedString(string:label,attributes:[.font:NSFont.systemFont(ofSize:12,weight:.semibold),.foregroundColor:ink])
        s.draw(at:P(x:round(x-(width+s.size().width)/2),y:y+5))
    }
    private func header(){
        rect(R(x:0,y:0,width:bounds.width,height:66),black)
        let mark=NSBezierPath()
        for (index,p) in [P(x:24,y:42),P(x:33,y:42),P(x:41,y:24),P(x:48,y:42),P(x:58,y:42)].enumerated(){
            if index==0{mark.move(to:p)}else{mark.line(to:p)}
        }
        mark.lineWidth=3.5;mark.lineJoinStyle = .round;mark.lineCapStyle = .round
        paper.setStroke();mark.stroke()
        text("JUMPER",72,20,20,.bold,paper,spacing:1.2)
        text("V22",176,22,17,.medium,gray(192))
        line(225,23,225,43,gray(85))
        text("USB  /  Scout flight",243,23,15,.medium,paper)
        disk(850,33,4.5,paper)
        if !live{disk(850,33,3,black)}
        text(preview ? "Preview" : live ? "Connected":"Offline",864,24,14,.semibold,paper)
        let style=NSMutableParagraphStyle()
        style.alignment = .right
        style.lineBreakMode = .byTruncatingMiddle
        (port as NSString).draw(in:R(x:960,y:25,width:203,height:20),
            withAttributes:[.font:NSFont.systemFont(ofSize:13),.foregroundColor:gray(192),.paragraphStyle:style])
        line(1331,22,1331,44,gray(80))
    }
    private func motor(_ index:Int){
        let x=20+418*CGFloat(index)
        rect(R(x:x+0.5,y:304.5,width:401,height:203),paper,14,hair)
        text(index==0 ? "Wheel motor":"Loading motor",x+20,322,20,.semibold)
        if index==1, let sample=f?.jump, sample.total==nil, session.flight != nil {
            text(FlightSession.lockHint,x+169,327,12,.medium,mid)
        } else {
            text(index==0 ? "J1008  ·  100%" : "J1006  ·  100%",x+180,327,12,.medium,mid)
        }
        let e=leases.entries[index]
        let moving=(f?.ids[index] ?? 0) != 0
        let waiting=e.id != 0 && !moving
        let state = !live ? "Offline" : e.stopping || (moving && interlock) ? "Stopping" : moving ? "Running" : waiting ? "Starting" : "Stopped"
        badge(state,x+382,322,moving,index==1 ? 84 : 86)
        line(x+20,363.5,x+382,363.5)
        let continuous=index==1 && f?.jump != nil
        let value:String
        if continuous, let sample=f?.jump {
            value=String(sample.total ?? sample.raw)
        } else {value=waiting && !e.stopping ? "0" : f.map{String($0.counts[index])} ?? "—"}
        let compact=value.count>9
        text(value,x+20,compact ? 382:378,compact ? 27:38,.semibold,black,false,true)
        let length = continuous ? session.currentMM : nil
        let label = continuous ? (length==nil ? "Raw counts":"Total counts") : "Encoder counts"
        text(label,x+382,(live && moving) || length != nil ? 378:392,14,.medium,mid,true)
        if let mm=length {
            text(String(format:"%.1f mm",mm),x+382,401,14,.semibold,black,true,true)
        }
        if let frame=f,moving{
            text(String(format:"%.1f s left",Double(frame.left[index])/1000),x+(length==nil ? 382:285),401,13,.semibold,mid,true,true)
        }
    }
    // Always visible, independently of the 3D camera and release snapshots.
    static let imuCard=R(x:856.5,y:524.5,width:563,height:227)
    private func imu(){
        rect(Self.imuCard,paper,14,hair)
        text("IMU traces",876,541,20,.semibold)
        text(preview ? "Simulated" : f?.imu==true ? "Live  ·  5 s" : "No signal",1400,546,13,.medium,mid,true)
        line(876,577.5,1400,577.5)
        line(1138.5,593,1138.5,732)
        for group in 0..<2{
            let x:CGFloat=group==0 ? 876 : 1155
            text(group==0 ? "Acceleration" : "Angular velocity",x,590,14,.semibold)
            text(group==0 ? "g" : "°/s",x+244,590,14,.medium,mid,true)
            for row in 0..<3{
                let y=CGFloat(618+42*row)
                let i=group*3+row
                rect(R(x:x,y:y,width:24,height:24),canvas,6)
                text(["X","Y","Z"][row],x+7,y+4,13,.semibold)
                var value="—"
                if let f=f,f.imu {value=String(format:group==0 ? "%.3f":"%.1f",f.data[i])}
                text(value,x+96,y+2,value.count>7 ? 12:16,.medium,black,true,true)
                traces[i].plot(R(x:x+111,y:y+1,width:130,height:22))
            }
        }
    }
    private func side(){
        rect(R(x:20.5,y:524.5,width:401,height:131),paper,14,hair)
        text("Supply voltage",40,541,20,.semibold)
        text("XT30",402,546,12,.medium,mid,true)
        let voltage=f.map{String(format:"%.2f V",Double($0.mv)/1000)} ?? "— V"
        text(voltage,40,584,34,.semibold,black,false,true)
        traces[6].plot(R(x:206,y:585,width:193,height:40))
        rect(R(x:438.5,y:524.5,width:401,height:131),paper,14,hair)
        text("Servo",458,541,20,.semibold)
        let target=f?.angle ?? 0
        text(target != 0 ? "Commanding \(target)°" : "J1004  ·  0.8 s pulse",820,546,12,.medium,mid,true)
    }
    override func draw(_ dirty:R){
        rect(bounds,canvas)
        header(); drawPose(); motor(0); motor(1); side();drawFlight()
        imu()
        text(message,24,772,15,.semibold)
        text("Unloaded tests only   ·   DC motors  100% PWM  /  15 s per run   ·   Switching apps stops all outputs",24,798,13,.medium,mid)
    }
    func capture() -> Data?{
        guard let image=bitmapImageRepForCachingDisplay(in:bounds) else{return nil}
        cacheDisplay(in:bounds,to:image)
        return image.representation(using:.png,properties:[:])
    }
}
