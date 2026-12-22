import AppKit

final class BenchWindow:NSWindow{
    override var canBecomeKey:Bool{true}
    override var canBecomeMain:Bool{true}
}
final class Desktop:NSObject,NSApplicationDelegate,NSWindowDelegate{
    let demo=CommandLine.arguments.contains("--simulate")
    let capture=CommandLine.arguments.contains("--capture-ui")
    let panel=Panel()
    lazy var control=Controller(panel,SerialLink())
    var win:BenchWindow!
    var timer:Timer?
    var monitor:Any?
    var activity:NSObjectProtocol?
    var sampleCount=0
    var recent=[String]()
    var didCapture=false
    var temp:URL{FileManager.default.temporaryDirectory.appendingPathComponent("V22Pose_\(getpid())")}

    func record(_ line:String){
        guard capture && !didCapture else{return}
        sampleCount+=1
        recent.append(line)
        if sampleCount>=100{
            didCapture=true
            DispatchQueue.main.async{ [weak self] in
                guard let s=self,!s.control.leases.active,s.panel.live else{return}
                let path=s.temp
                let data=s.panel.capture()
                let report="state=\(s.panel.pose.state) live=\(s.panel.live) synced=\(s.control.inSync) calibration=\(s.panel.zeroKey.enabled) idle=\(s.panel.f?.idle == true)"
                let log=Data((s.recent.joined(separator:"\n")+"\n"+report+"\n").utf8)
                DispatchQueue.global(qos:.utility).async{
                    try? data?.write(to:path.appendingPathExtension("png"))
                    try? log.write(to:path.appendingPathExtension("log"))
                }
            }
        }
    }
    func preview(){
        panel.preview=true;panel.live=true;panel.port="Demo data"
        panel.showExample()
        panel.message="Simulated readings. No USB device connected."
        panel.refresh()
        if let png=panel.capture(){try! png.write(to:temp.appendingPathExtension("png"));print(temp.path+".png")}
        NSApp.terminate(nil)
    }
    func applicationDidFinishLaunching(_ n:Notification){
        // Keep every control visible on a smaller laptop display. NSView
        // converts input coordinates through the same bounds transform.
        let design=panel.bounds
        var frame=design
        if let screen=NSScreen.main?.visibleFrame,!demo {
            let scale=min(1,(screen.width-16)/design.width,(screen.height-16)/design.height)
            frame.size=NSSize(width:floor(design.width*scale),height:floor(design.height*scale))
        }
        win=BenchWindow(contentRect:frame,styleMask:[.borderless,.miniaturizable,.closable],backing:.buffered,defer:false)
        win.isReleasedWhenClosed=false;win.delegate=self;win.hasShadow=true;win.title="Jumper Attitude"
        win.isOpaque=false;win.backgroundColor = .clear
        let host=NSView(frame:frame)
        win.contentView=host;host.addSubview(panel)
        panel.frame=frame;panel.bounds=design;win.center()
        panel.wantsLayer=true;panel.layer?.cornerRadius=16;panel.layer?.masksToBounds=true
        if demo {preview();return}
        activity=ProcessInfo.processInfo.beginActivity(options:.userInitiatedAllowingIdleSystemSleep,reason:"Receive live USB sensor data")
        panel.close.action={[weak self] in self?.win.close()}
        panel.mini.action={[weak self] in self?.win.miniaturize(nil)}
        let bar=NSMenu(), appMenu=NSMenu(title:"Jumper Attitude")
        let entry=NSMenuItem()
        bar.addItem(entry);entry.submenu=appMenu
        appMenu.addItem(withTitle:"Minimize",action:#selector(NSWindow.miniaturize(_:)),keyEquivalent:"m")
        appMenu.addItem(withTitle:"Close",action:#selector(NSWindow.close),keyEquivalent:"w")
        appMenu.addItem(.separator())
        appMenu.addItem(withTitle:"Quit Jumper Attitude",action:#selector(NSApplication.terminate(_:)),keyEquivalent:"q")
        NSApp.mainMenu=bar
        monitor=NSEvent.addLocalMonitorForEvents(matching:.keyDown){[weak self] e in
            if e.keyCode==49 || e.keyCode==53{
                if !e.isARepeat{self?.control.halt()}
                return nil
            }
            return e
        }
        control.onSample={[weak self] in self?.record($0)}
        win.makeKeyAndOrderFront(nil);NSApp.activate(ignoringOtherApps:true)
        control.findPort(user:false)
        let poll=Timer(timeInterval:0.017,repeats:true){[weak self] _ in
            guard let s=self else{return}
            let on=NSApp.isActive && s.win.isKeyWindow && !s.win.isMiniaturized
            if s.control.foreground != on{s.control.setForeground(on)}
            s.control.tick()
        }
        timer=poll;RunLoop.main.add(poll,forMode:.common)
    }
    func windowDidResignKey(_ n:Notification){if !demo{control.setForeground(false)}}
    func applicationDidResignActive(_ n:Notification){if !demo{control.setForeground(false)}}
    func windowWillClose(_ n:Notification){if !demo{control.close("Closed.")}}
    func applicationShouldTerminateAfterLastWindowClosed(_ sender:NSApplication)->Bool{true}
    func applicationWillTerminate(_ n:Notification){
        timer?.invalidate()
        if let listener=monitor{NSEvent.removeMonitor(listener)}
        if !demo{control.close("Closed.")}
        if let token=activity{ProcessInfo.processInfo.endActivity(token)}
    }
}
let app=NSApplication.shared
let desktop=Desktop()
app.setActivationPolicy(desktop.demo ? .accessory:.regular)
app.delegate=desktop
app.run()
