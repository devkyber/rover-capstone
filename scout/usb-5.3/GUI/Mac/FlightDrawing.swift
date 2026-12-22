import AppKit

extension Panel {
    static let plot=R(x:876,y:148,width:524,height:341)
    static func numberField(_ x:CGFloat,_ value:String,_ name:String)->NSTextField {
        let box=NSTextField(frame:R(x:x+6,y:105,width:84,height:25))
        box.isBezeled=false;box.drawsBackground=false;box.focusRingType = .none
        box.font = .monospacedDigitSystemFont(ofSize:17,weight:.semibold)
        box.appearance=NSAppearance(named:.aqua)
        box.textColor=black
        box.stringValue=value;box.setAccessibilityLabel(name)
        box.formatter=nil;box.maximumNumberOfLines=1
        return box
    }
    var model:FlightModel{
        func number(_ box:NSTextField)->Double?{
            Double(box.stringValue.trimmingCharacters(in:.whitespacesAndNewlines).replacingOccurrences(of:",",with:"."))
        }
        return FlightModel(efficiency:number(efficiencyField).map{$0/100})
    }
    func showExample(){
        for i in traces.indices { traces[i].clear() }
        for i in 0..<100{
            let a=Double(i)*0.2
            let d=[20+13*cos(a),707+14*sin(a),707+10*cos(a*2),35+18*sin(a*2),-4+12*cos(a*3),8+11*sin(a*1.3)]
            let row="V22B100L80 10 \(1000+50*i) \(7330+Int(23*cos(0.7*a))) 1 1 IDLE 0 1386 0 0 -458 0 0 1 "+d.map{String(Int($0))}.joined(separator:" ")+" 0"
            add(Frame(row)!)
        }
        pose=PoseReading(heading:32.0,elevation:45.0,state:"TRACKING")
        let counts=Int((350.0/CarbonCurve.mmPerCount).rounded())
        let line="V22B100L80 10 6200 7330 1 1 IDLE 0 1386 0 0 6200 0 0 1 0 707 707 0 0 0 0 \(counts) \(counts) 0 0 x 1"
        if let f=Frame(line){
            add(f)
            session.observe(f,pose:pose,model:model)
        }
    }
    func drawFlight(){
        rect(R(x:856.5,y:84.5,width:563,height:423),paper,14,hair)
        let hop=session.flight
        if editingModel {
            text("Fixed mass",876,108,14,.medium,mid)
            text("\(FlightModel.massGrams) g",966,105,17,.semibold,black,false,true)
            text("Conversion (%)",1062,108,14,.medium,mid)
            rect(R(x:1181,y:99,width:96,height:36),canvas,8,model.issue==nil ? hair:black)
        } else {
            text("3D trajectory",876,104,20,.semibold)
            let state=preview ? "SIMULATION" : (hop?.id.map{"JUMP  \($0)"} ?? (hop==nil ? "WAITING":"PREVIEW"))
            badge(state,1283,105,hop != nil,110)
        }
        drawGraph(hop)
    }

    // The end bearing and distance always refer to the calibration origin.
    // Current head angles stay on the left when a release freezes the plot.
    func plotReadings(_ hop:Hop?) -> [(String,String)] {
        func angle(_ n:Double?,signed:Bool)->String {
            guard let n, n.isFinite else{return "—"}
            if abs(n)<0.05 {return "0.0°"}
            return String(format:signed ? "%+.1f°" : "%.1f°",n).replacingOccurrences(of:"-",with:"−")
        }
        let dist=hop.map{String(format:$0.distance>=10000 ? "%.2g m":"%.2f m",$0.distance)} ?? "—"
        return [(hop==nil ? "Heading":"Bearing",angle(hop==nil ? pose.heading : hop?.bearing,signed:true)),
                ("Elevation",angle(hop?.el ?? pose.elevation,signed:false)),
                ("Distance",dist)]
    }

    private func plotHeader(_ hop:Hop?,in surface:R){
        let unit=surface.width/3
        for (index,entry) in plotReadings(hop).enumerated(){
            let x=surface.minX+unit*CGFloat(index)
            if index>0 {line(x,surface.minY+16,x,surface.minY+59,hair)}
            text(entry.0,x+19,surface.minY+10,13,.medium,mid)
            text(entry.1,x+19,surface.minY+29,entry.1.count>9 ? 20:25,.semibold,black,false,true)
        }
    }

    // Equal metric scales for forward, right and height. The camera rotates,
    // while the flight and the ground reference stay in calibrated coordinates.
    private func drawGraph(_ hop:Hop?){
        let surface=Self.plot
        rect(surface,gray(248),10,hair)
        plotHeader(hop,in:surface)
        let box=R(x:surface.minX,y:surface.minY+70,width:surface.width,height:surface.height-70)
        NSGraphicsContext.saveGraphicsState()
        defer{NSGraphicsContext.restoreGraphicsState()}
        NSBezierPath(roundedRect:surface,xRadius:10,yRadius:10).addClip()
        NSBezierPath(rect:box).addClip()
        let yaw=orbit+0.18, pitch=cameraPitch * .pi/180
        let co=cos(yaw),si=sin(yaw),s=sin(pitch),c=cos(pitch)
        func view(_ p:Point3)->P{
            P(x:p.x*co+p.y*si,y:s*(p.y*co-p.x*si)-c*p.z)
        }
        let origin=Point3.zero, start=hop?.start ?? origin, end=hop?.end ?? origin
        let size=max(hop==nil ? 1.5:0.15,hypot(start.x,start.y),hypot(end.x,end.y),hop?.height ?? 0)
        let decade=pow(10.0,floor(log10(size/6)))
        let step=[1.0,2,5,10].map{$0*decade}.first{$0>=size/6} ?? 10*decade
        let guide=size*0.3
        let fw=Point3(guide,0,0),rt=Point3(0,guide,0)
        var samples=[origin,fw,rt,-fw*0.25,-rt*0.25,start,end]
        if let h=hop {for i in 0...50{samples.append(h.point(Double(i)/50))}}
        let points=samples.map(view)
        let xs=points.map{$0.x},ys=points.map{$0.y}
        let l=xs.min()!,r=xs.max()!,b=ys.max()!,t=ys.min()!
        let scale=hop==nil ? 114.0 : min((box.width-138)/(r-l),(box.height-84)/(b-t))
        func project(_ q:Point3)->P {
            let a=view(q)
            return P(x:box.midX+(a.x-(r+l)*0.5)*scale,y:box.midY+3+(a.y-(t+b)*0.5)*scale)
        }
        func segment(_ a:Point3,_ b:Point3,_ color:NSColor,_ weight:CGFloat=1, dash:Bool=false){
            let path=NSBezierPath()
            path.move(to:project(a));path.line(to:project(b))
            if dash{path.setLineDash([4,4],count:2,phase:0)}
            color.setStroke();path.lineWidth=weight;path.stroke()
        }
        let gridExtent=min(28,max(8,Int(ceil(1.5*Double(box.width)/scale/step))))
        let span=Double(gridExtent)*step
        if step*scale>5 {
            for i in -gridExtent...gridExtent{
                let d=Double(i)*step
                segment(Point3(-span,d,0),Point3(span,d,0),gray(i==0 ? 186:230))
                segment(Point3(d,-span,0),Point3(d,span,0),gray(i==0 ? 186:230))
            }
        }
        func tag(_ label:String,_ q:P,_ dx:CGFloat,_ dy:CGFloat,_ dark:Bool=false){
            let width=(label as NSString).size(withAttributes:[.font:NSFont.systemFont(ofSize:11,weight:.semibold)]).width+14
            let x=max(box.minX+5,min(box.maxX-width-5,q.x+dx-width/2))
            let y=max(box.minY+4,min(box.maxY-24,q.y+dy-10))
            rect(R(x:x,y:y,width:width,height:20),dark ? black:paper,5)
            text(label,x+7,y+3,11,.semibold,dark ? paper:mid)
        }
        // Miniature axis triad remains legible for very short hops.
        let compass=P(x:box.minX+40,y:box.maxY-43)
        for (p,label) in [(Point3(1,0,0),"F"),(Point3(0,1,0),"R"),(Point3(0,0,1),"Z")]{
            let d=view(p)
            line(compass.x,compass.y,compass.x+27*d.x,compass.y+27*d.y,mid,1.4)
            text(label,compass.x+37*d.x-4,compass.y+37*d.y-6,10,.bold,mid)
        }
        disk(compass.x,compass.y,2.7,black)
        if editingModel,let issue=model.issue,hop != nil {
            tag(issue,P(x:box.midX,y:box.maxY-20),0,0,true)
        }
        guard let h=hop else{
            var notice = session.notice
            if !live {notice="Connect the scout to see a prediction."}
            else if editingModel,let issue=model.issue {notice=issue}
            else if notice==FlightSession.lockHint, let frame=f, frame.mv<3000 && !frame.ready {
                notice="USB only · "+notice
            }
            tag(notice,P(x:box.midX,y:box.midY),0,0)
            return
        }
        let peak=h.point(0.5)
        let p0=project(start),p1=project(end),o=project(origin)
        if start != origin {
            segment(origin,start,gray(132),1.5,dash:true)
            disk(o.x,o.y,4,black)
            if hypot(o.x-p1.x,o.y-p1.y)>68 && hypot(o.x-p0.x,o.y-p0.y)>68 {tag("Origin",o,-12,20)}
        }
        segment(start,end,gray(92),1.6,dash:true)
        segment(peak,Point3(peak.x,peak.y,0),gray(136),1.2,dash:true)
        // Draw the horizontal heading at the launch point.
        let r0=min(size*0.18,h.range*0.36)
        if r0*scale>9 {
            segment(start,start+Point3(1.42*r0,0,0),gray(122),1.4)
            let sweep=NSBezierPath()
            for n in 0...30{
                let a=h.az * .pi/180 * Double(n)/30.0
                let p=project(start+Point3(cos(a)*r0,sin(a)*r0,0))
                if n==0{sweep.move(to:p)}else{sweep.line(to:p)}
            }
            sweep.lineWidth=1.6;mid.setStroke();sweep.stroke()
        }
        // Show the takeoff elevation in the plane of the jump.
        let elevationRadius=min(size*0.12,h.range*0.30)
        if elevationRadius*scale>10 && h.el>4 {
            let dir=(end-start)/h.range
            let up=Point3(0,0,1)
            let arc=NSBezierPath()
            for i in 0...28 {
                let a=h.el * .pi/180 * Double(i)/28
                let p=project(start+(dir*cos(a)+up*sin(a))*elevationRadius)
                if i==0 {arc.move(to:p)} else {arc.line(to:p)}
            }
            mid.setStroke();arc.lineWidth=1.4;arc.stroke()
        }
        let path=NSBezierPath();path.move(to:p0)
        for k in 1...96 {path.line(to:project(h.point(Double(k)/96)))}
        paper.setStroke();path.lineWidth=6;path.stroke()
        black.setStroke();path.lineWidth=3;path.stroke()
        for n in [0.25,0.5,0.75] {
            let p=project(h.point(n));disk(p.x,p.y,3.6,black);disk(p.x,p.y,1.6,paper)
        }
        disk(p0.x,p0.y,5.5,black)
        for (d,c) in [(9.0,black),(7.0,paper),(4.0,black)]{disk(p1.x,p1.y,d,c)}
        let offset:CGFloat = p1.x>=p0.x ? 1:-1
        let launch=start == origin ? "Origin" : String(format:"Start  %+.1f°",h.az)
        let land=start == origin ? "Landing" : String(format:"Hop  %.2f m",h.range)
        let bottomLimit=box.maxY-41
        let beside = hypot(p1.x-p0.x,p1.y-p0.y)<86
        let p0dy:CGFloat=p0.y>bottomLimit ? -22:22
        let p1dy:CGFloat=beside ? -p0dy : (p1.y>bottomLimit ? -22:22)
        tag(launch,p0,-23*offset,p0dy)
        tag(land,p1,28*offset,p1dy,true)
    }
}
