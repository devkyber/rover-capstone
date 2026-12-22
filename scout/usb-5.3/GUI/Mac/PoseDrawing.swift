import AppKit

extension Panel {
    func drawPose() {
        rect(R(x:20.5,y:84.5,width:819,height:203),paper,14,hair)
        line(430.5,104,430.5,268)
        dial(center:P(x:134,y:186),angle:pose.heading,elevation:false)
        dial(center:P(x:478,y:239),angle:pose.elevation,elevation:true)
        readout(255,"Heading","From 0° forward",pose.heading,direction, signed:true)
        readout(630,"Elevation","From horizontal",pose.elevation,inclination, signed:false)
        rect(R(x:20.5,y:672.5,width:819,height:79),paper,14,hair)
        badge(pose.state,162,699,pose.state=="STEADY" || pose.state=="TRACKING",122)
        let (title,hint)=referenceHint
        text(title,184,688,16,.semibold,black,false,true)
        text(hint,184,713,14,.regular,mid)
        if let left=pose.calibrationLeft {
            rect(R(x:184,y:739,width:430,height:4),hair,2)
            rect(R(x:184,y:739,width:430*max(0,min(1,1-left/3)),height:4),black,2)
        }
    }

    private var direction:String {
        guard let h=pose.heading else{return "Clockwise (+)"}
        if abs(h)<0.05 {return "Forward"}
        if abs(h)>=179.95 {return "Backward"}
        return h>0 ? "Right  ·  CW" : "Left  ·  CCW"
    }

    private var inclination:String {
        guard let e=pose.elevation else{return "0° to 90°"}
        if e < 3 {return "Near level"}
        return e >= Attitude.headingCutoff ? "Near vertical" : "0° flat  ·  90° upright"
    }

    private func readout(_ x:CGFloat,_ name:String,_ origin:String,_ angle:Double?,_ detail:String, signed:Bool) {
        let degrees=angle.map {
            abs($0)<0.05 ? "0.0°" : String(format:signed ? "%+.1f°" : "%.1f°",$0).replacingOccurrences(of:"-",with:"−")
        } ?? "—"
        text(name,x,117,21,.semibold)
        text(origin,x,145,14,.regular,mid)
        text(degrees,x,172,36,.semibold,black,false,true)
        text(detail,x,228,15,.semibold,mid,false,true)
    }

    private var referenceHint:(String,String) {
        if preview {return ("Simulated nose direction.","Reference controls are disabled in preview.")}
        if let remaining=pose.calibrationLeft {
            if pose.state=="LOWER NOSE" {return ("Lower the nose to continue.","Keep the jumper facing forward and still.")}
            return (String(format:"Hold still  ·  %.1f s",ceil(remaining*10)/10),
                    "Motion restarts the 3-second calibration.")
        }
        return stateHint
    }

    private var stateHint:(String,String) {
        switch pose.state {
        case "OFFLINE": return ("Waiting for telemetry.","Connect over USB to read the nose direction.")
        case "NO IMU": return ("No valid IMU sample.","Check the sensor and its connection.")
        case "WARMING UP": return ("Keep the jumper still.","Select Calibration to start tracking.")
        case "DISTURBED", "SIGNAL LOST", "RECALIBRATE": return ("Heading reference lost.","Hold still and select Calibration again.")
        case "READY": return ("Face forward and select Calibration.","Keep still for 3 seconds to set heading to 0°.")
        case "VERTICAL": return ("Heading hidden near vertical.","Tilt below \(Int(Attitude.headingCutoff))° to see heading.")
        case "GYRO ONLY": return ("Tracking with the gyroscope.","Tilt correction resumes once motion settles.")
        case "TRACKING","STEADY":
            return ("Tracking from your initial direction.",
                    "Heading can drift. Recalibrate as needed.")
        default: return ("No valid attitude.","Wait for a stable IMU sample.")
        }
    }

    private func dial(center:P,angle:Double?,elevation:Bool) {
        let radius:CGFloat=elevation ? 106 : 67
        // In the flipped view, positive heading turns right from up.
        // Positive elevation turns up from the right-facing horizon.
        func point(_ degrees:CGFloat,_ distance:CGFloat,_ offset:CGFloat=0)->P {
            let a=(elevation ? -degrees : degrees-90) * .pi / 180
            return P(x:center.x+distance*cos(a)-offset*sin(a),
                     y:center.y+distance*sin(a)+offset*cos(a))
        }
        func label(_ value:String,_ at:CGFloat) {
            let s=NSAttributedString(string:value,attributes:[
                .font:NSFont.systemFont(ofSize:12,weight:.semibold),.foregroundColor:mid])
            let p=point(at,radius+20)
            s.draw(at:P(x:round(p.x-s.size().width/2),y:round(p.y-s.size().height/2)))
        }
        let face=NSBezierPath()
        if elevation {
            face.move(to:center)
            face.appendArc(withCenter:center,radius:radius,startAngle:-90,endAngle:0,clockwise:false)
            face.close()
            label("90°",90);label("45°",45);label("0°",0)
        } else {
            face.appendOval(in:R(x:center.x-radius,y:center.y-radius,width:2*radius,height:2*radius))
            label("0°",0);label("+90°",90);label("180°",180);label("−90°",-90)
        }
        gray(248).setFill();face.fill()
        hair.setStroke();face.stroke()
        let guides=NSBezierPath()
        guides.move(to:P(x:center.x-(elevation ? 24:radius),y:center.y))
        guides.line(to:P(x:center.x+radius,y:center.y))
        if !elevation {
            guides.move(to:point(0,radius));guides.line(to:point(180,radius))
        }
        guides.setLineDash([3,3],count:2,phase:0)
        gray(elevation ? 165:202).setStroke();guides.stroke()
        for tick in stride(from:0,through:elevation ? 90:350,by:elevation ? 5:10) {
            let major=tick%(elevation ? 15:30)==0
            let inner=point(CGFloat(tick),radius-(major ? 10:4))
            let outer=point(CGFloat(tick),radius)
            line(inner.x,inner.y,outer.x,outer.y,major ? mid:gray(164),major ? 2:1)
        }
        guard let angle=angle,angle.isFinite else {
            disk(center.x,center.y,4.5,gray(165))
            disk(center.x,center.y,3.5,paper)
            return
        }
        let value=CGFloat(angle)
        if abs(value)>0.5 {
            let arc=NSBezierPath()
            let start:CGFloat=elevation ? 0 : -90
            let end=start+(elevation ? -value:value)
            arc.appendArc(withCenter:center,radius:radius,startAngle:start,endAngle:end,clockwise:end<start)
            arc.lineWidth=3;arc.lineCapStyle = .round
            black.setStroke();arc.stroke()
        }
        let needle=NSBezierPath()
        needle.move(to:point(value,radius-11))
        needle.line(to:point(value,3,10));needle.line(to:point(value,-14))
        needle.line(to:point(value,3,-10));needle.close()
        black.setFill();needle.fill()
        disk(center.x,center.y,3.25,paper)
    }
}
