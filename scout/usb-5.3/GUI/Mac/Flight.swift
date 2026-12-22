import Foundation

// Six battens together. Never multiply table values by six again.
struct CarbonCurve {
    private let rows:[(Double,Double)]
    static let mmPerCount = Double.pi * 5 / 11836.92
    static let shared:CarbonCurve? = {
        guard let url = Bundle.main.url(forResource:"energy", withExtension:"csv") else{return nil}
        return CarbonCurve(url)
    }()
    init?(_ url:URL) {
        guard let text=try? String(contentsOf:url, encoding:.utf8) else{return nil}
        let lines=text.split(whereSeparator:\.isNewline)
        guard lines.first=="deformation_mm,end_gap_mm,input_energy_6_battens_J" else{return nil}
        var table=[(Double,Double)]()
        for line in lines.dropFirst(){
            let f=line.split(separator:",",omittingEmptySubsequences:false)
            guard f.count==3,let mm=Double(f[0]),let gap=Double(f[1]),let j=Double(f[2]),
                  mm.isFinite, gap.isFinite, gap>=0, j.isFinite, j>=(table.last?.1 ?? 0), mm>(table.last?.0 ?? -1),
                  abs(mm+gap-500)<1e-5 else{return nil}
            table.append((mm,j))
        }
        guard table.count==731, table.first?.0==0, table.first?.1==0,
              abs((table.last?.0 ?? 0)-370.4610566037736)<1e-8 else{return nil}
        rows=table
    }
    func joules(_ mm:Double)->Double? {
        guard mm>=0,mm<=rows[rows.count-1].0 else{return nil}
        var i=0,j=rows.count-1
        while j-i>1 {
            let m=(i+j)/2
            if rows[m].0<mm { i=m } else { j=m }
        }
        let (x0,e0)=rows[i],(x1,e1)=rows[j]
        return e0+(e1-e0)*(mm-x0)/(x1-x0)
    }
}

struct FlightModel {
    static let g = 9.80665
    static let massGrams = 243.2
    static let defaultConversionPercent = 63.1
    var efficiency:Double? = Self.defaultConversionPercent/100
    var issue:String? {
        guard let e=efficiency,e>0,e<=1 else{return "Set conversion above 0% and up to 100%."}
        return nil
    }
}

// Local coordinates in metres. X is calibrated forward, Y is right, Z is up.
typealias Point3 = SIMD3<Double>
struct Hop {
    let id:UInt32?
    let start:Point3, end:Point3
    let az:Double, el:Double
    let mm:Double, joules:Double, kinetic:Double
    let speed:Double, time:Double, height:Double
    var range:Double { hypot(end.x-start.x,end.y-start.y) }
    var distance:Double { hypot(end.x,end.y) }
    var bearing:Double? { distance>1e-6 ? atan2(end.y,end.x)*180/Double.pi : nil }
    func point(_ t:Double)->Point3 {
        start+(end-start)*t+Point3(0,0,4*height*t*(1-t))
    }
    init?(id:UInt32?,start:Point3,model:FlightModel,mm:Double,energy:Double,az:Double,el:Double) {
        guard model.issue==nil,let efficiency=model.efficiency,
              energy>0,el>0,el<Attitude.headingCutoff,abs(az)<=180 else{return nil}
        self.id=id;self.start=start;self.az=az;self.el=el
        self.mm=mm;joules=energy;kinetic=energy*efficiency
        let v=sqrt(2*kinetic/(FlightModel.massGrams/1000)), a=az * .pi/180, b=el * .pi/180
        let vz=v*sin(b), duration=2*vz/FlightModel.g
        let d=v*cos(b)*duration
        guard d.isFinite, duration.isFinite, d>0, d<1e8, duration<1e6 else{return nil}
        speed=v;time=duration;height=vz*vz/(2*FlightModel.g)
        end=start+Point3(d*cos(a),d*sin(a),0)
    }
}

// Only an observed firmware sequence edge can commit a prediction. An old
// counter received on reconnect, button-down or an ACK is never a new jump.
struct FlightSession {
    static let lockHint="Lock 80° sets 0 mm"
    private var lastID:UInt32?
    private var previous:(UInt32,PoseReading)?
    private var origin:Point3? = .zero
    private var failure:String?
    private(set) var flight:Hop?
    private(set) var notice="Connect the scout to see a prediction."
    private(set) var currentMM:Double?
    private(set) var currentJ:Double?
    private(set) var previousHop:Hop?
    mutating func startFrame(){
        origin = .zero; previous=nil; flight=nil; previousHop=nil; failure=nil
        notice="Hold still to set the forward direction."
    }
    mutating func observe(_ f:Frame, pose:PoseReading, model:FlightModel, curve:CarbonCurve? = CarbonCurve.shared) {
        flight=nil; currentMM=nil; currentJ=nil
        guard let j=f.jump else{
            self=FlightSession()
            notice="Update scout firmware for continuous load data."
            return
        }
        let before=previous
        previous=(f.ms,pose)
        let old=lastID
        lastID=j.id
        let event=old != nil && j.id != old
        currentMM=j.total.map{abs(Double($0))*CarbonCurve.mmPerCount}
        currentJ=currentMM.flatMap{curve?.joules($0)}
        func predict(_ counts:Int?,_ reading:PoseReading,_ initial:Point3,_ eventID:UInt32?)->(Hop?,String) {
            guard let curve else{return (nil,"Energy table is missing or invalid.")}
            guard let counts else{return (nil,Self.lockHint)}
            let mm=abs(Double(counts))*CarbonCurve.mmPerCount
            guard let j=curve.joules(mm) else{return (nil,"Outside the measured 0–370.46 mm range.")}
            guard j>0 else{return (nil,"No stored energy at this displacement.")}
            if let issue=model.issue{return (nil,issue)}
            guard let el=reading.elevation, el<Attitude.headingCutoff else{return (nil,"No reliable launch direction.")}
            guard let az=reading.heading else{return (nil,"Calibrate the forward direction first.")}
            guard let hop=Hop(id:eventID,start:initial,model:model,mm:mm,energy:j,az:az,el:el)
                else{return(nil,"Check that elevation is above 0°.")}
            return (hop,"")
        }
        if event,let old {
            var result:(Hop?,String)=(nil,"Release data incomplete.")
            let next=old==UInt32.max ? 1 : old+1
            if j.id==next, let (stamp,p)=before, j.ms &- stamp <= 125,
               f.ms &- j.ms <= 125, f.ms &- stamp <= 125, let start=origin {
                result=predict(j.captured,p,start,j.id)
            }
            previousHop=result.0; origin=result.0?.end
            if result.0==nil {failure=result.1}
        }
        guard let start=origin else{
            notice=(failure ?? "Position unknown.")+" Calibrate at the origin."
            return
        }
        if !j.loaded, let last=previousHop {
            flight=last; notice="Release command recorded · landing is estimated."
        } else if !j.loaded {
            notice=j.total==nil ? Self.lockHint : "Ready · waiting for loader movement."
        } else {
            (flight,notice)=predict(j.total,pose,start,nil)
        }
    }
}
