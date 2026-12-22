import Foundation

enum Axis: Int, CaseIterable {
    case wheel, loading, servo
    var code:String { ["W","L",""][rawValue] } // Servo opcodes must include a specific target.
    var name:String { ["Wheel","Loading","Servo"][rawValue] }
    var stop:String { ["STOPW","STOPL","STOP"][rawValue] }
}

enum ServoPosition: Int, CaseIterable {
    case pull=170, lock=80, release=110, center=90
    var code:String {
        switch self {case .pull:return "P";case .lock:return "H";case .release:return "R";case .center:return "C"}
    }
    var title:String {
        switch self {case .pull:return "Pull";case .lock:return "Lock";case .release:return "Release";case .center:return "Center"}
    }
    var label:String {"\(title) \(rawValue)°"}
}

// Optional extension on V22B100L80. Per-run counts remain separate from
// the continuous measurement and the immutable release-time observation.
struct JumpSample {
    let raw:Int
    let total:Int?
    let id:UInt32
    let ms:UInt32
    let captured:Int?
    let loaded:Bool

    init?(_ fields:[Substring]) {
        func net(_ s:Substring)->Int? {
            guard let n=Int(s), (-4294967295...4294967295).contains(n) else{return nil}
            return n
        }
        guard fields.count==28, let r=Int32(fields[22]),
              fields[23]=="x" || net(fields[23]) != nil,
              let event=UInt32(fields[24]), let stamp=UInt32(fields[25]),
              fields[26]=="x" || net(fields[26]) != nil,
              fields[27]=="0" || fields[27]=="1" else{return nil}
        raw=Int(r);total=net(fields[23]);id=event;ms=stamp
        captured=net(fields[26]);loaded=fields[27]=="1"
    }
}

struct Frame {
    let jump:JumpSample?
    let boot: UInt32
    let ms: UInt32
    let mv: Int
    let ready: Bool
    let faultHigh: Bool
    let reason: String
    let ids: [UInt32]
    let counts: [Int]
    let left: [Int]
    let imu: Bool
    let data: [Double]
    let angle: Int // Controller-reported PWM target, never shaft feedback.

    init?(_ line:String) {
        let a=line.split(separator:" ")
        jump=JumpSample(a)
        guard (a.count==22 || jump != nil),a[0]=="V22B100L80",
              let boot=UInt32(a[1]),boot != 0, let ms=UInt32(a[2]),
              let mv=Int(a[3]),(0...16000).contains(mv),
              [4,5,14].allSatisfy({a[$0]=="0" || a[$0]=="1"}),
              let wi=UInt32(a[7]),let wc=Int32(a[8]),let wt=Int(a[9]),(0...15000).contains(wt),
              let li=UInt32(a[10]),let lc=Int32(a[11]),let lt=Int(a[12]),(0...15000).contains(lt),
              wi==0 || wi != li,let si=UInt32(a[13]),si==0 || (wi==0 && li==0),
              let degrees=Int(a[21]),si==0 ? degrees==0 : ServoPosition(rawValue:degrees) != nil else{return nil}
        angle=degrees
        let raw = a[15...20].compactMap{Int32($0)}
        guard raw.count==6 else{return nil}
        self.boot=boot;self.ms=ms;self.mv=mv
        ready=a[4]=="1";faultHigh=a[5]=="1";reason=String(a[6])
        ids=[wi,li,si];counts=[Int(wc),Int(lc)];left=[wt,lt];imu=a[14]=="1"
        data=raw.enumerated().map { Double($0.element)/($0.offset<3 ? 1000.0:10.0) }
    }
    var ok:Bool { ready && faultHigh && (7100...8400).contains(mv) }
    var idle:Bool { ids.allSatisfy{$0==0} }
    var blocked:String? {
        if !faultHigh {return "Driver fault. Check power and wiring."}
        if mv<7100 {return "Low input. Check the XT30 supply (7.10–8.40 V)."}
        if mv>8400 {return "High input. Switch off the supply and check the setting."}
        if ok {return nil}
        return ["DRIVER":"Driver fault","IO":"Output error","POWER":"Power fault","USB":"USB lost",
                "ENCODER":"Encoder error","LINK":"Lost heartbeat","DELAY":"Controller timeout",
                "WSTALL":"Wheel encoder stalled","LSTALL":"Loading encoder stalled",
                "UNSTABLE":"Encoder moved before startup","REJECT":"Command rejected"][reason]
               .map{$0+". Check setup, then press Stop all."} ?? "Waiting for the board to become ready."
    }
    func line(_ opcode:String,_ id:UInt32) -> String { "\(opcode) \(boot) \(ms) \(id)" }
}

// A pending request never causes retransmission of a start command. Only
// telemetry-confirmed IDs get heartbeats. Reopening USB loses all leases.
struct Leases {
    struct Entry {
        var id: UInt32=0
        var sent: Double=0
        var confirmed=false
        var stopping=false
        var position:ServoPosition?
    }
    private(set) var entries=[Entry(),Entry(),Entry()]
    func engaged(_ a:Axis) -> Bool { entries[a.rawValue].id != 0 }
    var active:Bool { entries.contains{$0.id != 0} }
    var servoTarget:ServoPosition? {entries[Axis.servo.rawValue].position}
    mutating func forget(){entries=[Entry(),Entry(),Entry()]}
    mutating func request(_ a:Axis, in f:Frame, id:UInt32, now:Double, position:ServoPosition?=nil)->String? {
        guard id != 0,f.ok,!engaged(a),f.ids[a.rawValue]==0,
              !entries.contains(where:{$0.id==id}) else{return nil}
        if a == .servo {
            guard position != nil && !active && f.idle else{return nil}
        } else if position != nil || engaged(.servo) || f.ids[2] != 0 {return nil}
        entries[a.rawValue]=Entry(id:id,sent:now,position:position)
        return f.line(position?.code ?? a.code,id)
    }
    mutating func stop(_ a:Axis,now:Double){
        guard engaged(a) else{return}
        entries[a.rawValue].stopping=true
        entries[a.rawValue].sent=now
    }
    mutating func observe(_ f:Frame,now:Double)->Bool{
        guard f.angle==0 || servoTarget?.rawValue==f.angle else{return false}
        for i in entries.indices {
            let e=entries[i]
            if e.id != 0 && !e.confirmed && now-e.sent>0.19 {return false}
            if f.ids[i] != 0 {
                guard f.ids[i]==e.id else{return false}
                if e.stopping && now-e.sent>0.16 {return false}
                entries[i].confirmed=true
            } else if e.confirmed || e.stopping {
                entries[i]=Entry()
            }
        }
        return true
    }
    func keep(_ f:Frame)->[String] {
        guard f.ok,f.angle==0 || servoTarget?.rawValue==f.angle else{return []}
        return entries.enumerated().compactMap { i,e in
            e.confirmed && !e.stopping && e.id != 0 && f.ids[i]==e.id ? f.line("K",e.id):nil
        }
    }
}
