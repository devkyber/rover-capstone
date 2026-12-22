// Hardware-free. The same raw frame parser and energy resource as the app.
import Foundation
private func near(_ a:Double,_ b:Double,_ tolerance:Double=1e-7,line:UInt = #line){
    precondition(abs(a-b)<tolerance,"\(line) \(a) vs \(b)")
}
private let model=FlightModel()
private let n=Int((350/CarbonCurve.mmPerCount).rounded())
private func row(_ ms:UInt32, _ ext:String)->String{
    "V22B100L80 234 \(ms) 7400 1 1 IDLE 0 2 0 0 9 0 0 1 0 707 707 0 0 0 0 "+ext
}
private func sample(_ ms:UInt32,_ id:UInt32=0,_ when:UInt32=0,_ count:String="x",_ live:Int=n,_ seen:Bool=true)->Frame{
    Frame(row(ms,"\(live+20) \(live) \(id) \(when) \(count) \(seen ? 1:0)"))!
}
private func pose(_ a:Double=0,_ e:Double=45)->PoseReading {PoseReading(heading:a,elevation:e,state:"STEADY")}
@main struct FlightTests{
    static func main(){
        let curve=CarbonCurve.shared!
        near(FlightModel.massGrams,243.2);near(model.efficiency!,0.631)
        let energy=curve.joules(350)!
        near(energy,11.226410867773279)
        near(curve.joules(0.6618993710691824)!,0.00039951483286222975,1e-14)
        near(curve.joules(370.4610566037736)!,11.945956721311475)
        precondition(curve.joules(371)==nil && curve.joules(-0.1)==nil && curve.joules(.nan)==nil)
        let hop=Hop(id:nil,start:.zero,model:model,mm:350,energy:energy,az:0,el:45)!
        near(hop.kinetic,7.083865257564939);near(hop.speed,7.6325271613098575)
        near(hop.time,1.1006840691475093);near(hop.end.x,5.940404813889831);near(hop.end.y,0)
        near(hop.point(0.5).z,1.4851012034724578);near(hop.point(1).z,0)
        precondition(Hop(id:nil,start:.zero,model:model,mm:350,energy:energy,az:0,el:85)==nil)
        print("PASS six-batten interpolation, bounds, 243.2 g at 63.1%, 350 mm 45° → 5.94040 m / 1.48510 m / 1.10068 s")
        let invalid=["0 10 0 0 x 0 0","0 10 0 0 x 2","0 ? 0 0 10 0","0 0 0 a x 0",
                     "0 10 0 0 1.1 1","0 10 4294967296 0 x 1","0 10 1 0 -4294967296 1"]
        for ext in invalid{precondition(Frame(row(20,ext))==nil)}
        let first=sample(100)
        precondition(first.counts[1]==9 && first.jump?.total==n)
        var s=FlightSession()
        s.observe(first,pose:pose(),model:model)
        let d=s.flight!.distance
        near(d,hop.distance,0.0001)
        s.observe(sample(150,1,122,"\(n)",0,false),pose:pose(94,4),model:model)
        near(s.flight!.end.x,d);near(s.flight!.end.y,0)
        precondition(s.flight!.id==1)
        s.observe(sample(200,1,122,"\(n)",0,false),pose:pose(175),model:model)
        near(s.flight!.end.x,d)
        s.observe(sample(250,1,122,"\(n)",-n),pose:pose(90),model:model)
        near(s.flight!.start.x,d);near(s.flight!.bearing!,45)
        s.observe(sample(300,2,278,"\(-n)",5,false),pose:pose(-72),model:model)
        near(s.flight!.distance,d*sqrt(2));near(s.flight!.end.x,d);near(s.flight!.end.y,d)
        near(s.flight!.bearing!,45)
        s.observe(sample(350,2,278,"\(-n)",0,false),pose:pose(),model:FlightModel(efficiency:1))
        near(s.flight!.distance,d*sqrt(2))
        print("PASS independent continuous load, before-release pose, reversal, no duplicates, persists after unwinding, two hops → 45°")
        var r=FlightSession()
        r.observe(sample(50,22,3,"\(n)",0,false),pose:pose(),model:model)
        precondition(r.flight==nil)
        r.observe(sample(100,22,3,"\(n)",300000),pose:pose(),model:model)
        precondition(r.flight==nil)
        r.observe(sample(150,24,120,"\(n)",0,false),pose:pose(),model:model)
        precondition(r.flight==nil)
        r.startFrame()
        r.observe(sample(200,24),pose:pose(0,85),model:model)
        precondition(r.flight==nil)
        r.observe(sample(250,25,225,"\(n)",0,false),pose:pose(),model:model)
        precondition(r.flight==nil)
        r.startFrame()
        r.observe(sample(300,25),pose:pose(),model:model)
        precondition(r.flight != nil)
        r.observe(sample(450,26,322,"\(n)",0,false),pose:pose(),model:model)
        precondition(r.flight==nil)
        r=FlightSession()
        r.observe(sample(.max-40,.max),pose:pose(-90),model:model)
        r.observe(sample(9,1,1,"\(n)",0,false),pose:pose(),model:model)
        near(r.flight!.bearing!,-90)
        print("PASS stale, skipped, uncalibrated, vertical and reconnect events suppressed; uint32 wrap")
    }
}
