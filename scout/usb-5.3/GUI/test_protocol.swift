// Offline only. No GUI, serial port or physical actuators.
// Build this file alongside Mac/Protocol.swift.
import Foundation

@main struct ProtocolTests {
    static func check(_ value: Bool, _ message: String, line: UInt = #line) {
        guard value else { fatalError("line \(line) • \(message)") }
    }
    static func line(_ changes: [Int:String] = [:]) -> String {
        var fields = "V22B100L80 507 1000 7300 1 1 IDLE 0 -13 0 0 25 0 0 1 125 -500 1000 -137 125 0 0".components(separatedBy:" ")
        for (i, text) in changes { fields[i] = text }
        return fields.joined(separator:" ")
    }
    static func sample(_ ms: UInt32, _ w: UInt32=0, _ l: UInt32=0, _ s: UInt32=0, _ position:ServoPosition = .pull) -> Frame {
        let raw = line([2:String(ms),6:s != 0 ? "SERVO" : (w != 0 || l != 0 ? "RUN" : "IDLE"),
                        7:String(w),9:w != 0 ? "14800":"0",10:String(l),12:l != 0 ? "14900":"0",13:String(s),
                        21:String(s==0 ? 0 : position.rawValue)])
        guard let f=Frame(raw) else { fatalError("valid frame rejected") }
        return f
    }
    static func decoding() {
        let f = sample(1000)
        check(f.boot == 507 && f.ms == 1000 && f.ok && f.idle && f.angle==0 && f.blocked == nil, "ready")
        check(f.ids == [0,0,0] && f.counts == [-13,25] && f.left == [0,0], "signed counters")
        check(f.imu && f.data == [0.125,-0.5,1.0,-13.7,12.5,0], "mg and tenth-dps scales")
        check(Frame(line([14:"0"]))?.imu == false, "IMU unavailable")
        check(Frame(line([2:"4294967295",8:"-2147483648",11:"2147483647"]))?.ms == UInt32.max,"integer limits")
        for text in ["", "ESP-ROM:esp32s3", String(line().dropLast(2)), line()+" 0", line()+"\n"+line()] {
            check(Frame(text)==nil, "truncated or extra fields")
        }
        let invalid: [Int:[String]] = [0:["V22","v22b","V22B","v22b2","V22B2","V22B30","V22B100","V22B100S"],1:["0","4294967296","-1"],2:["-1","4294967296"],
            3:["7.3","16001","-1"],4:["2"],5:["true"],7:["-1"],8:["2147483648"],9:["-1","15001"],
            10:["4294967296"],11:["-2147483649"],12:["-1","15001"],13:["-1"],14:["2"],15:["3.5"],
            16:["NaN"],17:["-"],18:["2147483648"],19:["x"],20:["1e3"],21:["-1","3.5","170","70","80","110","90","x"]]
        for (i,values) in invalid {
            for v in values { check(Frame(line([i:v])) == nil, "malformed field \(i) = \(v)") }
        }
        for index in [7,10] {
            check(Frame(line([index:"51",13:"30",21:"110"])) == nil,"simultaneous servo and DC frame")
        }
        for bad in ["0","1","69","70","71","79","81","89","91","109","111","169","171","-70","110.00","4294967297","abc"] {
            check(Frame(line([6:"SERVO",13:"12",21:bad]))==nil,"invalid active angle "+bad)
        }
        let legacy=String(line([0:"V22B"]).dropLast(2))
        check(Frame(legacy)==nil,"legacy 21-token firmware")
        for id in ["1","123456789","4294967295"] {
            check(Frame(line([7:id,9:"470",10:id,12:"1300"])) == nil,"duplicate active motor IDs")
        }
        check(Axis.wheel.stop=="STOPW" && Axis.loading.stop=="STOPL" && Axis.servo.stop=="STOP","stop codes")
        print("PASS telemetry framing, scaling, bounds and malformed values")
    }

    static func power() {
        for mv in [7100,8400] {
            check(Frame(line([3:String(mv)]))?.ok == true, "inclusive voltage boundary")
        }
        for fields in [[3:"7099"],[3:"8401"],[3:"0"],[4:"0",6:"LSTALL"],[5:"0"],[4:"0",6:"USB"]] {
            let f=Frame(line(fields))!
            var state=Leases()
            check(!f.ok && f.blocked != nil, "blocked frame")
            for pos in ServoPosition.allCases {
                check(state.request(.servo,in:f,id:11,now:0,position:pos)==nil && !state.active,"blocked servo request")
            }
            for axis in [Axis.wheel,Axis.loading] {
                check(state.request(axis,in:f,id:11,now:0) == nil && !state.active, "request under interlock")
            }
        }
        print("PASS supply, controller lock and driver fault interlocks")
    }

    static func concurrent(_ first:Axis, _ second:Axis) {
        var state = Leases()
        let idle=sample(1000)
        let both=sample(1080,41,52)
        func id(_ a:Axis)->UInt32 { a == .wheel ? 41 : 52 }
        func solo(_ a:Axis, _ ms:UInt32)->Frame { a == .wheel ? sample(ms,41,0):sample(ms,0,52) }
        let one=solo(first,1040)
        check(state.request(first,in:idle,id:0,now:0) == nil, "zero ID")
        check(state.request(first,in:idle,id:id(first),now:0) == "\(first.code) 507 1000 \(id(first))", "first start")
        check(state.request(second,in:idle,id:id(first),now:0.005) == nil, "reused ID")
        check(state.request(first,in:idle,id:66,now:0.010) == nil, "pending duplicate")
        check(state.request(.servo,in:idle,id:88,now:0.011,position:.lock) == nil, "pending motor blocks servo")
        check(state.keep(one).isEmpty, "no keep before observe")
        check(state.observe(one,now:0.04), "first ACK")
        check(state.request(second,in:one,id:id(second),now:0.05) == "\(second.code) 507 1040 \(id(second))", "second start")
        check(state.keep(one) == ["K 507 1040 \(id(first))"], "pending peer has no heartbeat")
        check(state.observe(both,now:0.08), "dual ACK")
        check(Set(state.keep(both)) == ["K 507 1080 41","K 507 1080 52"], "independent heartbeats")
        check(state.request(.servo,in:both,id:88,now:0.09,position:.release) == nil, "confirmed motors block servo")
        state.stop(first,now:0.10)
        check(state.keep(both) == ["K 507 1080 \(id(second))"], "stop one suppresses only its heartbeat")
        check(state.observe(both,now:0.11), "stop in flight")
        let other=solo(second,1150)
        check(state.observe(other,now:0.15) && !state.engaged(first) && state.engaged(second), "first stopped")
        check(state.keep(other)==["K 507 1150 \(id(second))"],"peer heartbeat survives")
        state.stop(second,now:0.16)
        check(state.keep(other).isEmpty && state.observe(sample(1200),now:0.20) && !state.active, "both stopped")
        check(!state.observe(both,now:0.21) && state.keep(both).isEmpty,"no replay on stale telemetry")
        print("PASS \(first.code) then \(second.code) • separate starts, heartbeats and stops")
    }

    static func servo() {
        let idle=sample(1000)
        let cases:[(ServoPosition,Int,String)]=[(.pull,170,"P"),(.lock,80,"H"),(.release,110,"R"),(.center,90,"C")]
        check(ServoPosition.allCases==cases.map{$0.0},"exactly four positions in UI order")
        for (pos,deg,op) in cases {
            var state=Leases()
            let on=sample(1010,0,0,19,pos)
            check(pos.rawValue==deg && pos.code==op && on.angle==deg,"angle and command mapping")
            check(state.request(.servo,in:idle,id:12,now:0)==nil,"explicit position required")
            check(state.request(.servo,in:idle,id:0,now:0,position:pos)==nil,"nonzero servo ID required")
            check(state.request(.servo,in:sample(1000,51),id:2,now:0,position:pos)==nil,"remote wheel blocks servo")
            check(state.request(.servo,in:sample(1000,0,52),id:2,now:0,position:pos)==nil,"remote loader blocks servo")
            for a in [Axis.loading,Axis.wheel] {
                check(state.request(a,in:on,id:3,now:0)==nil,"remote servo blocks motor")
                check(state.request(a,in:idle,id:3,now:0,position:pos)==nil,"positional motor request invalid")
            }
            check(state.request(.servo,in:idle,id:19,now:0,position:pos)=="\(op) 507 1000 19","servo request")
            check(state.request(.loading,in:idle,id:20,now:0.005)==nil,"pending servo blocks motor")
            for other in ServoPosition.allCases {
                check(state.request(.servo,in:idle,id:21,now:0.005,position:other)==nil,"no overlapping commands")
            }
            let pending=state
            check(state.keep(on).isEmpty,"no heartbeat until matching response")
            check(state.observe(on,now:0.01) && state.keep(on)==["K 507 1010 19"],"servo ACK")
            check(state.request(.wheel,in:on,id:21,now:0.02)==nil,"servo blocks wheel")
            for wrong in ServoPosition.allCases where wrong != pos {
                let mismatch=sample(1020,0,0,19,wrong)
                var first=pending, active=state
                check(!first.observe(mismatch,now:0.02) && first.keep(mismatch).isEmpty,"reject wrong first angle")
                check(active.keep(mismatch).isEmpty && !active.observe(mismatch,now:0.02),"reject changed angle and suppress keep")
            }
            var interrupted=state
            interrupted.stop(.servo,now:0.03)
            check(interrupted.keep(on).isEmpty && interrupted.observe(sample(1050),now:0.05) && !interrupted.active,"stop clears servo lease")
            check(state.observe(sample(1800),now:0.8) && !state.active && state.keep(on).isEmpty,"servo completion")
            check(!state.observe(on,now:0.81),"stale servo frame cannot restore lease")
        }
        print("PASS P/170 H/80 R/110 C/90 mapping, explicit selection, mutual exclusion, mismatched angles, stop and completion")
    }

    static func stale() {
        let idle=sample(1000), moving=sample(1050,77)
        var state=Leases()
        check(!state.observe(moving,now:0) && state.keep(moving).isEmpty,"unowned motion")
        check(state.request(.wheel,in:moving,id:16,now:0)==nil, "busy remote axis")
        _=state.request(.wheel,in:idle,id:77,now:0)
        check(!state.observe(sample(1030,78),now:0.03),"foreign ID")
        state.forget()
        _=state.request(.wheel,in:idle,id:77,now:1)
        check(state.observe(idle,now:1.05) && state.keep(idle).isEmpty,"unacknowledged wait")
        check(!state.observe(idle,now:1.20),"no ACK timeout")
        state.forget()
        check(!state.observe(moving,now:1.21) && state.keep(moving).isEmpty,"no restart after timeout")
        _=state.request(.wheel,in:idle,id:77,now:2)
        check(state.observe(moving,now:2.05),"established")
        state.stop(.wheel,now:2.06)
        check(!state.observe(moving,now:2.23) && state.keep(moving).isEmpty,"stop timeout")
        state.forget()
        check(!state.active && !state.observe(moving,now:2.25) && state.keep(moving).isEmpty,"old run on new link")
        print("PASS unknown ID, stale board state, missing ACK, stop timeout and no replay after forgetting")
    }

    static func race() {
        // Both button presses precede telemetry. A delayed loader confirmation must not
        // revive the loader after the operator has already released its control.
        let idle=sample(1200), both=sample(1250,7,12), wheel=sample(1300,7)
        var state=Leases()
        check(state.request(.loading,in:idle,id:12,now:0)=="L 507 1200 12","loader pending")
        check(state.request(.wheel,in:idle,id:7,now:0.005)=="W 507 1200 7","wheel pending")
        check(state.keep(both).isEmpty, "unconfirmed simultaneous starts")
        state.stop(.loading,now:0.01)
        check(state.observe(both,now:0.05) && state.keep(both)==["K 507 1250 7"],"cancel before ACK")
        check(state.observe(wheel,now:0.10) && !state.engaged(.loading),"late loader stopped")
        check(!state.observe(sample(1350,0,7),now:0.15),"right ID on wrong axis")
        state.forget()
        check(state.keep(wheel).isEmpty && !state.active,"stale heartbeat after wrong axis")
        print("PASS simultaneous pending starts, stop before ACK, wrong-axis ID")
    }

    static func firstAckDeadline() {
        let idle=sample(1000)
        for a in Axis.allCases {
            let on=[sample(1190,55),sample(1190,0,55),sample(1190,0,0,55)][a.rawValue]
            var state=Leases()
            check(state.request(a,in:idle,id:55,now:0,position:a == .servo ? .pull : nil) != nil,"request before deadline check")
            var late=state
            check(state.observe(on,now:0.190),"initial ACK at deadline")
            check(state.keep(on)==["K 507 1190 55"],"accepted ACK enables heartbeat")
            check(!late.observe(on,now:0.191),"first matching ACK arriving after deadline")
            check(late.keep(on).isEmpty,"late ACK must not establish a lease")
            late.forget()
            check(!late.observe(on,now:0.2) && !late.active,"late ACK after cleanup")
        }
        print("PASS matching first ACK at 190 ms accepted, late first ACK refused on all axes")
    }

    static func heartbeatGuards() {
        var state=Leases()
        let idle=sample(1000), both=sample(1050,31,17)
        _=state.request(.wheel,in:idle,id:31,now:0)
        _=state.request(.loading,in:idle,id:17,now:0)
        check(state.observe(both,now:0.05) && state.keep(both).count==2,"heartbeat baseline")
        check(state.keep(sample(1080,17,31)).isEmpty,"swapped motor IDs cannot keep either motor alive")
        check(state.keep(sample(1080,0,0,31)).isEmpty,"wheel ID on servo cannot renew a lease")
        check(state.keep(sample(1080,31,12))==["K 507 1080 31"],"only exactly matching axis gets a keep")
        for change in [[3:"7099"],[3:"8401"],[4:"0"],[5:"0"]] {
            let fields=[2:"1090",7:"31",9:"14000",10:"17",12:"14000"].merging(change){_,v in v}
            let unsafe=Frame(line(fields))!
            check(!unsafe.ok && state.keep(unsafe).isEmpty,"unsafe input despite matching active IDs")
        }
        print("PASS heartbeat denied on voltage, readiness, driver fault and swapped axis IDs")
    }

    static func main() {
        decoding()
        power()
        concurrent(.wheel,.loading)
        concurrent(.loading,.wheel)
        servo()
        stale()
        race()
        firstAckDeadline()
        heartbeatGuards()
    }
}
