import { readFileSync } from "node:fs";
import vm from "node:vm";
import { resolve } from "node:path";
const results=[];
for (const root of ["../a22review/base","../wti17"]) for (const rtt of [90,200,201,250]) {
 const read=name=>readFileSync(resolve(root,"station/web",name),"utf8");
 const code=read("link_policy.js").replaceAll("export ","")+"\n"+read("link.js").replace(/^import .*;$/m,"").replaceAll("export ","")+"\nthis.Link=RoverLink;";
 const ui=read("main.js");
 let now=0,socket,tick,latestAt=-Infinity,latest=null,clicked,packets=[];
 class WebSocket {
   static OPEN=1;
   constructor(){socket=this;this.readyState=1;}
   send(data){packets.push([now,JSON.parse(data)])}
   close(){this.readyState=3}
 }
 const context={WebSocket,performance:{now:()=>now},clearInterval(){},clearTimeout(){},setTimeout:()=>1,setInterval:fn=>{tick=fn;return 1;}};
 vm.runInNewContext(code,context);
 const link=new context.Link({onStatus(){},onHello(){},onTelemetry(t){latest=t;latestAt=now}});
 link.connect("rover"); socket.onopen();
 const deliver=msg=>socket.onmessage({data:JSON.stringify(msg)});
 const pong=latency=>{
   const p=packets.at(-1)[1];
   if(p.type!=="ping") throw Error("expected a ping");
   const ns=String((now+latency/2)*1e6+10000000000);
   now+=latency;
   deliver({type:"pong",id:p.id,face_stamp_ns:ns,face_clock_epoch:"boot"});
 };
 if(packets.length)pong(rtt);
 function telemetry(t){now=t;deliver({type:"telemetry",inverted:false})}
 telemetry(320);telemetry(380);telemetry(470);now=500;
 const inv={};
 const ctx={canControl:true,live:now-latestAt<500,inv,link,latest,$:()=>({addEventListener:(_,cb)=>{clicked=cb}})};
 vm.runInNewContext([ui.match(/inv.disabled = .*;/)[0],ui.match(/function sendControl\(message\) \{[^}]*\}/)[0],ui.split("\n").find(l=>l.includes("type: 'flip'"))].join("\n"),ctx);
 if(inv.disabled)throw Error("disabled");
 clicked();
 // 20 Hz operator input. Subsequent normal pongs arrive during the held command.
 for(let t=700;t<1700;t+=50){
   now=t;
   if(t===1000){tick();pong(10)}
   telemetry(now); link.send({type:"drive",forward:.5,turn:0,side:0});
 }
 results.push({root,rtt,disabled:inv.disabled,packets:packets.filter(([t,p])=>p.type!=="ping")});
}
console.log(JSON.stringify(results))
