import AppKit

func gray(_ n:Int)->NSColor {NSColor(white:CGFloat(n)/255.0,alpha:1.0)}
let black=gray(19), paper=gray(255), mid=gray(93), hair=gray(216), canvas=gray(242)
typealias R=NSRect
typealias P=NSPoint

func rect(_ r:R,_ color:NSColor,_ corner:CGFloat=0,_ line:NSColor?=nil) {
    let path=NSBezierPath(roundedRect:r,xRadius:corner,yRadius:corner)
    color.setFill();path.fill()
    if let outline=line{outline.setStroke();path.lineWidth=1;path.stroke()}
}
func text(_ s:String,_ x:CGFloat,_ y:CGFloat,_ size:CGFloat,_ w:NSFont.Weight = .regular,
          _ c:NSColor=black,_ right:Bool=false,_ num:Bool=false, spacing:CGFloat=0) {
    let font:NSFont=num ? .monospacedDigitSystemFont(ofSize:size,weight:w):.systemFont(ofSize:size,weight:w)
    let t=NSAttributedString(string:s,attributes:[.font:font,.foregroundColor:c,.kern:spacing])
    t.draw(at:P(x:right ? x-t.size().width:x,y:y))
}
func line(_ x:CGFloat,_ y:CGFloat,_ xx:CGFloat,_ yy:CGFloat,_ c:NSColor=hair,_ thick:CGFloat=1){
    let p=NSBezierPath();p.move(to:P(x:x,y:y));p.line(to:P(x:xx,y:yy))
    p.lineWidth=thick;c.setStroke();p.stroke()
}
func disk(_ x:CGFloat,_ y:CGFloat,_ r:CGFloat,_ c:NSColor){
    c.setFill();NSBezierPath(ovalIn:R(x:x-r,y:y-r,width:2*r,height:2*r)).fill()
}

final class Key:NSView {
    override var isFlipped:Bool {true}
    enum Style {case dark,outline,header}
    var action:(()->Void)?
    var enabled=true {didSet{if !enabled {pressed=false};if oldValue != enabled {needsDisplay=true;window?.invalidateCursorRects(for:self)}}}
    var label:String {didSet{if oldValue != label {needsDisplay=true;setAccessibilityLabel(label)}}}
    var symbol:String
    var position:ServoPosition?
    var activePulse=false {didSet{if oldValue != activePulse {needsDisplay=true}}}
    var pressed=false {didSet{needsDisplay=true}}
    let style:Style
    let instant:Bool
    init(_ frame:R,_ label:String,_ symbol:String,_ style:Style,_ instant:Bool=false){
        self.label=label;self.symbol=symbol;self.style=style;self.instant=instant
        super.init(frame:frame)
        setAccessibilityElement(true);setAccessibilityRole(.button);setAccessibilityLabel(label)
    }
    required init?(coder:NSCoder){fatalError()}
    override func accessibilityPerformPress()->Bool {
        guard enabled,window?.isKeyWindow==true else{return false}
        action?();return true
    }
    override func acceptsFirstMouse(for event:NSEvent?)->Bool {instant}
    override func draw(_ dirtyRect:R){
        let header=style == .header
        let dark=style == .dark
        let bg:NSColor=header ? (pressed ? gray(69):black) :
            (!enabled ? gray(236) : dark ? (pressed ? gray(62):black) : (pressed ? gray(223):paper))
        let fg:NSColor=header ? paper : (!enabled ? gray(122) : dark ? paper:black)
        let border:NSColor? = header || dark || !enabled ? nil : gray(170)
        if let p=position{
            let lit=enabled || activePulse
            let color=lit ? paper:gray(103)
            rect(bounds.insetBy(dx:0.5,dy:0.5),activePulse ? black:bg,9)
            func centered(_ string:String,_ y:CGFloat,_ size:CGFloat,_ weight:NSFont.Weight){
                let t=NSAttributedString(string:string,attributes:[.font:NSFont.systemFont(ofSize:size,weight:weight),.foregroundColor:color])
                t.draw(at:P(x:round((bounds.width-t.size().width)/2),y:y))
            }
            centered("\(p.rawValue)°",8,20,.semibold)
            centered(p.title,34,13,.medium)
            return
        }
        rect(bounds.insetBy(dx:0.5,dy:0.5),bg,8,border)
        let fs:CGFloat=header ? 12 : 15
        let t=NSAttributedString(string:label,attributes:[.font:NSFont.systemFont(ofSize:fs,weight:.semibold),.foregroundColor:fg])
        let hasIcon = !symbol.isEmpty
        let width=t.size().width+(hasIcon ? (label.isEmpty ? 16:24):0)
        var left=(bounds.width-width)/2
        if hasIcon,let icon=NSImage(systemSymbolName:symbol,accessibilityDescription:nil)?
            .withSymbolConfiguration(.init(pointSize:header ? 12:13,weight:.semibold)){
            let image=icon.copy() as! NSImage
            let origSize=image.size
            image.lockFocus()
            fg.setFill();R(origin:.zero,size:origSize).fill(using:.sourceAtop)
            image.unlockFocus()
            image.isTemplate=false
            let factor=min(16/origSize.width,16/origSize.height)
            let a=origSize.width*factor,b=origSize.height*factor
            image.draw(in:R(x:left+(16-a)/2,y:(bounds.height-b)/2,width:a,height:b),from:.zero,operation:.sourceOver,fraction:1,respectFlipped:true,hints:nil)
            left+=24
        }
        t.draw(at:P(x:round(left),y:round((bounds.height-t.size().height)/2)))
    }
    override func mouseDown(with e:NSEvent){
        guard enabled,instant || (e.clickCount==1 && window?.isKeyWindow==true) else{return}
        pressed=true
        if instant{action?()}
    }
    override func mouseDragged(with e:NSEvent){if !bounds.contains(convert(e.locationInWindow,from:nil)){pressed=false}}
    override func mouseUp(with e:NSEvent){
        let run=enabled && pressed && !instant && bounds.contains(convert(e.locationInWindow,from:nil))
        pressed=false
        if run{action?()}
    }
    override func resetCursorRects(){addCursorRect(bounds,cursor:enabled ? .pointingHand:.arrow)}
}

struct Trace {
    private var values=[Double]()
    let span: Double
    init(_ minimum: Double){span=minimum}
    mutating func append(_ n:Double){
        if values.count>=100{values.removeFirst()}
        values.append(n)
    }
    mutating func clear(){values.removeAll(keepingCapacity:true)}
    func plot(_ box:R){
        let x=box.minX, y=box.midY
        let guide=NSBezierPath()
        guide.move(to:P(x:x,y:y));guide.line(to:P(x:box.maxX,y:y))
        gray(210).setStroke();guide.setLineDash([2,3],count:2,phase:0);guide.stroke()
        guard let last=values.last else{return}
        let low=values.min()!, high=values.max()!
        let center=(low+high)*0.5
        let scale=box.height/CGFloat(max(span,high-low))
        let path=NSBezierPath()
        let step=box.width/99
        let first=box.maxX-step*CGFloat(values.count-1)
        for (i,v) in values.enumerated(){
            let point=P(x:first+CGFloat(i)*step,y:y-CGFloat(v-center)*scale)
            if i==0 {path.move(to:point)}else{path.line(to:point)}
        }
        path.lineWidth=1.35;path.lineJoinStyle = .round
        black.setStroke();path.stroke()
        disk(box.maxX,y-CGFloat(last-center)*scale,2.4,black)
    }
}

