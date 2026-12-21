from reportlab.lib.pagesizes import A4
from reportlab.pdfgen import canvas
from reportlab.lib import colors
from reportlab.lib.units import mm
from reportlab.pdfbase.pdfmetrics import stringWidth
import os

OUT = "/Users/patrick/Documents/ULNA/output/pdf/ULNA_Lite_Assembly_Guide.pdf"
os.makedirs(os.path.dirname(OUT), exist_ok=True)
W, H = A4
RED = colors.HexColor("#D52A32")
INK = colors.HexColor("#202326")
MID = colors.HexColor("#62696F")
PALE = colors.HexColor("#F2F3F3")
LINE = colors.HexColor("#C9CCCE")
BLUE = colors.HexColor("#3A6F9A")
GREEN = colors.HexColor("#4B7C5B")

c = canvas.Canvas(OUT, pagesize=A4)
c.setTitle("ULNA Lite Assembly Guide")
c.setAuthor("ULNA")

def txt(x, y, s, size=10, color=INK, bold=False):
    c.setFillColor(color)
    c.setFont("Helvetica-Bold" if bold else "Helvetica", size)
    c.drawString(x, y, s)

def wrap(s, x, y, width, size=9, leading=13, color=INK, bold=False):
    c.setFillColor(color)
    c.setFont("Helvetica-Bold" if bold else "Helvetica", size)
    words, line = s.split(), ""
    for word in words:
        test = (line + " " + word).strip()
        if stringWidth(test, "Helvetica-Bold" if bold else "Helvetica", size) > width and line:
            c.drawString(x, y, line); y -= leading; line = word
        else: line = test
    if line: c.drawString(x, y, line); y -= leading
    return y

def page_base(page, section):
    c.setFillColor(INK); c.rect(0, H-13*mm, W, 13*mm, fill=1, stroke=0)
    txt(15*mm, H-8.5*mm, "ULNA  /  LITE", 9, colors.white, True)
    txt(W-62*mm, H-8.5*mm, section.upper(), 8, colors.HexColor("#D7DADD"))
    c.setStrokeColor(LINE); c.line(15*mm, 14*mm, W-15*mm, 14*mm)
    txt(15*mm, 8.5*mm, "ASSEMBLY GUIDE  ·  FULL 5-SERVO BUILD", 7.5, MID)
    txt(W-25*mm, 8.5*mm, str(page).zfill(2), 8, RED, True)

def rounded(x, y, w, h, fill=PALE, stroke=LINE, r=3*mm):
    c.setFillColor(fill); c.setStrokeColor(stroke); c.setLineWidth(.8)
    c.roundRect(x, y, w, h, r, fill=1, stroke=1)

def arrow(x1,y1,x2,y2,color=RED):
    c.setStrokeColor(color); c.setFillColor(color); c.setLineWidth(1.8)
    c.line(x1,y1,x2,y2)
    import math
    a=math.atan2(y2-y1,x2-x1); L=5*mm
    p=c.beginPath(); p.moveTo(x2,y2)
    p.lineTo(x2-L*math.cos(a-.45),y2-L*math.sin(a-.45)); p.lineTo(x2-L*math.cos(a+.45),y2-L*math.sin(a+.45)); p.close()
    c.drawPath(p,fill=1,stroke=0)

def bolt(x,y,r=2.1*mm):
    c.setFillColor(colors.white); c.setStrokeColor(INK); c.setLineWidth(.8); c.circle(x,y,r,fill=1,stroke=1)
    c.setStrokeColor(MID); c.line(x-r*.55,y,x+r*.55,y)

def part_block(x,y,w,h,label,fill=colors.HexColor("#E6E8E8"),stroke=INK):
    c.setFillColor(fill); c.setStrokeColor(stroke); c.setLineWidth(1.2)
    c.roundRect(x,y,w,h,2*mm,fill=1,stroke=1)
    c.setFillColor(INK); c.setFont("Helvetica-Bold",8); c.drawCentredString(x+w/2,y+h/2-2,label)

def servo(x,y,w=28*mm,h=18*mm,label="SERVO"):
    part_block(x,y,w,h,label,colors.HexColor("#34383B"),INK)
    c.setFillColor(colors.white); c.circle(x+w-4*mm,y+h/2,2.3*mm,fill=1,stroke=0)
    c.setFillColor(RED); c.circle(x+w-4*mm,y+h/2,1*mm,fill=1,stroke=0)

def screw_callout(x,y,label):
    bolt(x,y)
    txt(x+4*mm,y-1.2*mm,label,7.4,MID)

def step_panel(x,y,w,h,n,title,lines,kind,tag=None):
    rounded(x,y,w,h,colors.white,LINE,3*mm)
    c.setFillColor(RED); c.circle(x+10*mm,y+h-11*mm,5*mm,fill=1,stroke=0)
    c.setFillColor(colors.white); c.setFont("Helvetica-Bold",10); c.drawCentredString(x+10*mm,y+h-14*mm,str(n))
    txt(x+19*mm,y+h-14*mm,title,12,INK,True)
    dx=x+w-68*mm; dy=y+13*mm; dw=58*mm; dh=h-40*mm
    rounded(dx,dy,dw,dh,PALE,PALE,2*mm)
    cx=dx+dw/2; cy=dy+dh/2
    if kind=="base":
        c.setFillColor(colors.HexColor("#C9CDCF")); c.setStrokeColor(INK)
        c.roundRect(cx-22*mm,cy-7*mm,44*mm,14*mm,3*mm,fill=1,stroke=1)
        for ox in (-17,-6,6,17):
            c.setFillColor(colors.white); c.circle(cx+ox*mm,cy-3.5*mm,1.4*mm,fill=1,stroke=0)
        servo(cx-12*mm,cy+9*mm,24*mm,12*mm,"J1 / 1")
        arrow(cx,cy+7*mm,cx,cy+5*mm)
        txt(cx-17*mm,cy-12*mm,"4 × M6 to bench",6.2,MID)
    elif kind=="turret":
        servo(cx-12*mm,cy-19*mm,24*mm,12*mm,"J1 / 1")
        arrow(cx,cy-5*mm,cx,cy-1*mm)
        part_block(cx-16*mm,cy+1*mm,32*mm,12*mm,"L2 TURRET",colors.HexColor("#DDE0E0"))
        part_block(cx-16*mm,cy+17*mm,32*mm,12*mm,"J2 / 2",colors.HexColor("#34383B"))
        arrow(cx,cy+14*mm,cx,cy+16*mm)
        txt(cx-14*mm,cy-23*mm,"horn screw",6.2,MID)
    elif kind in ("link3","link4","link5"):
        length=43*mm if kind!="link5" else 38*mm
        body_x=cx-length/2; body_y=cy-10*mm
        part_block(body_x,body_y,length,20*mm,"L3 BODY" if kind=="link3" else ("L4 BODY" if kind=="link4" else "L5 WRIST"),colors.HexColor("#E0E2E2"))
        servo(body_x+length/2-11*mm,body_y+3*mm,22*mm,14*mm,"J3 / 3" if kind=="link3" else ("J4 / 4" if kind=="link4" else "J5 / 5"))
        # side plates shown as paired cheeks on the joint axis
        c.setStrokeColor(RED); c.setLineWidth(3)
        c.line(body_x+3*mm,body_y-5*mm,body_x+length-4*mm,body_y-5*mm)
        c.setStrokeColor(BLUE); c.line(body_x+3*mm,body_y+25*mm,body_x+length-4*mm,body_y+25*mm)
        for ox in (-1,1):
            for zz in (body_y-5*mm,body_y+25*mm): bolt(cx+ox*7*mm,zz,1.5*mm)
        txt(dx+3*mm,dy+dh-5*mm,"RED: HORN   BLUE: IDLE",6.1,MID,True)
        txt(cx-18*mm,body_y-14*mm,"2 M3 / plate",6.1,MID)
        arrow(cx,body_y-1*mm,cx,body_y+3*mm)
    elif kind=="joint3":
        part_block(cx-15*mm,cy-20*mm,30*mm,12*mm,"J2 / 2",colors.HexColor("#34383B"))
        arrow(cx,cy-6*mm,cx,cy-2*mm)
        c.setStrokeColor(RED); c.setLineWidth(3); c.line(cx-5*mm,cy+1*mm,cx-5*mm,cy+17*mm)
        c.setStrokeColor(BLUE); c.line(cx+5*mm,cy+1*mm,cx+5*mm,cy+17*mm)
        part_block(cx-14*mm,cy+18*mm,28*mm,11*mm,"L3 / J3",colors.HexColor("#E0E2E2"))
        txt(cx-20*mm,cy+32*mm,"HORN + IDLE HUB",5.9,MID,True)
    elif kind=="end":
        part_block(cx-13*mm,cy-22*mm,26*mm,17*mm,"L5 + J5",colors.HexColor("#E0E2E2"))
        arrow(cx,cy-3*mm,cx,cy+5*mm)
        part_block(cx-19*mm,cy+8*mm,38*mm,15*mm,"L6 TOOL",colors.HexColor("#D5D8D9"))
        for ox in (-5,-1,3,7): bolt(cx+ox*mm,cy+5*mm,1.2*mm)
        txt(cx-22*mm,cy+29*mm,"4 horn screws",7.5,MID)
    elif kind=="chain":
        labels=["J1", "J2", "J3", "J4", "J5"]
        for i,label in enumerate(labels):
            bx=dx+3*mm+i*11*mm
            part_block(bx,cy-5*mm,8*mm,10*mm,label,colors.HexColor("#34383B"))
            if i<4: arrow(bx+8*mm,cy,bx+10*mm,cy,RED)
        txt(dx+3*mm,dy+4*mm,"BUS LEAD",6.2,MID,True)
    # instructions
    yy=y+h-28*mm
    for line in lines:
        yy=wrap(line,x+10*mm,yy,w-88*mm,7.9,9.5,INK)
        yy-=1.1*mm
    if tag:
        c.setFillColor(colors.HexColor("#FFF1F1")); c.roundRect(x+10*mm,y+4*mm,w-20*mm,8*mm,2*mm,fill=1,stroke=0)
        txt(x+13*mm,y+6.6*mm,tag,7.1,RED,True)

def heading(kicker,title,subtitle=None):
    txt(15*mm,H-25*mm,kicker.upper(),8,RED,True)
    txt(15*mm,H-38*mm,title,22,INK,True)
    if subtitle: wrap(subtitle,15*mm,H-46*mm,W-30*mm,9,12,MID)

# Page 1: cover and inventory
page_base(1,"Parts and preparation")
heading("Build sheet  /  01", "ULNA Lite", "A visual, step-by-step assembly guide for the five-servo arm. Lay out the parts before you begin.")
# clean cover illustration
rounded(15*mm, H-126*mm, W-30*mm, 67*mm, PALE, PALE, 4*mm)
# arm schematic, upright with joints
c.setStrokeColor(INK); c.setLineWidth(10)
c.line(103*mm,H-112*mm,103*mm,H-91*mm); c.line(103*mm,H-91*mm,78*mm,H-73*mm); c.line(78*mm,H-73*mm,99*mm,H-61*mm)
c.setLineWidth(7); c.line(95*mm,H-117*mm,111*mm,H-117*mm)
for xx,yy,rr in [(103,H-112*mm,5),(103,H-91*mm,5),(78,H-73*mm,4),(99,H-61*mm,4)]:
    c.setFillColor(RED); c.setStrokeColor(colors.white); c.circle(xx*mm,yy,rr*mm,fill=1,stroke=1)
c.setLineWidth(2); c.setStrokeColor(MID); c.line(99*mm,H-57*mm,99*mm,H-52*mm)
c.line(99*mm,H-52*mm,93*mm,H-48*mm); c.line(99*mm,H-52*mm,105*mm,H-48*mm)
txt(27*mm,H-82*mm,"L1 BASE",8,MID,True); txt(120*mm,H-88*mm,"L2 TURRET",8,MID,True)
txt(27*mm,H-99*mm,"L3 UPPER ARM",8,MID,True); txt(120*mm,H-105*mm,"L4 FOREARM",8,MID,True)
txt(120*mm,H-63*mm,"L5 WRIST + L6 TOOL",8,MID,True)
txt(24*mm,H-117*mm,"J1",8,RED,True); txt(119*mm,H-116*mm,"J2",8,RED,True); txt(64*mm,H-72*mm,"J3",8,RED,True); txt(109*mm,H-59*mm,"J4 / J5",8,RED,True)
txt(15*mm,H-140*mm,"IN THE BOX",10,INK,True)
inventory=[("L1", "Base"),("L2", "Shoulder turret"),("L3", "Upper arm body + 2 plates"),("L4", "Forearm body + 2 plates"),("L5", "Wrist body + 2 plates"),("L6", "End effector")]
for i,(a,b) in enumerate(inventory):
    col=i%2; row=i//2; xx=15*mm+col*91*mm; yy=H-153*mm-row*16*mm
    c.setFillColor(RED); c.circle(xx+3*mm,yy+1*mm,3*mm,fill=1,stroke=0); c.setFillColor(colors.white); c.setFont("Helvetica-Bold",6.5); c.drawCentredString(xx+3*mm,yy-.8*mm,a)
    txt(xx+9*mm,yy-1*mm,b,8.5,INK)
txt(15*mm,H-205*mm,"YOU ALSO NEED",10,INK,True)
wrap("5 × 12 V ST3215 servos (IDs 1–5), servo-supplied horns and screws, bus leads, 12 V servo supply, and a Waveshare Bus Servo Adapter (A).",15*mm,H-215*mm,W-30*mm,8.7,12)
wrap("Fasteners: 8 × M3 × 10 pan-head screws for L3/L4 plates; 4 × M3 × 8 pan-head screws for L5 plates; 4 × M6 × 20 bolts and washers to secure the base to a bench. Horn and idle-hub screws are supplied with servos.",15*mm,H-234*mm,W-30*mm,8.7,12)
rounded(15*mm,26*mm,W-30*mm,20*mm,colors.HexColor("#FFF1F1"),colors.HexColor("#F4D7D8"),2*mm)
wrap("FIT CHECK FIRST: Lite has not been test printed. Print L3 and one matching plate pair, test-fit a servo and horn, then print the remaining parts. Never force a servo into a tight pocket.",20*mm,39*mm,W-40*mm,8.1,10,RED,True)
c.showPage()

# Page 2: prepare and base/turret
page_base(2,"Steps 1–2")
heading("Assembly  /  02", "Start at the base", "Use the servo IDs in the order shown. Centre every servo before you attach its horn.")
step_panel(15*mm, H-143*mm, W-30*mm, 82*mm, 1, "Secure L1 and install J1", [
    "Bolt L1 to a rigid bench or board with 4 × M6 × 20 bolts and washers. Keep the four feet flat.",
    "With J1 loose, set it to position 2048 using your servo bus tool. Switch off and unplug the bus. Slide J1 into the L1 sleeve, output spline up, then secure through the base flange from below."],"base",
    "POWER OFF and unplug the bus before installing or removing a servo.")
step_panel(15*mm, H-242*mm, W-30*mm, 87*mm, 2, "Fit the turret and J2", [
    "With J1 still centred, seat L2 on the J1 output horn. Align the horn pattern and secure it with the supplied horn screws.",
    "Slide J2 (ID 2) into the open cradle in L2, output axis pointing sideways. Secure through the case mounting holes. Do not connect the bus yet."],"turret",
    "L2 is the rotating shoulder turret; J2 is the shoulder pitch servo.")
c.showPage()

# Page 3: upper and forearm
page_base(3,"Steps 3–4")
heading("Assembly  /  03", "Build the two long links", "Each link is a channel body, one horn-side plate, and one idle-side plate.")
step_panel(15*mm, H-143*mm, W-30*mm, 82*mm, 3, "Assemble L3 upper arm", [
    "Slide J3 (ID 3) into the open side of the L3 body. Point the output spline toward the far end of the link and route its lead through the notch.",
    "Fit the red horn-side plate and blue idle-side plate to the L3 body. Use 2 × M3 × 10 screws per plate. The servo-side faces of both plates face inward."],"link3",
    "RED plate attaches to the servo horn. BLUE plate attaches to the idle hub.")
step_panel(15*mm, H-242*mm, W-30*mm, 87*mm, 4, "Join L3 to the shoulder", [
    "Centre J2 (ID 2) at position 2048. Place the lower L3 plate pair over the J2 axis.",
    "Attach the red plate to the J2 horn using the four-hole pattern and centre screw. Attach the blue plate to the opposite idle hub with its centre screw. Check the link moves freely by hand with power off."],"joint3",
    "Do not twist the plates to make the holes line up; re-centre and reposition the horn.")
c.showPage()

# Page 4: L4 and wrist
page_base(4,"Steps 5–6")
heading("Assembly  /  04", "Continue up the arm", "Keep the arm supported while you attach each new link.")
step_panel(15*mm, H-143*mm, W-30*mm, 82*mm, 5, "Assemble L4 forearm and join J3", [
    "Slide J4 (ID 4) into the L4 body with its output spline toward the wrist end. Fit the red and blue L4 plates to the body using 2 × M3 × 10 per plate.",
    "Centre J3 (ID 3) at 2048. Attach L4 red plate to the J3 horn; attach L4 blue plate to the idle hub. Tighten the supplied horn and hub screws."],"link4",
    "Check that the servo lead exits through the channel without being pinched.")
step_panel(15*mm, H-242*mm, W-30*mm, 87*mm, 6, "Assemble L5 wrist and join J4", [
    "Slide J5 (ID 5) into the L5 wrist body with its spline facing the tool end. Fit the two L5 plates with 2 × M3 × 8 screws per plate.",
    "Centre J4 (ID 4) at 2048. Attach the L5 red plate to the J4 horn and the blue plate to the idle hub. Confirm the wrist pivots without rubbing the forearm."],"link5",
    "L5 uses shorter M3 × 8 screws. Do not substitute the longer link screws.")
c.showPage()

# Page 5: tool, wiring, checks
page_base(5,"Steps 7–8")
heading("Assembly  /  05", "Fit the tool and finish", "Make the final checks with servo power disconnected.")
step_panel(15*mm, H-143*mm, W-30*mm, 82*mm, 7, "Attach L6 end effector", [
    "Centre J5 (ID 5) at position 2048. Place L6 on the output horn at the end of L5.",
    "Align all four horn holes and secure with the supplied horn screws. Keep fingers clear of the fixed jaws when the arm is powered."],"end",
    "The Lite L6 part has fixed jaws; it has no gripper servo.")
step_panel(15*mm, H-243*mm, W-30*mm, 88*mm, 8, "Connect, inspect, and test", [
    "Daisy-chain the servo bus J1 → J2 → J3 → J4 → J5. Connect the bus adapter and 12 V servo supply only after checking every plug is fully seated and polarity is correct.",
    "Confirm IDs 1–5 respond individually. Keep the arm clear, then test one joint at a time at low speed. Stop immediately if a link binds, a servo stalls, or a plate shifts."],"chain",
    "Clamp or bolt the light base down. Never leave a stalled servo powered; PLA can soften from servo heat.")
c.showPage()

# Page 6: clear variant and reference
page_base(6,"Reference")
heading("Before first motion", "Quick checks", "A completed assembly should pass every check below before you run a motion sequence.")
checks=[
    ("01", "Base is fixed to a stable bench or board."),
    ("02", "All five servo IDs match their joint labels: J1=1 through J5=5."),
    ("03", "Each servo was centred at position 2048 before its horn was fitted."),
    ("04", "Horn-side plates are on the red side; idle-side plates are on the blue side."),
    ("05", "Each plate has two body screws; L5 has M3 × 8, L3/L4 use M3 × 10."),
    ("06", "No lead is trapped between a servo, body, plate, or moving joint."),
    ("07", "The arm moves freely with power off. No combined-pose clash has been validated."),
]
yy=H-62*mm
for n,s in checks:
    c.setFillColor(RED); c.circle(21*mm,yy+1*mm,4*mm,fill=1,stroke=0)
    c.setFillColor(colors.white); c.setFont("Helvetica-Bold",7); c.drawCentredString(21*mm,yy-.3*mm,n)
    txt(30*mm,yy-1.5*mm,s,9.3,INK)
    yy-=15*mm
rounded(15*mm,yy-27*mm,W-30*mm,35*mm,colors.HexColor("#EFF4F7"),colors.HexColor("#D4E0E7"),3*mm)
txt(21*mm,yy-1*mm,"FOUR-SERVO PRINT OPTION",9,BLUE,True)
wrap("The two-printer Lite set contains L1, L2, L3, and L4 only. It is a four-servo arm: omit J5, L5, and L6; the arm ends at the J4 horn. Use the five-servo sequence above only when you have printed the full single-plate set.",21*mm,yy-9*mm,W-42*mm,8.5,11,INK)
yy-=48*mm
rounded(15*mm,yy-35*mm,W-30*mm,42*mm,colors.HexColor("#FFF7E8"),colors.HexColor("#E9D9B7"),3*mm)
txt(21*mm,yy-2*mm,"KNOWN LIMITS",9,INK,True)
wrap("The Lite geometry has not been test printed. Verify the first servo and plate fit before printing the full set. The plate-to-body joint is the least rigid connection; if it wobbles, stop and inspect the fit. Combined arm poses and physical operating limits have not been validated. Keep the arm unloaded during first tests.",21*mm,yy-10*mm,W-42*mm,8.4,11,INK)
txt(15*mm,24*mm,"Reference: concept2/3d/print/lite/README.md and concept2/source/fusion/lite.py",7.2,MID)
c.save()
print(OUT)
