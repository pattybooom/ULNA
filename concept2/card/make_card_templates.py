"""A4, millimetre-scale cutting templates for an experimental cardboard ULNA."""
from pathlib import Path
from reportlab.pdfgen import canvas
from reportlab.lib.units import mm
from reportlab.lib import colors
from reportlab.lib.utils import simpleSplit

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / 'output/pdf/ULNA_card_four_servo_A4.pdf'
OUT.parent.mkdir(parents=True, exist_ok=True)
c = canvas.Canvas(str(OUT), pagesize=(210*mm, 297*mm))
c.setTitle('ULNA / Four-servo cardboard prototype / A4 cut and fold pack')
page = 0

def text(x,y,s,size=9,bold=False):
    c.setFont('Helvetica-Bold' if bold else 'Helvetica',size)
    c.setFillColor(colors.black)
    c.drawString(x*mm,y*mm,s)

def line(x,y,X,Y,fold=False):
    c.setStrokeColor(colors.HexColor('#666666') if fold else colors.black)
    c.setLineWidth(.45 if fold else .7)
    c.setDash(3,2) if fold else c.setDash()
    c.line(x*mm,y*mm,X*mm,Y*mm)
    c.setDash()

def poly(pts,fill=False):
    c.setLineWidth(.7); c.setStrokeColor(colors.black); c.setDash()
    p=c.beginPath();p.moveTo(pts[0][0]*mm,pts[0][1]*mm)
    for x,y in pts[1:]:p.lineTo(x*mm,y*mm)
    p.close()
    c.setFillColor(colors.HexColor('#eeeeee'))
    c.drawPath(p,stroke=1,fill=int(fill))

def rect(x,y,w,h):poly([(x,y),(x+w,y),(x+w,y+h),(x,y+h)])
def cross(x,y):
    line(x-3,y,x+3,y,True);line(x,y-3,x,y+3,True)
def para(x,y,s,width=180,size=10):
    rows=simpleSplit(s,'Helvetica',size,width*mm)
    for row in rows:text(x,y,row,size);y-=5
    return y-3
def start(title,sub):
    global page
    page+=1
    text(15,279,'ULNA / CARD LAB',11,True)
    text(15,267,title,19,True)
    text(15,258,sub,9)
    line(15,252,195,252)
    text(15,13,'A4 / PRINT 100% ACTUAL SIZE / NO FIT TO PAGE',8,True)
    text(181,13,f'{page:02}',10,True)
    line(15,22,65,22);line(15,20,15,24);line(65,20,65,24)
    text(70,21,'This line must measure 50 mm.',8)
def end():c.showPage()

start('Four servos. Card and glue.','Experimental structure / shortened links / no gripper / no rated payload')
y=241
for title,body in [
('What this pack builds', 'A compact ULNA-inspired prototype: J1 base yaw, J2 shoulder, J3 elbow and J4 wrist pitch. Two closed square beams carry the distal servos. Each moving part attaches to the preceding servo horn with a laminated card paddle. Single-sided joints keep construction simple; they also flex more than the printed design.'),
('Material assumption', 'Designed for delivery-box corrugated card around 2-4 mm thick. Use one ply for folded nets and three cross-grain plies for flat load-bearing parts. Fold dimensions are nominal: score a scrap first and adjust seams to your actual thickness. All servo mounts are open saddles that you fit with scrap-card shims.'),
('You also need', 'Four ST/STS3215-size servos, their matching horns, centre retaining screws, suitable horn-to-card screws, bus leads and your existing controller/power supply. Also a ruler and cutting/scoring tools. The structure uses card and glue; the drive connection still needs the servo hardware. Do not glue directly to a spline. If the necessary horn screws are missing, stop at a dry-fit model.'),
('Before you cut everything', 'Print page 3 first and check the 50 mm scale. Measure your servo: the reference STS3215 case is 45.2 x 24.7 x 35 mm. Dry-fit one saddle and one horn paddle before repeating. There is no pre-drilled horn pattern: trace your actual horn and transfer its fixing holes.'),
('Limits of this design', 'These nets have been checked digitally but have not been physically built or load tested. Start with one supported joint and no payload. Card quality, glue and hardware determine whether it can move reliably. The original printed-arm motion ranges and kinematics do not apply to this prototype.'),
]:
    text(15,y,title,11,True);y-=7;y=para(15,y,body,size=10)-4
text(15,48,'Sources: local ULNA concept 2 geometry; FEETECH STS3215 mechanical specification.',8)
c.linkURL('https://www.feetech.cn/Data/feetechrc/upload/file/20200611/6372749961523760249976542.pdf',(15*mm,43*mm,195*mm,51*mm),relative=0)
end()

start('Assembly / read before gluing','Solid black = cut outline / dashed grey = score or placement guide')
y=241
steps=[
('1  Make the base', 'Laminate the three 180 mm squares with flute directions alternating. Let them cure flat. Glue saddle S1 centrally with its broad back flat on the base: the output shaft points upward. Fit the servo with shims and wrap bands around its fixed body, gluing the band ends to card. Leave plugs and moving hubs clear. Secure or ballast the base before testing.'),
('2  Build the rotating turret', 'Laminate three 60 mm turret squares. Trace and attach the J1 horn at their centre using suitable screws, with clearance for the centre retaining screw. Fit the horn to J1. Glue saddle S2 upright on the turret so its output points sideways; support its back with the two triangular gussets. Keep the shoulder body within the turret footprint.'),
('3  Make both beams', 'Score the four panel boundaries and seam on pages 5 and 6. Fold around a scrap square former, glue the 15 mm seam INSIDE and remove the former. Nominal section is 32 x 32 mm. No end caps are needed. Laminate three 50 x 80 paddles per beam, alternating flute direction. Dry completely.'),
('4  Attach horn paddles', 'The cross on each paddle marks the horn centre. Trace the actual horn holes. Use screws that fully engage the horn without bottoming out; recess only the outer reinforcement layers if required, keeping an intact structural ply. Centre screw access must remain possible. Glue the upper 35 mm of the paddle onto a beam side, with the beam root at the dashed placement line. Add two wrap bands around that overlap.'),
('5  Fit elbow and wrist', 'Glue S3 to the same broad side of the upper beam, with its output facing outward. Aim for its shaft centre 20 mm back from the distal beam end; locate this using the real servo before gluing. Strap the fixed case firmly to the beam and keep the output clear. Fit the forearm paddle to the J3 horn. Repeat with S4 on the forearm for the wrist. All pitch axes are parallel; links step outward laterally.'),
('6  First movement', 'Fit a lightweight card pointer to J4. Centre each servo while detached, then switch power off to assemble, with the beams upright. Keep wires slack and clear of horns. Let every joint fully cure. Support the arm by hand, then test one joint at a time with slow 5-degree steps near upright. Stop if card creases, a strap slips or the base rocks. Do not run the full-arm sweep or spin script on this structure.'),
]
for title,body in steps:
    text(15,y,title,10,True);y-=6;y=para(15,y,body,size=9)-2
text(15,43,'Nominal pitch spacing: about 110 mm upper / 90 mm forearm; measure after fitting.',8)
text(15,37,'Use the supply voltage printed on your actual servo variant. No payload for first tests.',8,True)
end()

start('01 / Base lamination','CUT 3 / print this page three times / alternate flute direction between layers')
rect(15,53,180,180)
text(27,217,'BASE / 180 x 180 mm',12,True)
text(27,207,'Three plies, glued flat.',10)
cross(105,143)
text(65,153,'S1 saddle centred here',9)
text(27,69,'Add ballast or secure the base before applying power.',9)
text(15,241,'Trace onto card if your printer cannot take the box card.',9)
end()

start('02 / Turret and horn paddles','CUT THE QUANTITIES SHOWN / flat pieces, no folds')
for x,y,label in [(18,158,'UPPER'),(80,158,'FOREARM')]:
    rect(x,y,50,80);cross(x+25,y+25)
    line(x,y+45,x+50,y+45,True)
    text(x+4,y+67,label,10,True)
    text(x+4,y+60,'CUT 3 / laminate',8)
    text(x+4,y+49,'beam starts here',7)
    text(x+4,y+12,'trace horn holes',7)
rect(18,72,60,60);cross(48,102)
text(22,119,'TURRET / CUT 3',9,True)
text(22,81,'60 x 60 / laminate',8)
for x,y in [(96,77),(147,77)]:
    poly([(x,y),(x+40,y),(x,y+55)])
    text(x+3,y+8,'GUSSET',7)
    text(x+3,y+14,'CUT 3',7)
text(15,145,'Paddles: glue the beam onto the marked upper zone; horn centre stays exposed.',8)
text(15,58,'Each triangle becomes one 3-ply gusset. Glue a 40 mm edge to the turret,',8)
text(15,52,'and its 55 mm edge to the back of the upright shoulder saddle.',8)
text(15,41,'Do not glue or screw through moving case parts or cable connectors.',8,True)
end()

def beam(title,L):
    start(title,f'CUT 1 / single-ply folded tube / nominal 32 mm square / length {L} mm')
    x,y=25,103
    poly([(x,y),(x+143,y),(x+143,y+L),(x,y+L)])
    for k in (32,64,96,128):line(x+k,y,x+k,y+L,True)
    for i in range(4):
        c.saveState();c.translate((x+16+32*i)*mm,(y+L/2)*mm);c.rotate(90)
        c.setFillColor(colors.black);c.setFont('Helvetica',9);c.drawCentredString(0,0,f'FACE {i+1} / 32 mm');c.restoreState()
    c.saveState();c.translate((x+135.5)*mm,(y+L/2)*mm);c.rotate(90)
    c.setFillColor(colors.black);c.setFont('Helvetica-Bold',7);c.drawCentredString(0,0,'15 mm GLUE SEAM / INSIDE');c.restoreState()
    text(25,y-8,'ROOT END / paddle overlaps the first 35 mm on one face',8)
    text(25,y+L+7,'DISTAL END / fit servo shaft about 20 mm back from this end',8)
    text(15,76,'Flutes run along the beam length. Score gently; keep the outer liner intact.',9)
    text(15,67,'Dry-fold around scrap first. Trim the seam if it crowds the inner corner.',9)
    text(15,58,'Saddle sits on the OUTSIDE of a face, with its shaft pointing away from it.',9)
    text(15,49,'Centre the 32 mm beam width on the 50 mm horn paddle.',9)
    text(15,40,'Laminate extra scrap on any face that dents under a servo strap.',9)
    end()
beam('03 / Upper-arm beam net',110)
beam('04 / Forearm beam net',90)

start('05 / Four adjustable servo saddles','CUT ALL FOUR / single ply / shim to fit the actual case before fixing')
for x,y,n in [(20,178,1),(116,178,2),(20,100,3),(116,100,4)]:
    rect(x,y,68,48)
    line(x+18,y,x+18,y+48,True);line(x+50,y,x+50,y+48,True)
    text(x+21,y+27,f'S{n}',14,True)
    text(x+20,y+17,'32 x 48',8)
    for X in [x+8,x+59]:
        c.saveState();c.translate(X*mm,(y+24)*mm);c.rotate(90)
        c.setFillColor(colors.black);c.setFont('Helvetica',7);c.drawCentredString(0,0,'18 mm WALL');c.restoreState()
text(15,83,'Fold walls up 90 degrees. The 32 x 48 back glues onto its supporting card face.',9)
text(15,74,'Seat the fixed servo case against the back; keep both rotating hubs clear.',9)
text(15,65,'S1 back lies horizontal. S2 back stands vertical with gussets behind it.',9)
text(15,56,'S3 / S4 backs lie against beam side faces. Use card shims to prevent rocking.',9)
text(15,47,'Avoid relying on glue adhesion to the plastic case: straps retain each servo.',9)
text(15,38,'If a wall blocks a plug, trim only that wall locally before assembly.',9)
end()

start('06 / Retaining bands and wrist pointer','CUT ALL / repeat bands as needed / use flexible liner card peeled from box')
for i in range(8):
    y=229-i*18
    rect(20,y,160,12)
    text(24,y+4,f'B{i+1} / 160 x 12 / FIT AND FOLD AROUND ACTUAL PARTS',7)
rect(20,46,50,25);cross(32.5,58.5)
text(75,60,'WRIST POINTER / CUT 2 / laminate',9,True)
text(75,52,'Trace J4 horn holes at cross; keep it light.',8)
text(15,83,'Use 2 bands per servo. Cut 4 more for the two beam/paddle overlaps.',8)
text(15,75,'Wrap away from shaft, rear hub and ports; glue band overlaps to card.',8)
text(15,37,'Do not put glue into the servo, spline or sockets. Allow full adhesive cure.',8)
end()

start('07 / How the parts go together','ASSEMBLY SKETCH / not to scale / do not cut this page')
text(15,240,'SIDE VIEW / start upright',11,True)
rect(34,70,95,7)
rect(64,79,28,23)
rect(53,106,54,6)
rect(69,115,25,35)
poly([(55,112),(69,112),(69,146)])
rect(82,140,23,76)
rect(84,191,19,31)
c.setStrokeColor(colors.black);c.setFillColor(colors.white)
for x,y in [(93.5,148),(93.5,214)]:c.circle(x*mm,y*mm,5*mm,stroke=1,fill=1)
line(93.5,214,139,238)
text(16,62,'3-ply base',9)
text(16,91,'J1 / yaw',9);line(45,92,64,92,True)
text(114,108,'Turret platform',9);line(108,109,113,109,True)
text(114,139,'J2 / shoulder',9);line(99,148,111,141,True)
text(115,178,'Upper beam',9);line(105,178,112,178,True)
text(115,207,'J3 / elbow',9);line(100,214,112,208,True)
text(141,236,'Forearm',9)
text(15,48,'The forearm continues to J4 wrist pitch; attach only the small pointer at J4.',8)
end()

start('08 / Joint detail and build order','ASSEMBLY SKETCH / not to scale / dry-fit every joint before gluing')
text(15,240,'LOOKING DOWN A BEAM / exploded joint',11,True)
rect(20,177,32,32);text(17,166,'Parent beam',8)
rect(57,177,5,32);text(55,155,'Saddle back',8)
rect(67,174,35,38);text(68,166,'Servo case',8)
rect(108,184,5,18);text(105,155,'Horn',8)
rect(120,176,9,34);text(118,144,'3-ply paddle',8)
rect(137,177,32,32);text(135,166,'Next beam',8)
line(52,193,57,193,True);line(62,193,67,193,True)
line(102,193,108,193,True);line(113,193,120,193,True)
line(129,193,137,193,True)
para(15,129,'Saddle and fixed case stay with the parent beam. The real servo horn turns the card paddle and next beam. The next beam starts ABOVE the horn centre, so it clears the parent case. Pitch joints step outward in the direction of the shaft; do not force all beams into one plane.',size=10)
y=91
for s in ['A  Dry-fit one saddle and horn paddle.',
          'B  Build base + turret; test J1 without the arm.',
          'C  Fit upper beam only; support it and test J2.',
          'D  Add forearm without wrist servo; test J3.',
          'E  Add J4 + pointer only after the earlier joints remain firm.']:
    text(15,y,s,10);y-=8
text(15,40,'If the first joint flexes or tears, reinforce or shorten it before adding more weight.',8,True)
end()
c.save()
print(OUT)
print(f'{page} A4 pages generated')
