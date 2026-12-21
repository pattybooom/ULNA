"""Builds ULNA_Build_Guide.pdf (HTML -> Chrome headless print).

    python3 build_guide.py
"""
import html
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
A = os.path.join(HERE, "guide_assets")
OUT_HTML = os.path.join(HERE, "build_guide.html")
OUT_PDF = os.path.join(os.path.dirname(HERE), "ULNA_Build_Guide.pdf")
CHROME = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"


def img(name, cls="", alt=""):
    return f'<img class="{cls}" src="file://{A}/{name}" alt="{html.escape(alt)}">'


def link(url, text=None):
    return f'<a href="{url}">{html.escape(text or url.replace("https://", "").rstrip("/"))}</a>'


def table(head, rows, cls=""):
    h = "".join(f"<th>{c}</th>" for c in head)
    b = "".join("<tr>" + "".join(f"<td>{c}</td>" for c in r) + "</tr>" for r in rows)
    return f'<table class="{cls}"><thead><tr>{h}</tr></thead><tbody>{b}</tbody></table>'


CSS = """
@page { size: A4; margin: 16mm 15mm 16mm 15mm; }
* { box-sizing: border-box; }
body { font-family: 'Helvetica Neue', Helvetica, Arial, sans-serif; color: #1b1b1b; font-size: 9.6pt; line-height: 1.42; margin: 0; }
h1 { font-size: 22pt; margin: 0 0 4mm; letter-spacing: .3px; }
h2 { font-size: 15pt; margin: 0 0 3mm; padding-bottom: 1.5mm; border-bottom: 2px solid #1b1b1b; }
h2 .n { color: #d3222a; margin-right: 2mm; }
h3 { font-size: 11pt; margin: 4.5mm 0 1.5mm; }
p { margin: 0 0 2.2mm; }
a { color: #b0141c; text-decoration: none; }
.urls li { word-break: break-all; }
.page { page-break-after: always; }
.page:last-child { page-break-after: auto; }
table { border-collapse: collapse; width: 100%; margin: 1.5mm 0 3mm; font-size: 8.6pt; }
th { background: #1b1b1b; color: #fff; text-align: left; padding: 1.6mm 2mm; font-weight: 600; }
td { padding: 1.4mm 2mm; border-bottom: 0.4pt solid #ddd; vertical-align: top; }
tr:nth-child(even) td { background: #f6f6f6; }
.note { background: #f4f4f4; border-left: 3px solid #1b1b1b; padding: 2.5mm 3.5mm; margin: 2.5mm 0; }
.warn { background: #fdf1f1; border-left: 3px solid #d3222a; padding: 2.5mm 3.5mm; margin: 2.5mm 0; }
.warn b:first-child, .note b:first-child { display: block; margin-bottom: .8mm; }
.grid2 { display: grid; grid-template-columns: 1fr 1fr; gap: 4mm; }
.grid3 { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 3mm; }
.grid6 { display: grid; grid-template-columns: repeat(6, 1fr); gap: 2mm; }
img { max-width: 100%; display: block; }
.shot { border-radius: 2mm; }
.cap { font-size: 8pt; color: #555; margin-top: 1mm; }
.step { display: grid; grid-template-columns: 44mm 1fr; gap: 5mm; margin-bottom: 4mm; page-break-inside: avoid; }
.step h3 { margin-top: 0; }
.step .num { display: inline-block; background: #d3222a; color: #fff; width: 6mm; height: 6mm; border-radius: 3mm; text-align: center; line-height: 6mm; font-size: 9pt; margin-right: 2mm; }
ol, ul { margin: 0 0 2mm; padding-left: 5mm; }
li { margin-bottom: .7mm; }
code, pre { font-family: Menlo, monospace; font-size: 8pt; }
pre { background: #1e222b; color: #e8e8e8; padding: 2.5mm 3mm; border-radius: 1.5mm; white-space: pre-wrap; margin: 1.5mm 0 3mm; }
.cover { position: relative; height: 262mm; }
.cover .hero { width: 100%; border-radius: 3mm; margin-top: 8mm; }
.cover .logo { font-size: 44pt; font-weight: 900; letter-spacing: 2px; }
.cover .logo span { color: #d3222a; }
.cover .sub { font-size: 13pt; color: #444; margin: 2mm 0 0; }
.cover .meta { position: absolute; bottom: 0; left: 0; right: 0; font-size: 8.5pt; color: #555; border-top: 1px solid #ccc; padding-top: 3mm; }
.toc { columns: 2; font-size: 10pt; margin-top: 6mm; }
.toc div { margin-bottom: 1.3mm; }
.toc b { color: #d3222a; display: inline-block; width: 7mm; }
.pill { display: inline-block; background: #1b1b1b; color: #fff; border-radius: 3mm; padding: .3mm 2.2mm; font-size: 7.8pt; margin-right: 1mm; }
.pill.r { background: #d3222a; }
.small { font-size: 8pt; color: #555; }
svg text { font-family: 'Helvetica Neue', Helvetica, Arial, sans-serif; }
"""

WIRING_SVG = """
<svg viewBox="0 0 720 250" width="100%">
 <defs><marker id="ar" markerWidth="8" markerHeight="8" refX="7" refY="4" orient="auto"><path d="M0,0 L8,4 L0,8 z" fill="#1b1b1b"/></marker></defs>
 <g font-size="11">
  <rect x="10" y="20" width="110" height="52" rx="6" fill="#fff" stroke="#1b1b1b"/><text x="65" y="42" text-anchor="middle" font-weight="700">UK wall socket</text><text x="65" y="58" text-anchor="middle" fill="#555">(switch = power off)</text>
  <rect x="160" y="20" width="130" height="52" rx="6" fill="#fff" stroke="#1b1b1b"/><text x="225" y="42" text-anchor="middle" font-weight="700">Mean Well 12 V 5 A</text><text x="225" y="58" text-anchor="middle" fill="#555">GST60A12-P1J</text>
  <rect x="340" y="10" width="170" height="72" rx="6" fill="#fff" stroke="#d3222a" stroke-width="2"/><text x="425" y="34" text-anchor="middle" font-weight="700">Waveshare Bus Servo</text><text x="425" y="50" text-anchor="middle" font-weight="700">Adapter (A)</text><text x="425" y="68" text-anchor="middle" fill="#d3222a">jumpers on B (USB)</text>
  <rect x="560" y="20" width="150" height="52" rx="6" fill="#fff" stroke="#1b1b1b"/><text x="635" y="42" text-anchor="middle" font-weight="700">Raspberry Pi</text><text x="635" y="58" text-anchor="middle" fill="#555">(or UNO Q / laptop)</text>
  <line x1="120" y1="46" x2="158" y2="46" stroke="#1b1b1b" stroke-width="2" marker-end="url(#ar)"/><text x="139" y="38" text-anchor="middle" font-size="9">IEC lead</text>
  <line x1="290" y1="46" x2="338" y2="46" stroke="#1b1b1b" stroke-width="2" marker-end="url(#ar)"/><text x="314" y="38" text-anchor="middle" font-size="9">5.5×2.1 jack</text>
  <line x1="512" y1="46" x2="558" y2="46" stroke="#1b1b1b" stroke-width="2"/><text x="535" y="38" text-anchor="middle" font-size="9">USB-C</text>
  <path d="M425,82 L425,130 L60,130 L60,165" fill="none" stroke="#1b1b1b" stroke-width="3"/>
  <text x="245" y="124" text-anchor="middle" font-size="9">3-pin bus lead (servo-supplied, 5264 plug)</text>
 </g>
 <g font-size="11">
""" + "".join(
    f'<rect x="{30 + i * 140}" y="165" width="80" height="54" rx="6" fill="#2c2d30"/>'
    f'<text x="{70 + i * 140}" y="188" text-anchor="middle" fill="#fff" font-weight="700">J{i + 1}  ID {i + 1}</text>'
    f'<text x="{70 + i * 140}" y="206" text-anchor="middle" fill="#ddd" font-size="9">{n}</text>'
    + (f'<line x1="{110 + i * 140}" y1="192" x2="{170 + i * 140}" y2="192" stroke="#1b1b1b" stroke-width="3"/>' if i < 4 else "")
    for i, n in enumerate(["ST3215 · base", "ST3215 · shoulder", "ST3215 · elbow", "ST3215 · wrist", "ST3215 · roll"])) + """
  <text x="360" y="242" text-anchor="middle" fill="#555" font-size="10">Each servo has two ports: lead in, lead out to the next joint. Order on the chain doesn't matter — the ID does.</text>
 </g>
</svg>"""

BENCH_SVG = """
<svg viewBox="0 0 720 200" width="100%"><g font-size="11">
 <rect x="10" y="20" width="120" height="50" rx="6" fill="#fff" stroke="#1b1b1b"/><text x="70" y="42" text-anchor="middle" font-weight="700">5 V 3 A supply</text><text x="70" y="58" text-anchor="middle" fill="#555">Pro Elec PELL0024</text>
 <rect x="170" y="20" width="120" height="50" rx="6" fill="#fff" stroke="#1b1b1b"/><text x="230" y="42" text-anchor="middle" font-weight="700">DC jack → screw</text><text x="230" y="58" text-anchor="middle" fill="#555">terminal adapter</text>
 <rect x="330" y="10" width="200" height="120" rx="6" fill="#f6f6f6" stroke="#1b1b1b"/><text x="430" y="30" text-anchor="middle" font-weight="700">Half-size breadboard</text>
 <line x1="345" y1="48" x2="515" y2="48" stroke="#d3222a" stroke-width="4"/><text x="430" y="44" text-anchor="middle" font-size="9" fill="#d3222a">+5 V rail</text>
 <line x1="345" y1="112" x2="515" y2="112" stroke="#1b1b1b" stroke-width="4"/><text x="430" y="126" text-anchor="middle" font-size="9">GND rail</text>
 <rect x="370" y="62" width="34" height="34" rx="4" fill="#1e6fd9"/><rect x="412" y="62" width="34" height="34" rx="4" fill="#1e6fd9"/><rect x="454" y="62" width="34" height="34" rx="4" fill="#1e6fd9"/>
 <text x="429" y="84" text-anchor="middle" fill="#fff" font-size="9">SG90 ×3</text>
 <rect x="570" y="20" width="140" height="90" rx="6" fill="#0f7f8a"/><text x="640" y="48" text-anchor="middle" fill="#fff" font-weight="700">Arduino Uno</text><text x="640" y="66" text-anchor="middle" fill="#e8f6f7" font-size="10">D9 / D10 / D11 = signal</text><text x="640" y="82" text-anchor="middle" fill="#e8f6f7" font-size="10">GND → GND rail</text><text x="640" y="98" text-anchor="middle" fill="#e8f6f7" font-size="10">USB → laptop</text>
 <line x1="130" y1="45" x2="168" y2="45" stroke="#1b1b1b" stroke-width="2"/><line x1="290" y1="38" x2="345" y2="48" stroke="#d3222a" stroke-width="2"/><line x1="290" y1="56" x2="345" y2="112" stroke="#1b1b1b" stroke-width="2"/>
 <line x1="515" y1="80" x2="568" y2="66" stroke="#e08a00" stroke-width="2" stroke-dasharray="4 2"/><line x1="515" y1="112" x2="568" y2="86" stroke="#1b1b1b" stroke-width="2"/>
 <text x="360" y="160" text-anchor="middle" fill="#555" font-size="10">Servo leads: brown → GND rail · red → +5 V rail · orange → Uno pin. Never power servos from the Uno's own 5 V pin.</text>
 <text x="360" y="178" text-anchor="middle" fill="#555" font-size="10">The supply GND and the Uno GND must be joined, or the servos will twitch.</text>
</g></svg>"""


def page(body):
    return f'<section class="page">{body}</section>'


pages = []

# ---------------------------------------------------------------- cover
pages.append(page(f"""
<div class="cover">
 <div class="logo">ULN<span>A</span></div>
 <h1 style="margin-top:2mm">Build Guide — 5-axis desktop arm</h1>
 <p class="sub">Concept 2 rev B · printing, parts list, wiring, assembly, first test and simulation</p>
 {img("ULNA_concept2_hero.png", "hero")}
 <div class="toc">
  <div><b>1</b>What you're building</div><div><b>2</b>The kit you already own</div><div><b>3</b>Shopping list (with links)</div>
  <div><b>4</b>Printing the parts</div><div><b>5</b>Wiring</div><div><b>6</b>Software setup &amp; servo IDs</div>
  <div><b>7</b>Assembly, step by step</div><div><b>8</b>First power-up &amp; test</div><div><b>9</b>Simulating the arm</div>
  <div><b>10</b>Known limits &amp; troubleshooting</div><div><b>11</b>File index</div>
 </div>
 <div class="meta">Version: rev B.1, 2 Nov 2026 (5 × ST3215 servos, fast print settings) · Geometry matches the Fusion model <i>ULNA Concept 2 - Stylised</i> and drawing set rev B ·
 Links and prices were checked on 2 Nov 2026 — prices change, so check before ordering. ·
 This design has not yet been printed or powered: treat the first build as a prototype.</div>
</div>"""))

# ---------------------------------------------------------------- 1 overview
pages.append(page(f"""
<h2><span class="n">1</span>What you're building</h2>
<div class="grid2">
 <div>
  <p>ULNA is a 5-axis desktop arm made from <b>6 printed parts</b> and <b>5 smart bus servos</b>. Each servo is also the
  bearing for its joint: one side bolts to the servo's output horn, the other side rides on the servo's rear idle hub.
  There are no bearings, shafts or metal parts to make.</p>
  {table(["", "Value"], [
      ["Axes", "J1 base yaw · J2 shoulder · J3 elbow · J4 wrist pitch · J5 wrist roll"],
      ["End effector", "Fixed jaws on a tool flange (a powered gripper can bolt on later)"],
      ["Height (straight up)", "437 mm"],
      ["Reach", "≈ 350 mm from the base axis to the grip point"],
      ["Payload", "none for now (fixed jaws). Lifting 100 g needs the STS3250 shoulder upgrade"],
      ["Joint ranges", "J2 ±100° · J3 ±85° · J4 ±70° · J1/J5 ±150° (cable twist)"],
      ["Mass", "≈ 0.62 kg (5 servos 275 g + prints ≈ 340 g); ≈ 0.46 kg of it moves"],
      ["Power", "12 V, one supply, one 3-wire bus to all servos"],
      ["Brain", "Raspberry Pi (or UNO Q Linux side, or a laptop) over USB"],
  ])}
 </div>
 <div>
  {img("step6.png", "shot")}
  <div class="cap">Fusion model, zero pose (all servos at their centre position 2048 = arm straight up).</div>
 </div>
</div>
<h3>The six printed parts</h3>
{table(["Part", "What it does", "Holds servo"], [
    ["P1 Base", "Ø130 flange with 4 bench-bolt holes + 12-sided pedestal", "J1 (ST3215), shaft up"],
    ["P2 Shoulder turret", "Ø40 turntable on the J1 horn; open-top cradle", "J2 (ST3215), shaft sideways"],
    ["P3 Upper arm (140)", "Deep fork at the shoulder; open channel; servo pocket at the elbow", "J3 (ST3215)"],
    ["P4 Forearm (120)", "Same design as P3, shorter fork; servo pocket at the wrist", "J4 (ST3215)"],
    ["P5 Wrist cartridge", "Rounded cartridge with red ring; clevis on the J4 servo", "J5 (ST3215), shaft along the arm"],
    ["P6 End effector", "Graphite flange + 2 fixed jaws; bolts to the J5 horn", "—"],
])}
<div class="warn"><b>Safety</b>12 V at 5 A can't shock you, but it can heat a stalled servo, melt PETG near it, and pinch fingers.
Always have the plug switch within reach, keep hands out of the arm while code runs, and never leave it powered unattended.</div>
"""))

# ---------------------------------------------------------------- 2 your kit
pages.append(page(f"""
<h2><span class="n">2</span>The kit you already own — what to use it for</h2>
{table(["You have", "Use it for", "Why / why not"], [
    ["<b>Raspberry Pi</b>", "<span class='pill r'>Recommended brain</span> Runs the Python control code and talks to the servos through the USB bus adapter.",
     "Full Linux + Python, USB ports for the adapter, and the same software stack (Feetech SDK, LeRobot) as the open-source SO-100/101 arms that use these servos."],
    ["<b>Arduino UNO Q</b>", "Alternative brain. Run the same Python on its Debian Linux side.",
     "It has one USB-C port (USB 3.1, 5 V / 3 A PD), so you need a <b>powered USB-C hub</b> to plug the adapter in. Its header pins are 3.3 V logic. "
     "That the adapter shows up as a normal serial port on its Debian is very likely but not confirmed in Arduino's docs — test it before you rely on it."],
    ["<b>Arduino Uno</b>", "The SG90 bench test rig (section 5) — practise motion code safely.",
     "Not for the arm: the Uno's only hardware serial port (pins 0/1) is shared with its USB link to your computer, and the servo bus needs a fast (1 Mbit/s) half-duplex serial line."],
    ["<b>Blue SG90 micro servos</b>", "Bench test rig only.",
     "About 1.8 kg·cm of torque. The ULNA shoulder needs ≈ 7.7 kg·cm, and SG90s don't fit the 45 × 25 × 35 mm servo pockets or give position feedback."],
])}
<div class="note"><b>Recommended setup</b>Raspberry Pi → USB-C cable → Waveshare Bus Servo Adapter (A) → 12 V supply + the 5 servos in a chain.
Use the Uno + SG90s + breadboard on the side to test motion ideas without risking the arm.</div>
<h3>Things you still need for the Pi</h3>
<ul>
 <li>A USB-A (or USB-C) to USB-C <b>data</b> cable for the adapter — check it isn't a charge-only cable.</li>
 <li>Raspberry Pi OS on a micro-SD card, and the Pi's own power supply. Don't power the Pi from the 12 V servo supply.</li>
</ul>
"""))

# ---------------------------------------------------------------- 3 shopping
S = [
    ["<b>Servo Waveshare ST3215 — choose the 30 kg·cm @ 12 V option</b>", "5", "Waveshare", link("https://www.waveshare.com/st3215-servo.htm?sku=22414", "waveshare.com · ST3215"), "US$21.99, or US$20.63 each for 4+ · <b>not</b> the US$16.99 option (7.4 V, too weak)"],
    ["  … same size &amp; protocol from Feetech: STS3215-C018 (12 V, 1:345)", "—", "OpenELAB (EU)", link("https://openelab.io/products/feetech-sts3215-c018-servo-12v", "openelab.io · STS3215-C018"), "€29.04 each · use if Waveshare is out of stock"],
    ["  … later upgrade for payloads or a gripper: STS3250-C002 at J2", "(1)", "OpenELAB (EU)", link("https://openelab.io/products/feetech-sts3250-c002-servo-12v", "openelab.io · STS3250-C002"), "€79.29 · same size, drops into the J2 pocket"],
    ["Waveshare Bus Servo Adapter (A)", "1", "Waveshare", link("https://www.waveshare.com/bus-servo-adapter-a.htm", "waveshare.com · adapter (A)"), "US$4.99 · docs: " + link("https://www.waveshare.com/wiki/Bus_Servo_Adapter_(A)", "wiki")],
    ["Mean Well GST60A12-P1J, 12 V 5 A, 2.1 mm barrel", "1", "The Pi Hut (UK)", link("https://thepihut.com/products/meanwell-12v-5a-60w-power-supply-gst60a12-p1j", "thepihut.com · GST60A12"), "£23 incl. VAT · no mains lead included"],
    ["UK kettle (IEC C13) mains lead, 2 m", "1", "The Pi Hut (UK)", link("https://thepihut.com/products/kettle-type-power-cable-2m-iec-c13-uk", "thepihut.com · IEC lead"), "£3"],
    ["USB-A → USB-C data cable (Pi → adapter)", "1", "any", "—", "you may already have one"],
    ["PETG filament, white (shells)", "1 kg", "Prusa", link("https://www.prusa3d.com/product/prusament-petg-signal-white-1kg/", "prusa3d.com · PETG white"), "£23.99"],
    ["PETG filament, black (flanges, caps, pads)", "1 kg", "Prusa", link("https://www.prusa3d.com/product/prusament-petg-jet-black-1kg/", "prusa3d.com · PETG black"), "£23.99 · optional (accents)"],
    ["PETG filament, red (light rings / strips)", "1 kg", "Prusa", link("https://www.prusa3d.com/product/prusament-petg-carmine-red-1kg/", "prusa3d.com · PETG red"), "£23.99 · optional (accents)"],
    ["M6 × 20 bolts + washers (bench mounting)", "4", "any hardware shop", "—", "or clamp the flange to the desk"],
    ["M3 screw assortment, 8–16 mm, + nuts", "1 box", "any", "—", "horn screws often come with the servos; buy spares"],
    ["Cable ties 2.5 mm", "10", "any", "—", "bus cable along the links"],
]
B = [
    ["Half-size breadboard", "1", "The Pi Hut", link("https://thepihut.com/products/raspberry-pi-breadboard-half-size", "thepihut.com · breadboard"), "£3"],
    ["Male–male jumper wires, 150 mm ×20", "1", "The Pi Hut", link("https://thepihut.com/products/premium-male-male-jumper-wires-20-x-6-150mm", "thepihut.com · jumpers"), "£1.70"],
    ["5 V 3 A supply, UK plug, 2.1 mm barrel", "1", "CPC Farnell", link("https://cpc.farnell.com/pro-elec/pell0024/5v-3a-uk-plug-2-1mm/dp/PW04599", "cpc.farnell.com · PELL0024"), "£5.25 ex VAT"],
    ["DC barrel jack → screw terminal adapter", "1", "CPC Farnell", link("https://cpc.farnell.com/tiger-power-supplies/tgr101/dc-socket-2-1mm-x-5-5mm-to-screw/dp/CN24154", "cpc.farnell.com · TGR101"), "£0.53 ex VAT"],
    ["In-line 2.1 mm barrel power switch", "1", "The Pi Hut", link("https://thepihut.com/products/in-line-power-switch-for-2-1mm-barrel-jack", "thepihut.com · in-line switch"), "£2.20 · rated 2 A: bench rig only, not the 12 V arm"],
]
pages.append(page(f"""
<h2><span class="n">3</span>Shopping list</h2>
<p class="small">All links were opened and checked on 2 Nov 2026; prices are as shown on the page that day, incl. VAT unless stated.
OpenELAB ships from the EU — check UK delivery and import charges at checkout. Buy <b>12 V</b> servos only, and don't mix them with any 7.4 V version on one supply. The Waveshare ST3215 is the same 45 × 25 × 35 mm body and the same bus protocol as Feetech's STS3215.</p>
<h3>For the arm</h3>
{table(["Item", "Qty", "Store", "Link", "Price / notes"], S)}
<p class="small">Links are clickable in the PDF. The full addresses are listed in the file index (section 11).</p>
</section><section class="page">
<h2><span class="n">3</span>Shopping list (continued)</h2>
<h3>For the SG90 bench test rig (optional)</h3>
{table(["Item", "Qty", "Store", "Link", "Price / notes"], B)}
<div class="note"><b>Rough cost, from the prices above</b>Servos ≈ US$103 (5 × US$20.63, Waveshare) · adapter US$5 · supply + lead £26 ·
white PETG £24 (black + red accents optional, +£48) · bench rig ≈ £12. Expect roughly £130–170 for the arm, depending on shipping and VAT.</div>
<h3>Tools</h3>
<p>3D printer (bed ≥ 200 × 200 mm), small Phillips + 2.5 mm hex drivers, flush cutters, a 3.4 mm drill bit (to clean screw holes),
calipers, superglue (to fix accent inlays), and a deburring tool or craft knife.</p>
"""))

# ---------------------------------------------------------------- 4 printing
PRINT = [
    ["P1_base", "flange down (as supplied)", "none", "130 × 130 × 41", "2.4 h · 99 g", "graphite flange: colour change at 6 mm"],
    ["P2_shoulder_turret", "lying on its side", "tree, under the turntable", "59 × 42 × 40", "0.9 h · 22 g", "horn holes print vertically"],
    ["P3_upper_arm", "lying on its side (cheek down)", "tree, under the body", "50 × 186 × 55", "3.0 h · 84 g", "biggest part — check it fits your bed"],
    ["P4_forearm", "lying on its side (cheek down)", "tree, under the body", "50 × 166 × 55", "2.7 h · 77 g", "same settings as P3"],
    ["P5_wrist_cartridge", "upside down (top rim on the bed)", "none", "67 × 55 × 89", "1.8 h · 51 g", "red ring: colour change by height"],
    ["P6_end_effector", "flange down (as supplied)", "none", "34 × 36 × 41", "0.6 h · 10 g", "graphite flange: colour change at 4.5 mm"],
]
pages.append(page(f"""
<h2><span class="n">4</span>Printing the parts</h2>
<p><b>Bambu X1 / P1 owners:</b> <code>concept2/3d/print/bambu_X1C_PETG_fast/</code> holds ready-sliced project files — open one in Bambu Studio and press Print.
For other printers, the STL files in <code>concept2/3d/print/</code> are already rotated into print orientation and sitting on z = 0, so just import, slice and print.
Use <code>single_colour/</code> for a plain build (accents merged in), or <code>multi_colour/</code> if your printer can do several filaments: load
<i>all</i> files of one part together as one multi-part object (they share coordinates) and give each a filament.</p>
<div class="grid6">{"".join(f'<div>{img("print_" + f + ".png")}<div class="cap" style="text-align:center">{f.split("_")[0]}</div></div>' for f in ["P1_base", "P2_shoulder_turret", "P3_upper_arm", "P4_forearm", "P5_wrist_cartridge", "P6_end_effector"])}</div>
<div class="cap">Print orientation of each part (as stored in the STL files).</div>
{table(["Part", "Orientation", "Supports", "Size (mm)", "Time · filament*", "Notes"], PRINT)}
<p class="small">* Sliced in Bambu Studio 2.8 for an X1 Carbon, 0.4 mm nozzle, Bambu PETG Basic, textured PEI plate, with the fast settings below. Total <b>11.3 h and 341 g</b> (filament weight includes supports). The 4-wall / 35 % settings of rev B took 19.2 h and 467 g.</p>
</section><section class="page">
<h2><span class="n">4</span>Printing the parts (continued)</h2>
<h3>Slicer settings (PETG, 0.4 mm nozzle)</h3>
{table(["Setting", "Fast (recommended)", "Why"], [
    ["Layer height", "0.28 mm (Bambu “0.28mm Extra Draft”)", "about 20 % faster than 0.20 mm; use 0.20 mm only if you want a smoother look"],
    ["Walls / perimeters", "3", "there's no payload, so 3 walls are strong enough; the screw holes still get solid walls"],
    ["Top / bottom layers", "3 / 3", ""],
    ["Infill", "15 % gyroid", "parts are modelled solid, so infill sets weight; hollowing them in CAD was tested and made printing slower"],
    ["Nozzle / bed", "Bambu PETG Basic defaults (or 235–245 °C / 80 °C)", ""],
    ["Supports", "tree (auto), from build plate only", "only P2, P3, P4 need them"],
    ["Brim", "5 mm on P3, P4", "long thin parts lift at the ends"],
])}
<div class="warn"><b>Print P3 first and test-fit before printing the rest</b>
The servo pockets are the servo's 3D model + 0.3 mm. Slide an ST3215 into P3's open channel. If it's tight, set the slicer's XY hole/contour
compensation to −0.1 mm and reprint. If it's loose, a dab of hot glue is fine. The 4 horn-screw holes (Ø3.4 on a 14 mm circle) are a best guess:
hold the servo horn against the cheek and check the holes line up. If not, drill through the horn's own holes.</div>
<h3>Accents without a multi-material printer</h3>
<ul><li><b>Colour change by height</b> works for P1 (graphite flange, change at 6 mm) and P6 (change at 4.5 mm), and for P5's red ring (change at the ring layers).</li>
<li><b>Joint caps, light rings and strips</b> can be printed separately from <code>multi_colour/</code> and glued into their recesses, painted, or simply left out.</li></ul>
<h3>After printing</h3>
<ul><li>Remove supports, then run a 3.4 mm drill by hand through every screw hole.</li>
<li>Check each Ø25 horn hole: the servo horn must turn freely inside it.</li>
<li>Test-fit each servo in its pocket before assembly, and each clevis over its hub. The cheeks should slide on without forcing.</li>
<li>Total print time with the fast settings is about 11 h (see the table above). P3 and P4 take longest; print P3 first.</li></ul>
"""))

# ---------------------------------------------------------------- 5 wiring
pages.append(page(f"""
<h2><span class="n">5</span>Wiring</h2>
<h3>The arm: one supply, one bus</h3>
{WIRING_SVG}
<ol>
 <li>Set <b>both jumpers on the adapter to B</b> (USB mode). Position A is for driving it from a microcontroller's UART pins.</li>
 <li>Plug the 12 V supply into the adapter's 5.5 × 2.1 mm DC jack. The adapter accepts 9–12.6 V and passes it straight to the servos, so the supply voltage must match them (12 V servos → 12 V supply).</li>
 <li>Connect the adapter's servo port to J1, J1's second port to J2, and so on up to J5, using the 3-pin leads that come with the servos.</li>
 <li>Connect the adapter's USB-C to the Pi. The servos are powered only from the 12 V side.</li>
</ol>
<div class="note"><b>Power budget</b>Each servo can draw up to about 2.7 A at stall. A 5 A supply is plenty for normal moves, but not for all five stalled at once.
If the Pi reports bus errors when the arm works hard, the supply is sagging: slow the moves down, or use a 12 V 8–10 A supply.
Switch off at the wall socket, and never plug or unplug servo leads with the power on.</div>
<h3>Optional: the SG90 bench test rig (Arduino Uno + breadboard)</h3>
{BENCH_SVG}
<p>Upload <code>software/sg90_bench_test/sg90_bench_test.ino</code> with the Arduino IDE. Three SG90s stand in for the shoulder, elbow and wrist and replay the same pick-and-place waypoints
as the real arm, scaled to the SG90's 0–180° range. It's a cheap way to check timing and motion smoothness. The sketch hasn't been compiled or run yet.</p>
"""))

# ---------------------------------------------------------------- 6 software
pages.append(page(f"""
<h2><span class="n">6</span>Software setup &amp; servo IDs (Raspberry Pi)</h2>
<p>Every servo ships with the same ID (usually 1). Before assembly, give each one its joint's ID <b>one servo at a time</b>, then centre them all.
Put a label on each servo.</p>
<pre># on the Pi (Raspberry Pi OS)
python3 -m venv ~/ulna &amp;&amp; source ~/ulna/bin/activate
pip install feetech-servo-sdk numpy matplotlib
# copy the concept2/software folder to the Pi, then:
cd software
ls /dev/ttyACM* /dev/ttyUSB*          # find the adapter; edit PORT in ulna_servo_test.py if needed
python3 ulna_servo_test.py --dry-run --demo   # no hardware: check the script runs

# connect ONE servo + 12 V, then:
python3 ulna_servo_test.py --set-id 1   # base                    → label "J1"
python3 ulna_servo_test.py --set-id 2   # shoulder                → label "J2"
python3 ulna_servo_test.py --set-id 3   # elbow                   → label "J3"
python3 ulna_servo_test.py --set-id 4   # wrist pitch             → label "J4"
python3 ulna_servo_test.py --set-id 5   # wrist roll              → label "J5"

# chain all five, then:
python3 ulna_servo_test.py --scan       # should print [1, 2, 3, 4, 5]
python3 ulna_servo_test.py --home       # every servo to 2048 — do this BEFORE fitting horns</pre>
<div class="warn"><b>Untested on hardware</b>The script uses the PyPI <code>feetech-servo-sdk</code> 1.0.0 (import name <code>scservo_sdk</code>, checked) and Feetech's STS register
addresses (ID 5, torque 40, acceleration 41, goal position 42, speed 46, lock 55, present position 56). Run it on loose servos on the bench first.
If a joint moves the wrong way later, flip its entry in <code>DIRECTION</code> at the top of the script.</div>
<h3>Other tools that work with these servos</h3>
<ul>
 <li>{link("https://www.feetechrc.com/software.html", "Feetech FD debug software")} — the maker's tool for IDs, limits and live testing (Windows only).</li>
 <li>{link("https://github.com/huggingface/lerobot", "Hugging Face LeRobot")} — the SO-101 arm uses the same STS3215 servos and the same adapter (see the {link("https://huggingface.co/docs/lerobot/so101", "SO-101 docs")}). Its motor-setup and calibration tools are a good reference and will work on these servos.</li>
 <li>{link("https://pypi.org/project/feetech-servo-sdk/", "feetech-servo-sdk on PyPI")} — what <code>ulna_servo_test.py</code> uses.</li>
</ul>
<h3>Using the Arduino UNO Q instead of the Pi</h3>
<p>Do the same steps in a terminal on the UNO Q's Debian side (via a powered USB-C hub with the adapter plugged in). Everything above is plain Python,
so nothing changes except the port name.</p>
"""))

# ---------------------------------------------------------------- 7 assembly (2 pages)
STEPS = [
    ("step1.png", "Base + J1 servo", [
        "Servo J1 (ID 1) at position 2048, no horn fitted yet.",
        "Drop it into P1 from the top, shaft up and centred on the base. Its top face sits flush with the pedestal.",
        "Route its lead out through the cable slot at the rear.",
        "Fix it with the servo's screws, or a few dots of hot glue for a first build.",
        "Fit the J1 horn with the servo still at 2048."]),
    ("step2.png", "Turret + J2 servo", [
        "Screw P2's turntable to the J1 horn (horn screws through the turntable).",
        "Servo J2 (ID 2) at 2048: drop it into P2's open top, output spline on the <b>horn side</b> (your right as you face the front of the arm), down the slot and into the horn hole.",
        "Fit the J2 horn on the horn side. The servo's rear idle hub sits in the opposite hole.",
        "Leave a loop of J1→J2 lead behind the turret so the base can rotate ±150°."]),
    ("step3.png", "Upper arm P3 + J3 servo", [
        "Servo J3 (ID 3) at 2048: slide it into P3's open channel from the front, spline on the horn side, until it sits in the elbow pocket. Fit its horn.",
        "Spread P3's shoulder fork gently and slip it over the turret: the horn-side cheek meets the J2 horn, the other cheek the idle hub.",
        "With the arm pointing straight up, fit 4 × M3 screws through the horn-side cheek into the horn, and 1 × M3 through the other cheek into the idle hub.",
        "Press the black joint caps on to hide the screws."]),
    ("step4.png", "Forearm P4 + J4 servo", [
        "Same as P3: servo J4 (ID 4) at 2048 into P4's open channel, horn on.",
        "Fit P4's fork over P3's elbow hub (J3 horn + idle hub), arm straight, then screw it on and press the caps on.",
        "Run the bus lead along P3's open channel; secure it with cable ties through the slots, with a slack loop at the elbow."]),
    ("step5.png", "Wrist cartridge P5 + J5 servo", [
        "Servo J5 (ID 5) at 2048: drop it into P5 from the top, spline up, centred on the cartridge's axis. Fit its horn.",
        "Fit P5's clevis over P4's wrist hub (J4), straight, then screw it on and press the caps on.",
        "Leave a slack loop for the wrist pitch and roll."]),
    ("step6.png", "End effector P6", [
        "Put P6's graphite flange on the J5 horn with the jaws square to the arm.",
        "Fit 4 × M3 screws from the top, between the jaws, into the horn.",
        "Glue the grip pads into the jaws (optional).",
        "<b>Bolt P1 to the bench with 4 × M6, or clamp the flange — essential:</b> stretched out, the arm will tip the base over."]),
]
def step_html(i, s):
    im, title, items = s
    return f'<div class="step"><div>{img(im, "shot")}</div><div><h3><span class="num">{i}</span>{title}</h3><ol>' + "".join(f"<li>{x}</li>" for x in items) + "</ol></div></div>"

pages.append(page(f"""
<h2><span class="n">7</span>Assembly, step by step</h2>
<div class="note"><b>Horn side</b>Every servo's output spline + horn faces the same way: to your <b>right</b> as you face the front of the arm (the side the arm leans towards).
The rear idle hub faces left. The 4-hole cheek of each fork goes on the horn side; the 1-hole cheek goes on the idle side.</div>
<div class="note"><b>The golden rule</b>Before each horn goes on, the servo must be at position 2048 (run <code>--home</code>), and the part you're fitting must point
straight up / along the arm. That way the software's zero = arm straight up, and the joint limits come out the same both ways.</div>
<div class="grid3" style="margin-bottom:3mm">
 <div>{img("p2_top.png", "shot")}<div class="cap">P2: open-top cradle; J2 servo drops in.</div></div>
 <div>{img("p3_channel_servo.png", "shot")}<div class="cap">P3/P4: servo slides into the open channel.</div></div>
 <div>{img("p5_top_servo.png", "shot")}<div class="cap">P5: J5 servo drops in from the top.</div></div>
</div>
{"".join(step_html(i + 1, s) for i, s in enumerate(STEPS[:2]))}
"""))
pages.append(page(f"""
{"".join(step_html(i + 3, s) for i, s in enumerate(STEPS[2:]))}
<div class="note"><b>Before you power it</b>Move each joint slowly by hand (servos unpowered) through its range. Nothing should rub or catch, and no cable should pull tight.
Check every horn screw is snug. These are small plastic threads in the horn, so don't over-tighten.</div>
"""))

# ---------------------------------------------------------------- 8 first power
pages.append(page(f"""
<h2><span class="n">8</span>First power-up &amp; test</h2>
<ol>
 <li>Arm straight up by hand. Bench clear. Hand on the wall switch.</li>
 <li>Switch 12 V on, then run <code>python3 ulna_servo_test.py --scan</code> — expect <code>[1, 2, 3, 4, 5]</code>.</li>
 <li><code>--home</code>: the arm should hold straight up. If a joint jumps more than a few degrees, its horn went on off-centre: power off and refit it.</li>
 <li><code>--demo</code>: a slow pick-and-place between two points left and right of the base. If a joint moves the wrong way, power off and flip its <code>DIRECTION</code> entry.</li>
 <li>Feel the servos after a few minutes. Warm is fine; too hot to touch means it's working too hard — slow the moves or lower the payload.</li>
</ol>
<h3>Joint limits — keep them in software</h3>
{table(["Joint", "Servo", "Software limit", "What it hits beyond the limit"], [
    ["J1 base yaw", "ST3215", "±150°", "cable twist (no mechanical stop)"],
    ["J2 shoulder", "ST3215", "±100°", "upper arm meets the base pedestal at ≈ 105°"],
    ["J3 elbow", "ST3215", "±85°", "forearm meets the upper arm at ≈ 90°"],
    ["J4 wrist pitch", "ST3215", "±70°", "wrist cartridge meets the forearm at ≈ 75°"],
    ["J5 wrist roll", "ST3215", "±150°", "cable twist"],
])}
<p class="small">The limits come from clash checks in Fusion, one joint at a time, with a 5° margin. Some combined poses (shoulder far back + elbow folded) haven't been checked:
try new poses slowly, and use the kinematic simulator (section 9) first.</p>
<h3>Load check (worst case: arm straight out sideways, fast-printed parts)</h3>
{table(["Joint", "Load, no payload", "ST3215 rated / stall", "Share of rating", "Margin to stall", "With 100 g payload"], [
    ["J2 shoulder", "≈ 7.7 kg·cm", "10 / 30 kg·cm", "77 %", "3.9×", "≈ 11.3 kg·cm — over rating: fit the STS3250"],
    ["J3 elbow", "≈ 2.9 kg·cm", "10 / 30 kg·cm", "29 %", "10×", "≈ 5.1 kg·cm"],
    ["J4 wrist", "≈ 0.5 kg·cm", "10 / 30 kg·cm", "5 %", "59×", "≈ 1.5 kg·cm"],
])}
<div class="warn"><b>It will tip over unless it's fixed down</b>Stretched straight out, the arm's tipping force is about 3.3× what the base can resist.
Bolt the flange down (4 × M6), clamp it, or add ≈ 0.6 kg of ballast to the base.</div>
"""))

# ---------------------------------------------------------------- 9 simulation
pages.append(page(f"""
<h2><span class="n">9</span>Simulating the arm</h2>
<p>Yes — and you don't need any hardware for it. There are four levels, each building on the last:</p>
{table(["Level", "What it tells you", "What you need", "Status"], [
    ["1 · Fusion joints", "Does it move? Do parts clash? Range of each joint.", "The Fusion model (done): Drive Joints, Inspect → Interference.", "<span class='pill r'>done</span>"],
    ["2 · Kinematic sim (Python)", "Where the grip point can go; joint angles for a target; smooth paths; limit checks.", "<code>software/ulna_kinematics.py</code> (numpy + matplotlib) on any computer.", "<span class='pill r'>included, tested</span>"],
    ["3 · Physics sim (MuJoCo)", "Torque and speed under gravity and payload; whether servos saturate; tuning before real moves.", "A URDF/MJCF model of the arm (links, masses, joint axes, meshes) + servo actuator models + MuJoCo.", "<span class='pill'>next step</span>"],
    ["4 · Digital twin", "The same code drives the sim and the real arm; plan paths, record and replay, AI policies.", "Level 3 + LeRobot or ROS 2 / MoveIt, connected to the Pi.", "<span class='pill'>later</span>"],
])}
<div class="grid2">
 <div>{img("workspace.png")}<div class="cap">Level 2: grip-point workspace with the joint limits applied. Note the gap close to the base — the ±85° elbow limit stops the arm folding tight.</div></div>
 <div>{img("path.png")}<div class="cap">Level 2: the pick-and-place path used by <code>--demo</code> (an animated GIF is saved too).</div></div>
</div>
<pre>python3 ulna_kinematics.py          # self-test + workspace.png, path.png, pick_place.gif
python3 ulna_kinematics.py --show   # interactive 3-D window</pre>
<h3>How to do level 3 (physics)</h3>
<ol>
 <li>Export the Fusion model to URDF or MJCF with the {link("https://github.com/ACDC4Robot/Fusion360", "ACDC4Robot Fusion add-in")} (exports URDF, SDF and MJCF).
 The older {link("https://github.com/syuntoku14/fusion2urdf", "fusion2urdf")} also works but hasn't been updated since 2021. The model already has the 5 revolute joints and the right components.</li>
 <li>Give each link a mass (≈ 84 g P3, 77 g P4, 51 g P5, 10 g P6 with the fast print settings, + 55 g per servo).</li>
 <li>Model each servo as a position actuator with its torque limit (ST3215: ≈ 1 N·m rated, 2.9 N·m stall).</li>
 <li>Load it in {link("https://mujoco.org/", "MuJoCo")} (free; <code>pip install mujoco</code>), and replay the same waypoints <code>ulna_kinematics.py</code> generates.</li>
 <li>Watch the actuator forces: if a move needs more than the rated torque, slow it down or reduce the payload before you run it on the real arm.</li>
</ol>
"""))

# ---------------------------------------------------------------- 10 limits & troubleshooting
pages.append(page(f"""
<h2><span class="n">10</span>Known limits &amp; troubleshooting</h2>
<h3>Honest caveats for this first build</h3>
<ul>
 <li><b>Not yet built.</b> The model is clash-checked in Fusion, but nothing has been printed or powered. Expect to adjust fits.</li>
 <li><b>Servo fixing.</b> The pockets hold the servos by shape. Add screws through the servos' own mounting holes once you've seen where they land, or use hot glue for now.</li>
 <li><b>Horn screws.</b> The 14 mm hole circle is a best guess — check it against your horns before you print all the parts.</li>
 <li><b>Wrist cartridge corners.</b> The J5 pocket leaves thin walls (≈ 1.5 mm) at the four corners of P5's top rim. Print P5 with 5 walls if it feels weak.</li>
 <li><b>No gripper yet.</b> P6's jaws are fixed. A powered gripper should be its own module bolted to the P6 flange, so the arm stays unchanged.</li>
 <li><b>Cables run outside the joints.</b> Leave slack loops and keep J1/J5 within ±150°.</li>
 <li><b>No payload.</b> With 5 × ST3215 the shoulder is sized for the arm's own weight. For a gripper or payload, fit the STS3250 at J2 (same pocket).</li>
 <li><b>Tipping.</b> Always bolt or clamp the base; see section 8.</li>
</ul>
<h3>Troubleshooting</h3>
{table(["Symptom", "Likely cause", "Fix"], [
    ["<code>--scan</code> finds nothing", "Jumpers on A; wrong port; 12 V off", "Jumpers to B; <code>ls /dev/ttyACM*</code>; check the supply LED"],
    ["Finds some IDs, not all", "Two servos with the same ID; loose lead", "Re-ID one at a time; reseat the 3-pin plugs"],
    ["Joint jumps on <code>--home</code>", "Horn fitted off-centre", "Power off, remove the horn, <code>--home</code>, refit"],
    ["Joint moves the wrong way", "Servo mounted mirrored", "Flip its <code>DIRECTION</code> entry"],
    ["Arm sags / servo hot", "Load near the limit; supply sagging", "Slower moves, lower payload, bigger 12 V supply"],
    ["Bus errors during fast moves", "Supply voltage dips", "Check the 5 A rating; shorten or upgrade leads"],
    ["Part won't take the servo", "Print over-size", "XY compensation −0.1 mm, or sand the pocket"],
])}
"""))

# ---------------------------------------------------------------- 11 file index
pages.append(page(f"""
<h2><span class="n">11</span>File index (folder <code>ULNA/concept2</code>)</h2>
{table(["Path", "What it is"], [
    ["ULNA_Build_Guide.pdf", "this guide"],
    ["ULNA_concept2_revB.pdf + 01…06 PNG / svg/", "2-D drawing set rev B (dimensions for re-modelling in any CAD)"],
    ["3d/ULNA_concept2_stylised.f3d", "Fusion archive: components, timeline, joints, limits — open in Autodesk Fusion"],
    ["3d/ULNA_concept2_stylised.step", "the whole assembly for any CAD program"],
    ["3d/print/single_colour/*.stl", "6 print-ready parts, one colour, already in print orientation"],
    ["3d/print/multi_colour/*.stl", "the same parts split by colour (load each part's files together)"],
    ["3d/print/bambu_X1C_PETG_fast/*.3mf", "ready-sliced Bambu Studio projects (X1C, PETG, fast settings)"],
    ["3d/ULNA_concept2_hero.png", "render"],
    ["software/ulna_kinematics.py", "kinematic simulator: FK/IK, workspace, path animation (tested)"],
    ["software/ulna_servo_test.py", "set IDs, scan, home, demo on the real servos (dry-run tested; untested on hardware)"],
    ["software/sg90_bench_test/", "Arduino Uno sketch for the SG90 bench rig (not compiled yet)"],
    ["source/", "scripts that generate the drawings, this guide and the Fusion model"],
])}
<h3>Shopping links (full addresses)</h3>
<ul class="small urls"><li>https://openelab.io/products/feetech-sts3215-c018-servo-12v</li><li>https://www.waveshare.com/st3215-servo.htm?sku=22414</li><li>https://openelab.io/products/feetech-sts3250-c002-servo-12v</li><li>https://www.waveshare.com/bus-servo-adapter-a.htm</li><li>https://thepihut.com/products/meanwell-12v-5a-60w-power-supply-gst60a12-p1j</li><li>https://thepihut.com/products/kettle-type-power-cable-2m-iec-c13-uk</li><li>https://www.prusa3d.com/product/prusament-petg-signal-white-1kg/</li><li>https://www.prusa3d.com/product/prusament-petg-jet-black-1kg/</li><li>https://www.prusa3d.com/product/prusament-petg-carmine-red-1kg/</li><li>https://thepihut.com/products/raspberry-pi-breadboard-half-size</li><li>https://thepihut.com/products/premium-male-male-jumper-wires-20-x-6-150mm</li><li>https://cpc.farnell.com/pro-elec/pell0024/5v-3a-uk-plug-2-1mm/dp/PW04599</li><li>https://cpc.farnell.com/tiger-power-supplies/tgr101/dc-socket-2-1mm-x-5-5mm-to-screw/dp/CN24154</li><li>https://thepihut.com/products/in-line-power-switch-for-2-1mm-barrel-jack</li></ul>
<h3>Reference links</h3>
<ul>
 <li>Servo 3D model (STEP) used for the pockets: {link("https://github.com/TheRobotStudio/SO-ARM100/blob/main/STEP/SO100/STS3215_03a.step")}</li>
 <li>Bus adapter docs: {link("https://docs.waveshare.com/Bus_Servo_Adapter_A")}</li>
 <li>Arduino UNO Q docs: {link("https://docs.arduino.cc/hardware/uno-q/")}</li>
 <li>LeRobot SO-101 (same servos): {link("https://huggingface.co/docs/lerobot/so101")}</li>
</ul>

"""))

doc = f"<!doctype html><html><head><meta charset='utf-8'><title>ULNA Build Guide</title><style>{CSS}</style></head><body>{''.join(pages)}</body></html>"
open(OUT_HTML, "w").write(doc)
subprocess.run([CHROME, "--headless=new", "--disable-gpu", "--no-pdf-header-footer", "--allow-file-access-from-files",
                f"--print-to-pdf={OUT_PDF}", f"file://{OUT_HTML}"], check=True, capture_output=True)
print("wrote", OUT_PDF)
