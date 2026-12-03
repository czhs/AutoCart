"""Build 'AutoCart Parts List.xlsx' for the team (no personal details): python3 sheet/build_team_sheet.py"""
import json, os
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment
H = os.path.dirname(os.path.abspath(__file__)); d = json.load(open(os.path.join(H, "parts.json")))
B, HD, SEC = Font(name="Arial", bold=True), PatternFill("solid", fgColor="F6B26B"), PatternFill("solid", fgColor="EFEFEF")
wb = Workbook()
def head(ws, cols, widths):
    for i, (c, w) in enumerate(zip(cols, widths), 1):
        x = ws.cell(1, i, c); x.font = B; x.fill = HD; ws.column_dimensions[chr(64 + i)].width = w
    ws.freeze_panes = "A2"
def wrap(ws):
    for row in ws.iter_rows(min_row=2):
        for c in row:
            c.font = Font(name="Arial", bold=c.font.b, underline=c.font.u, color=c.font.color); c.alignment = Alignment(wrap_text=True, vertical="top")
def link(c, u):
    if u: c.value = u; c.hyperlink = u; c.font = Font(name="Arial", color="1155CC", underline="single")
ws = wb.active; ws.title = "Build18 order (frozen)"
head(ws, ["Part", "Qty", "Unit", "Total", "Link", "Current use"], [62, 6, 10, 11, 48, 52])
USE = [("DSS-M15S", "1 for head pan while that design stands; 1 spare (gripper servo no longer used)"),
       ("T8 lead screw", "Spare/fallback. The design uses the team-bought TR8x8"),
       ("relay with pre-wired", "1 used for the e-stop, 4 spare"), ("Flexible shaft coupler", "Being replaced by the clamp-style coupler; keep as spare"),
       ("GT2 6mm belt", "Stage belt. Depends on the open arm-platform decision"), ("UVC camera", "Wrist camera on the SO-100"),
       ("DFR1015", "5 V for the head servo. Depends on the open head decision")]
r = 2
for s in d["sections"]:
    ws.cell(r, 1, s["title"].strip("— ")).font = B
    for k in range(1, 7): ws.cell(r, k).fill = SEC
    r += 1
    for it in s["items"]:
        for k, v in enumerate([it["name"], it["qty"], it["unit"], f"=B{r}*C{r}"], 1): ws.cell(r, k, v)
        link(ws.cell(r, 5), it.get("link"))
        ws.cell(r, 6, next((u for n, u in USE if n in it["name"]), ""))
        for k in (3, 4): ws.cell(r, k).number_format = "$#,##0.00"
        r += 1
last = r - 1
r += 1; t = r
for lab, f in (("TOTAL including shipping", f"=SUM(D2:D{last})"), ("Budget", 500), ("Remaining", f"=D{t+1}-D{t}")):
    ws.cell(r, 1, lab).font = B; ws.cell(r, 4, f).number_format = "$#,##0.00"; r += 1
ws.cell(r + 1, 1, "Frozen 2026-11-22. Amazon prices are estimates.")
wrap(ws)
t2 = wb.create_sheet("Team purchases")
head(t2, ["Part", "Qty", "Low $", "High $", "Needed?", "Why / search terms"], [58, 6, 9, 9, 24, 78])
T = [("TR8x8 lead screw, LEAD 8 mm, 4-start, 1000 mm, with brass flange nut", 1, 10, 15, "Yes", "Lift screw. One turn must move the nut 8 mm. Cut to 780 mm"),
 ("8 mm two-piece clamp shaft collar, OD <= 19, width <= 10", 1, 8, 10, "Yes", "Upper lift collar: '8mm bore double split clamp shaft collar aluminum'"),
 ("D16 x 8 mm set-screw shaft collar", 1, 5, 8, "Yes", "Lower lift collar"),
 ("5-to-8 mm clamp flexible coupler, D20 x L25", 1, 7, 9, "Yes", "'5mm to 8mm clamp flexible shaft coupling D20 L25'"),
 ("1.5KE22A unidirectional TVS diode (P6KE22A also works)", 1, 1, 2, "Yes", "Protects the lift driver if power is lost with the lift raised"),
 ("ESP32-DevKitC V4 38-pin WROOM-32(E), 2-pack", 1, 16, 16, "Recommended spare", "'ESP32 DevKitC V4 WROOM-32E 38 pin CP2102 2 pack'"),
 ("2.54 mm female headers, 40-pin x10", 1, 6, 6, "If not in stock", "ESP32 and driver sockets"),
 ("5.08 mm PCB screw terminal assortment", 1, 8, 8, "If not in stock", "Motor and driver terminals"),
 ("XT30 connector pairs, 10-pack", 1, 8, 8, "If not in stock", "SO-100 12 V lead"),
 ("3 m USB-A extension, second one", 1, 7, 7, "If not in stock", "Wrist camera run"),
 ("2020 corner bracket 20-pack", 1, 10, 12, "Recommended spare", "Base uses 18 of 20 brackets on the order"),
 ("FIT0185 spare drive motor", 1, 25, 30, "Recommended spare", "Confirm whether it was already ordered"),
 ("Waveshare Bus Servo Adapter (A), spare", 1, 10, 10, "If backup arm has none", "Single point of failure on the arm")]
for i, row in enumerate(T, 2):
    for k, v in enumerate(row, 1): t2.cell(i, k, v)
    for k in (3, 4): t2.cell(i, k).number_format = "$#,##0.00"
e = len(T) + 1
for j, (lab, cond) in enumerate((("Needed for sure", "Yes"), ("Recommended spares", "Recommended spare"))):
    t2.cell(e + 2 + j, 1, lab).font = B
    for k, L in ((3, "C"), (4, "D")): t2.cell(e + 2 + j, k, f'=SUMIF(E2:E{e},"{cond}",{L}2:{L}{e})').number_format = "$#,##0.00"
t2.cell(e + 5, 1, "Price estimates. Arm-platform parts are not listed: that decision is open. The elbow servos are no longer needed.")
wrap(t2)
t3 = wb.create_sheet("Already owned (confirm)")
head(t3, ["Part", "Notes"], [52, 80])
for i, row in enumerate([("SO-ARM100, 12 V, plus a backup arm and spare STS3215 servos", "Confirmed by the team"), ("Waveshare bus servo adapter", "Confirmed by the team"),
 ("ThinkPad P1 Gen 7", "Ubuntu 22.04 + ROS 2 Humble"), ("USB hub", "Confirmed by the team"), ("3x MT-1704HS168A NEMA 17", "Confirmed; motor constants are estimates"),
 ("3x TMC2209 stepper drivers", "Assumed; check count and that the UART pin is available"), ("ESP32 DevKitC 38-pin", "Confirmed; check 38-pin"),
 ("V-slot wheels / gantry parts, limit switches, M3 hardware, hookup wire", "Confirmed; check wheel count"), ("4x 608 bearings, M5 hardware", "Assumed"),
 ("Bambu A1 and filament", "Confirmed"), ("Storage bin for the basket", "Assumed; basket design is open"),
 ("ATC fuses 10/5/5/3/2 A, inline holder for F7, resistors, 470 and 220 uF capacitors, 1N4007, heat shrink", "Assumed lab stock"), ("3 m USB extension", "Assumed")], 2):
    for k, v in enumerate(row, 1): t3.cell(i, k, v)
wrap(t3)
out = os.path.join(H, "..", "AutoCart Parts List.xlsx"); wb.save(out); print("saved", os.path.normpath(out))
