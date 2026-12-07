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
ws = wb.active; ws.title = "Build18 order"
head(ws, ["Part", "Qty", "Unit", "Total", "Link"], [70, 6, 10, 11, 60])
r = 2
for s in d["sections"]:
    ws.cell(r, 1, s["title"].strip("\u2014 ")).font = B
    for k in range(1, 6): ws.cell(r, k).fill = SEC
    r += 1
    for it in s["items"]:
        for k, v in enumerate([it["name"], it["qty"], it["unit"], round(it["qty"] * it["unit"], 2)], 1): ws.cell(r, k, v)
        link(ws.cell(r, 5), it.get("link"))
        for k in (3, 4): ws.cell(r, k).number_format = "$#,##0.00"
        r += 1
tot = round(sum(i["qty"] * i["unit"] for s_ in d["sections"] for i in s_["items"]), 2)
r += 1
for lab, v in (("TOTAL including shipping", tot), ("Budget", 500), ("Remaining", round(500 - tot, 2))):
    ws.cell(r, 1, lab).font = B; ws.cell(r, 4, v).number_format = "$#,##0.00"; r += 1
r += 1
for n in d.get("notes", []): ws.cell(r, 1, n.lstrip("- ")); r += 1
wrap(ws)
t2 = wb.create_sheet("Team purchases")
head(t2, ["Part", "Qty", "Approx $", "Needed?", "Why"], [58, 6, 10, 20, 78])
T = [("1.5KE22A unidirectional TVS diode (P6KE22A also works)", 1, 2, "Yes", "Protects the lift driver when the lift coasts down"),
 ("Schottky diode, >= 5 A (already owned)", 1, 0, "Yes", "D3, in series in the lift fuse branch; check its rating on arrival"),
 ("ESP32-DevKitC V4 38-pin WROOM-32(E), 2-pack", 1, 16, "Recommended spare", "Socketed, so a dead board is a 1-minute swap"),
 ("Waveshare Bus Servo Adapter (A), spare", 1, 10, "If the backup arm has none", "The head pan uses the backup arm's adapter")]
for i, row in enumerate(T, 2):
    for k, v in enumerate(row, 1): t2.cell(i, k, v)
    t2.cell(i, 3).number_format = "$#,##0.00"
wrap(t2)
t3 = wb.create_sheet("Already owned (confirm)")
head(t3, ["Part", "Notes"], [52, 80])
for i, row in enumerate([("SO-ARM100, 12 V, plus a backup arm and spare STS3215 servos", "Confirmed by the team"), ("Waveshare bus servo adapter", "Confirmed by the team"),
 ("ThinkPad P1 Gen 7", "Ubuntu 22.04 + ROS 2 Humble"), ("USB hub", "Confirmed by the team"), ("3x MT-1704HS168A NEMA 17", "Confirmed; motor constants are estimates"), ("Spare 7.4 V STS3215 servos", "One is the head pan servo (ID 7, on its own 7 V bus)"),
 ("3x TMC2209 stepper drivers", "Assumed; check count and that the UART pin is available"), ("ESP32 DevKitC 38-pin", "Confirmed; check 38-pin"),
 ("V-slot wheels / gantry parts, limit switches, M3 hardware, hookup wire", "Confirmed; check wheel count"), ("4x 608 bearings, M5 hardware", "Assumed"),
 ("Bambu A1 and filament", "Confirmed"), ("Storage bin for the basket", "Assumed; basket position depends on the open arm-mount decision"),
 ("ATC fuses 10/5/5/3/2 A, inline holder for F7, resistors, 470 and 220 uF capacitors, 1N4007, heat shrink", "Assumed lab stock"), ("3 m USB extension", "Assumed")], 2):
    for k, v in enumerate(row, 1): t3.cell(i, k, v)
wrap(t3)
out = os.path.join(H, "..", "AutoCart Parts List.xlsx"); wb.save(out); print("saved", os.path.normpath(out))
