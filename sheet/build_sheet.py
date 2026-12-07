"""Build the Build18 parts-list spreadsheet from sheet/parts.json.

Usage (from the project folder):  python3 sheet/build_sheet.py "AutoCart Parts List.xlsx"
Edit parts.json, not the xlsx. Items or notes with a "change" field are highlighted and listed in the change log.
"""
import json, os, sys
from openpyxl import Workbook
from openpyxl.styles import Font, PatternFill, Alignment, Border, Side
from openpyxl.comments import Comment

HERE = os.path.dirname(os.path.abspath(__file__))
data = json.load(open(os.path.join(HERE, "parts.json")))
out = sys.argv[1] if len(sys.argv) > 1 else "AutoCart Parts List.xlsx"

F = "Arial"
orange = PatternFill("solid", fgColor="F6B26B"); grey = PatternFill("solid", fgColor="EFEFEF")
hl = PatternFill("solid", fgColor="FFF2CC"); thin = Side(style="thin", color="000000")
wb = Workbook(); ws = wb.active; ws.title = "Sheet1"
hdr = ["Part Name", "Quantity", "Unit Cost", "Total Cost", "Link", "Who will purchase? (Build18/Ourselves)", "",
       "Replacement Option Quantity", "Replacement Option Unit Cost", "Replacement Option Link", "Notes (vendor, specs, price status)"]
for i, h in enumerate(hdr, 1):
    c = ws.cell(1, i, h); c.font = Font(name=F, bold=True); c.alignment = Alignment(wrap_text=True, vertical="center")
    if h: c.fill = orange; c.border = Border(top=thin, bottom=thin, left=thin, right=thin)

link_font = Font(name=F, color="1155CC", underline="single")
changes = []
r = 2
for sec in data["sections"]:
    ws.cell(r, 1, sec["title"]).font = Font(name=F, bold=True, italic=True)
    for col in range(1, 12): ws.cell(r, col).fill = grey
    r += 1
    for it in sec["items"]:
        vals = {1: it["name"], 2: it["qty"], 3: it["unit"], 4: round(it["qty"] * it["unit"], 2), 5: it["link"], 6: it.get("who") or "Build18",
                8: it.get("rqty"), 9: it.get("runit"), 10: it.get("rlink"), 11: it.get("note")}
        for col, v in vals.items():
            c = ws.cell(r, col, v); c.font = Font(name=F)
        for col in (5, 10):
            if vals[col]: ws.cell(r, col).hyperlink = vals[col]; ws.cell(r, col).font = link_font
        for col in (3, 4, 9): ws.cell(r, col).number_format = '$#,##0.00'
        if it.get("change"):
            for col in range(1, 12): ws.cell(r, col).fill = hl
            ws.cell(r, 1).comment = Comment(it["change"], "AutoCart"); changes.append(it["change"])
        r += 1
last = r - 1
r += 1
ws.cell(r, 1, "TOTAL (incl. shipping)").font = Font(name=F, bold=True)
ws.cell(r, 4, round(sum(i["qty"] * i["unit"] for s_ in data["sections"] for i in s_["items"]), 2)); ws.cell(r, 4).number_format = '$#,##0.00'; ws.cell(r, 4).font = Font(name=F, bold=True); tot = r
r += 1; ws.cell(r, 1, "Approved budget (Track 2)").font = Font(name=F); ws.cell(r, 4, 500); ws.cell(r, 4).number_format = '$#,##0.00'
ws.cell(r, 4).font = Font(name=F, color="0000FF"); ws.cell(r, 4).comment = Comment("Budget per user: $500 Track 2 approval.", "AutoCart")
r += 1; ws.cell(r, 1, "Remaining (buffer for Amazon price changes / tariffs)").font = Font(name=F)
ws.cell(r, 4, round(500 - ws.cell(tot, 4).value, 2)); ws.cell(r, 4).number_format = '$#,##0.00'
r += 2
ws.cell(r, 1, "SPECIAL NOTES & IMPORTANT INFORMATION").font = Font(name=F, bold=True); r += 1
for n in data["notes"]:
    text, ch = (n["text"], n.get("change")) if isinstance(n, dict) else (n, None)
    ws.cell(r, 1, text).font = Font(name=F)
    if ch:
        for col in range(1, 12): ws.cell(r, col).fill = hl
        ws.cell(r, 1).comment = Comment(ch, "AutoCart"); changes.append(ch)
    r += 1
r += 1
ws.cell(r, 1, "YOU DO NOT NEED TO ORDER YOUR OWN FILAMENTS").font = Font(name=F, bold=True)
ws.cell(r, 5, "T-Shirt Details for all members (for Demo Day)").font = Font(name=F, bold=True); r += 1
for col, h in ((1, "TechSpark 3D Print Use"), (2, "Quantity"), (3, "AndrewID of printer user"), (5, "Team Member Name"), (6, "Tshirt Size")):
    c = ws.cell(r, col, h); c.font = Font(name=F, bold=True); c.fill = orange
r += 1
p = data.get("printing", {"use": "☐ No", "qty": "0 - all parts printed on Software/head lead's own Bambu A1 with own filament", "andrew": "n/a"})
ws.cell(r, 1, p["use"]); ws.cell(r, 2, p["qty"]); ws.cell(r, 3, p["andrew"])
if p.get("change"):
    for col in (1, 2, 3): ws.cell(r, col).fill = hl
    ws.cell(r, 1).comment = Comment(p["change"], "AutoCart")
for i, (name, size) in enumerate(data["shirts"]):
    ws.cell(r + i, 5, name).font = Font(name=F); ws.cell(r + i, 6, size).font = Font(name=F)
r += max(len(data["shirts"]), 1) + 1
log = changes + data.get("change_log_extra", [])
if log and data.get("show_change_log", True):
    ws.cell(r, 1, "CHANGE LOG (highlighted rows)").font = Font(name=F, bold=True); ws.cell(r, 1).fill = hl; r += 1
    for m in dict.fromkeys(log):
        ws.cell(r, 1, "- " + m).font = Font(name=F); r += 1
for i, w in enumerate([58, 9, 10, 11, 40, 22, 3, 14, 14, 40, 80]):
    ws.column_dimensions[chr(65 + i)].width = w
ws.freeze_panes = "A2"
wb.save(out)
total = sum(it["qty"] * it["unit"] for s in data["sections"] for it in s["items"])
print(f"saved {out}  total ${total:.2f}  buffer ${500 - total:.2f}")
