"""Contact sheet + 4-pose overview strip from renders/ (PIL)."""
import os, sys
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
R = os.path.join(HERE, "..", "renders")
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
FONTB = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
POSES = [("stow_drive", "Drive / stow", "bridge z_s 300: whole bridge above the 185 lidar plane, arms folded over the spines"),
         ("floor_pick", "Floor-shelf pick", "bridge at its low stop (z_s 235); front arm out 120 mm on its slider, grips a 50 mm cube on a 40 mm board"),
         ("high_pick", "High-shelf pick", "bridge z_s 660; front arm reaches a cube on the 800 mm board, 60 mm in from the face"),
         ("bimanual", "Bimanual", "both arms lift one 320 mm item over the basket front (z_s 450); the basket rides with them")]
VIEWS = [("iso", "iso"), ("front", "front (from the shelf side, +X)"), ("side", "side (from +Y, drive direction)"), ("top", "top")]
f = lambda s, b=False: ImageFont.truetype(FONTB if b else FONT, s)


def fit(im, w, h, bg=(176, 178, 184)):
    im = im.copy(); im.thumbnail((w, h), Image.LANCZOS)
    out = Image.new("RGB", (w, h), bg); out.paste(im, ((w - im.width) // 2, (h - im.height) // 2))
    return out


def sheet():
    tw, th, lw, hh = 440, 550, 300, 84
    W = lw + tw * 4; H = hh + th * 4 + 70
    S = Image.new("RGB", (W, H), (246, 246, 244)); d = ImageDraw.Draw(S)
    d.text((16, 14), "AutoCart bimanual two-rail lift - concept (box model, 2026-11-24)", font=f(26, True), fill=(20, 20, 22))
    for j, (v, lab) in enumerate(VIEWS):
        d.text((lw + j * tw + 10, hh - 6), lab, font=f(17), fill=(60, 60, 64), anchor="lb")
    for i, (p, title, desc) in enumerate(POSES):
        y = hh + i * th
        d.text((16, y + 20), title, font=f(24, True), fill=(20, 20, 22))
        words, line, yy = desc.split(), "", y + 60
        for wd in words:
            if d.textlength(line + " " + wd, font=f(16)) > lw - 30:
                d.text((16, yy), line.strip(), font=f(16), fill=(70, 70, 74)); yy += 22; line = ""
            line += " " + wd
        d.text((16, yy), line.strip(), font=f(16), fill=(70, 70, 74))
        for j, (v, _) in enumerate(VIEWS):
            fp = os.path.join(R, "%s_%s.png" % (p, v))
            if os.path.exists(fp):
                S.paste(fit(Image.open(fp).convert("RGB"), tw - 6, th - 6), (lw + j * tw + 3, y + 3))
    d.text((16, H - 50), "Base = today's rev H2 meshes. Concept frame/bridge/sliders/bin = simplified CadQuery parts at real dimensions; SO-100 = vendor URDF meshes posed by IK. "
           "Shelf posts nearest the camera are hidden.", font=f(15), fill=(90, 90, 94))
    S.save(os.path.join(R, "contact_sheet.png"))


def strip():
    tw, th = 700, 875
    S = Image.new("RGB", (tw * 4, th + 90), (246, 246, 244)); d = ImageDraw.Draw(S)
    for i, (p, title, _) in enumerate(POSES):
        fp = os.path.join(R, "%s_iso.png" % p)
        if os.path.exists(fp):
            S.paste(fit(Image.open(fp).convert("RGB"), tw - 8, th - 8), (i * tw + 4, 4))
        d.text((i * tw + tw // 2, th + 40), title, font=f(30, True), fill=(20, 20, 22), anchor="mm")
    S.save(os.path.join(R, "overview_iso.png"))


if __name__ == "__main__":
    sheet(); strip(); print("SHEET_DONE")
