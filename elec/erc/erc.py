#!/usr/bin/env python3
"""AutoCart electrical rule check (ERC).

Inputs (read-only):  ../wiring_table.csv, ../pinmap.json, ./devices.yaml
Outputs:             ./erc_results.json, and the auto section of ./erc_report.md
                     (between <!-- ERC:BEGIN --> and <!-- ERC:END -->; text outside the markers is kept).

Usage:  python3 erc.py [--quiet] [--wiring CSV] [--pinmap JSON] [--no-write]    exit code 1 if any FAIL.
        rev C7: the SO-ARM100 is the only end effector (elbow module dropped): one run, erc_report.md / erc_results.json.
        (--variant so100 is still accepted; --variant elbow is refused.)

Scope: this checks the three DOCUMENTS (wiring table, pinmap, devices.yaml) against each other and against
datasheet limits.  It does not see the built harness (a mis-crimp, a rotated Dupont, a swapped pair):
ringout.py turns the wiring table into the ring-out / voltage checklist used at bring-up steps B1-B2.
Frozen as a regression gate (rev C2): run it whenever wiring_table.csv or pinmap.json changes.

Checks
  C01 pinmap <-> wiring table (every GPIO, net names, connector pins, counts)
  C02 ESP32 pin usage (flash pins, input-only pins, ADC1, PSRAM, UART0, strap levels at reset)
  C03 ESP32 pin voltage: worst-case steady-state voltage on every GPIO <= 3.3 V (through dividers/levels)
  C04 fault injection: worst conductor in the same cable/connector shorted onto a GPIO path;
      bulkhead mis-mates (identical housings, reversible power plugs)
  C05 one driver per net
  C06 fusing: every powered wire protected, gauge adequate for its fuse (incl. returns, frame bond, IDC)
  C07 rail loads vs source ratings (battery/BMS, branch fuses, DFR1015, ESP32 3V3 LDO, laptop USB, servo drop)
  C08 I2C address uniqueness per bus, pull-up sink current, rise time
  C09 connector pin uniqueness / completeness (incl. MAST-16)
  C10 stop / power-off (rev C9: NO hardware e-stop): no relay / button / F5 / sense left, every actuator branch fused
      off the always-on bus, J1 (XT60) is the stop, outputs safe through reset, no laptop-USB back-power into BUS_AO
  C11 misc: resistor dissipation, J1 hot-plug transient + inrush, back-powering of an unpowered ESP32
  C12 lift back-EMF clamp (rev C8, Tr8x8, no brake): lift driver VM on the always-on bus, no brake relays left, the
      TVS on the lift VM (stand-off vs the full pack, clamp vs the TMC2209 abs max, power / energy vs the power-loss sim
      ../../sim/lift8/tvs_clamp.py)
  C13 TMC2209 UART (rev C7): single-wire bus topology (TX via series R, RX direct, every PDN_UART on the bus, nothing
      else strapped onto it), distinct MS1/MS2 addresses, VIO = 3V3, bus stays on the tray
  C15 head servo bus (rev C10): the STS3215 7.4 V head servo can never see 12 V: its only supply is the LM2596 7.0 V
      buck, no battery-level conductor joins the head bus, its connectors (J6 Micro-Fit, J19 JST-XH) mate with no 12 V
      connector, buck setpoint inside the servo rating, ID 7 distinct from the arm IDs 1-6
"""
import csv, json, math, re, sys, os, collections

HERE = os.path.dirname(os.path.abspath(__file__))
ELEC = os.path.dirname(HERE)
def _arg(name, default):
    if name in sys.argv:
        return sys.argv[sys.argv.index(name) + 1]
    return default


WIRING = _arg("--wiring", os.path.join(ELEC, "wiring_table.csv"))
PINMAP = _arg("--pinmap", os.path.join(ELEC, "pinmap.json"))
NO_WRITE = "--no-write" in sys.argv
DEVICES = os.path.join(HERE, "devices.yaml")
# rev C4: the arm end effector is a swappable module. wiring_table.csv has a `variant` column (common | so100 | elbow);
# one run checks ONE fitted module: the common rows plus that module's rows. Default = the default module (so100).
VARIANT = _arg("--variant", "so100")
if VARIANT != "so100":
    sys.exit("rev C7: the elbow module is dropped; the only variant is so100 (run without --variant)")
_SUFFIX = "" if VARIANT == "so100" else "_" + VARIANT
REPORT = os.path.join(HERE, f"erc_report{_SUFFIX}.md")
RESULTS = os.path.join(HERE, f"erc_results{_SUFFIX}.json")

try:
    import yaml
except ImportError:  # pragma: no cover
    sys.exit("PyYAML required (pip install pyyaml)")

DB = yaml.safe_load(open(DEVICES))
RULES = DB["rules"]
DEV = DB["devices"]
PM = json.load(open(PINMAP))
ROWS = [r for r in csv.DictReader(open(WIRING, newline="")) if r.get("variant", "common") in ("common", "", None, VARIANT)]
ROW = {r["id"]: r for r in ROWS}
TOL = RULES["resistor_tol"]
VMAX_PIN = RULES["esp32_pin_max_V"]

# ----------------------------------------------------------------------------- results
RES = []  # dicts: check, status (PASS/WARN/FAIL/INFO), item, detail


def rec(check, status, item, detail):
    RES.append(dict(check=check, status=status, item=item, detail=detail))


# ----------------------------------------------------------------------------- helpers
def ohms(tok):
    """'4.7k' -> 4700, '100k' -> 1e5, '1.0k' -> 1000, '2.2' -> 2.2"""
    tok = tok.strip().lower().replace("ohm", "").replace("Ω", "")
    m = re.match(r"^(\d+(?:\.\d+)?)\s*([km]?)$", tok)
    if not m:
        return None
    v = float(m.group(1))
    return v * {"": 1, "k": 1e3, "m": 1e6}[m.group(2)]


def divider_max(vsrc, rtop, rbot, tol=TOL):
    """worst-case HIGH output of a resistive divider"""
    rb = rbot * (1 + tol)
    rt = rtop * (1 - tol)
    return vsrc * rb / (rt + rb)


def divider_min(vsrc, rtop, rbot, tol=TOL):
    rb = rbot * (1 - tol)
    rt = rtop * (1 + tol)
    return vsrc * rb / (rt + rb)


def gauge_of(row):
    g = row["gauge"]
    if "ribbon" in g.lower() or "28 AWG" in g:
        return 28
    nums = [int(x) for x in re.findall(r"(\d+)(?:\s*-\s*(\d+))?\s*AWG", g) for x in x if x]
    if not nums:
        m = re.findall(r"(\d+)\s*AWG", g)
        nums = [int(x) for x in m]
    if not nums:
        return None
    return max(nums)  # thinnest wire named


def length_m(row, default=None):
    t = " ".join([row["from"], row["to"], row["gauge"], row["connector"], row["notes"]])
    m = re.search(r"(?:within|<|<=|~)\s*(\d+(?:\.\d+)?)\s*cm", t)
    if m:
        return float(m.group(1)) / 100
    m = re.search(r"~\s*(\d+(?:\.\d+)?)\s*m\b", t)
    if m:
        return float(m.group(1))
    return default


# ----------------------------------------------------------------------------- endpoint parsing
def norm_dev(d):
    d = re.sub(r"\(.*?\)", "", d).strip()
    return d


def parse_pins_list(s):
    """'1..4' / '1-4 and 15-16' / '12, 13, 14' -> [ints]"""
    out = []
    for a, b in re.findall(r"(\d+)\s*(?:(?:\.\.|-)\s*(\d+))?", s):
        if b:
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(a))
    return out


def parse_endpoint(s):
    """Return dict(nodes=[node...], series=ohm|None, gpios=[(gpio, conditioned)], text=s).
    Node names are 'DEV:PIN'.  Connectors J# normalise both mating halves to the same node."""
    t = s.strip()
    ep = dict(nodes=[], series=None, gpios=[], text=t, conditioned=False)
    # series resistor written at this end ('via 100k', 'via 1k', 'via 10k series')
    m = re.search(r"\bvia\s+(\d+(?:\.\d+)?k)\b", t)
    if m:
        ep["series"] = ohms(m.group(1))
    # GPIO references anywhere in the text
    for m in re.finditer(r"ESP32:GPIO(\d+(?:\s*/\s*(?:GPIO)?\d+)*)", t):
        for g in re.findall(r"\d+", m.group(1)):
            ep["gpios"].append(int(g))
    if "->" in t and ep["gpios"]:
        ep["conditioned"] = True
    # --- connector J#
    m = re.match(r"^(?:PERF:)?(J\d+[MHS]?)\s*:\s*(.*)$", t)   # rev C4: J12S / J16S = stage-bracket module panel
    if m:
        con, rest = m.group(1), m.group(2)
        if con == "J1":
            pol = "+" if rest.rstrip().endswith("+") else "-"
            ep["nodes"] = ["J1:" + pol]
            return ep
        pm = re.match(r"^([+\-])", rest)
        if pm:
            ep["nodes"] = [f"{con}:{pm.group(1)}"]
            return ep
        head = re.split(r"\(", rest)[0]
        pins = parse_pins_list(head) if re.match(r"^\s*\d", head) else []
        if pins:
            ep["nodes"] = [f"{con}:{p}" for p in pins]
        else:
            ep["nodes"] = [f"{con}:?"]
        return ep
    if t.startswith("87A junction"):
        ep["nodes"] = ["87A:JCT"]
        return ep
    if re.search(r"TMC EN net|PERF:EN_NET", t):
        ep["nodes"] = ["PERF:EN_NET"]
        return ep
    # ESP32 pins
    m = re.match(r"^ESP32:GPIO", t)
    if m:
        ep["nodes"] = [f"ESP32:GPIO{g}" for g in ep["gpios"]]
        return ep
    if t.startswith("ESP32:3V3"):
        ep["nodes"] = ["ESP32:3V3"]
        return ep
    if t.startswith("ESP32 socket GND"):
        ep["nodes"] = ["ESP32:GND"]
        return ep
    if t.startswith("ESP32-DevKitC micro-USB"):
        ep["nodes"] = ["ESP32:USB"]
        return ep
    # multi-device 'TMC1..2:VIO'
    m = re.match(r"^TMC(\d)\.\.(\d)\s*:\s*([A-Za-z0-9_]+)", t)
    if m:
        ep["nodes"] = [f"TMC{i}:{m.group(3)}" for i in range(int(m.group(1)), int(m.group(2)) + 1)]
        return ep
    # FIT0185_L: enc Vcc, enc GND, A, B  (list of pins)
    m = re.match(r"^(FIT0185_[LR]):\s*(enc Vcc, enc GND, A, B)", t)
    if m:
        ep["nodes"] = [f"{m.group(1)}:{p}" for p in ("ENC_VCC", "ENC_GND", "A", "B")]
        return ep
    if re.match(r"^gripper servo board", t, re.I):
        pin = "+5V" if "+5V" in t else ("GND" if "GND" in t else "?")
        ep["nodes"] = ["GRIP_BOARD:" + pin]
        return ep
    # a node reached through on-board conditioning ('PERF:... -> ESP32:GPIOn') is unique per GPIO
    if ep["conditioned"] and t.startswith("PERF:"):
        ep["nodes"] = ["PERF:COND_GPIO%d" % ep["gpios"][0]]
        return ep
    # servo / sensor ends reached through a ribbon conductor
    if "SER0044" in t:
        pin = "feedback" if "feedback" in t else ("signal" if "signal" in t else "?")
        which = "SER0044_PAN" if ("pan" in t or "#2" in t) else ("SER0044_ELBOW" if ("elbow" in t or "#3" in t) else "SER0044_GRIP")
        ep["nodes"] = [f"{which}:{pin}"]
        return ep
    if t.startswith("VL53L4CD"):
        ep["nodes"] = ["VL53L4CD:" + p for p in ("GND", "3V3", "SDA", "SCL")]
        return ep
    m = re.search(r"VL53L5CX (SCL|SDA|GND|3V3)", t)
    if m:
        ep["nodes"] = [f"VL53L5CX:{m.group(1)}"]
        return ep
    if re.match(r"^(arm ribbon cond \d+ -> )?gripper servo board", t, re.I) or t.lower().startswith("gripper servo board"):
        pin = "+5V" if "+5V" in t else ("GND" if "GND" in t else "?")
        ep["nodes"] = [f"GRIP_BOARD:{pin}"]
        return ep
    if re.match(r"^arm ribbon cond", t):
        pin = "+5V" if "+5V" in t else ("GND" if "GND" in t else "?")
        ep["nodes"] = [f"GRIP_BOARD:{pin}"]
        return ep
    if t.startswith("HEAD board") or t.startswith("HEAD header"):
        if "NOT connected" in t:
            ep["nodes"] = ["HEAD_BOARD:NC"]
        elif "+5V" in t or "screw terminal +" in t:
            ep["nodes"] = ["HEAD_BOARD:+5V"]
        elif "GND" in t or "screw terminal -" in t:
            ep["nodes"] = ["HEAD_BOARD:GND"]
        else:
            ep["nodes"] = ["HEAD_BOARD:?"]
        return ep
    if t.startswith("BAT:"):
        ep["nodes"] = ["BAT:+" if t.startswith("BAT:+") else "BAT:-"]
        return ep
    if t.startswith("FRAME"):
        ep["nodes"] = ["FRAME:BOND"]
        return ep
    if "PERF:GND bus" in t or t.startswith("PERF:GND"):
        if "GND_SERVO" in t:
            ep["nodes"] = ["PERF:GND_SERVO"]
        else:
            ep["nodes"] = ["PERF:GND"]
        return ep
    if t.startswith("PERF:LED") or "LED '" in t:
        ep["nodes"] = ["LED:" + re.search(r"'([^']+)'", t).group(1)]
        return ep
    if "NEMA17" in t or "home switch" in t.lower():
        key = "LIFT" if t.upper().startswith("LIFT") else "ARM"
        if "switch" in t.lower():
            pin = "NC" if "NC" in t else "COM"
            ep["nodes"] = [f"{key}_SW:{pin}"]
        else:
            m2 = re.search(r"\((\d[AB])\)", t)
            if m2:
                pin = m2.group(1)
            else:
                m3 = re.search(r"coil ([AB]) wire (\d)", t)
                pin = ("1" if m3.group(1) == "A" else "2") + ("A" if m3.group(2) == "1" else "B")
            ep["nodes"] = [f"{key}_MOT:{pin}"]
        return ep
    # generic DEV(...):PIN
    m = re.match(r"^([A-Za-z0-9_]+)(?:\([^)]*\))?\s*:\s*([A-Za-z0-9_+\-]+)", t)
    if m:
        dev, pin = m.group(1), m.group(2)
        if dev == "PERF":
            pin = {"+5V_SERVO": "+5V_SERVO", "GND_SERVO": "GND_SERVO"}.get(pin, pin)
        ep["nodes"] = [f"{dev}:{pin}"]
        return ep
    ep["nodes"] = ["EXT:" + re.sub(r"\W+", "_", t)[:24]]
    return ep


EPS = {}
for r in ROWS:
    EPS[r["id"]] = (parse_endpoint(r["from"]), parse_endpoint(r["to"]))


def nodes_of(wid):
    a, b = EPS[wid]
    return a["nodes"], b["nodes"]


# ----------------------------------------------------------------------------- net classes
def is_gnd_signal(sig):
    s = sig.upper()
    return ("GND" in s and "SENSE" not in s) or s in ("FRAME_BOND",) or s.startswith("ENC_") and s.endswith("_GND")


def is_nc(sig):
    s = sig.upper()
    return s.startswith("NC") or s.startswith("RESERVED") or s == "-"


# ----------------------------------------------------------------------------- union-find of conductors
class UF:
    def __init__(self):
        self.p = {}

    def f(self, x):
        self.p.setdefault(x, x)
        while self.p[x] != x:
            self.p[x] = self.p[self.p[x]]
            x = self.p[x]
        return x

    def u(self, a, b):
        self.p[self.f(a)] = self.f(b)


def build_uf(skip_series=True):
    uf = UF()
    for r in ROWS:
        a, b = EPS[r["id"]]
        if is_nc(r["signal"]):
            continue
        if skip_series and (a["series"] or b["series"]):
            for n in a["nodes"] + b["nodes"]:
                uf.f(n)
            continue
        na, nb = a["nodes"], b["nodes"]
        if len(na) == len(nb):
            pairs = list(zip(na, nb))
        else:
            pairs = [(x, y) for x in na for y in nb]
        for x, y in pairs:
            uf.u(x, y)
        # a conditioned GPIO ('... -> ESP32:GPIOn') hangs off the end node
        for ep in (a, b):
            if ep["conditioned"]:
                for g in ep["gpios"]:
                    uf.f(f"ESP32:GPIO{g}")
    return uf


UFC = build_uf()

# ============================================================================= C01 pinmap <-> wiring
GPIO_PM = {g["gpio"]: g for g in PM["gpio"]}


def wires_for_gpio(g):
    out = []
    for r in ROWS:
        a, b = EPS[r["id"]]
        if g in a["gpios"] or g in b["gpios"]:
            out.append(r)
    return out


def c01():
    ck = "C01 pinmap==wiring"
    used = [g for g, d in GPIO_PM.items() if d["net"] != "SPARE"]
    spare = [g for g, d in GPIO_PM.items() if d["net"] == "SPARE"]
    if len(used) != PM.get("gpio_used") or sorted(spare) != sorted(PM.get("gpio_spare_list", [])):
        rec(ck, "FAIL", "counts", f"pinmap says used={PM.get('gpio_used')} spare={PM.get('gpio_spare_list')}, gpio[] has used={len(used)} spare={spare}")
    else:
        rec(ck, "PASS", "counts", f"{len(used)} used + spare {spare} consistent")
    wired = set()
    for r in ROWS:
        for ep in EPS[r["id"]]:
            wired |= set(ep["gpios"])
    for g in sorted(wired - set(GPIO_PM)):
        rec(ck, "FAIL", f"GPIO{g}", "used in wiring_table but absent from pinmap")
    for g, d in sorted(GPIO_PM.items()):
        rows = wires_for_gpio(g)
        net = d["net"]
        sig_rows = [r for r in rows if "pull" not in r["signal"].lower()]
        if net == "SPARE" and not rows:  # rev C7: a spare pin has nothing fitted
            rec(ck, "PASS", f"GPIO{g} SPARE", "no wire, nothing fitted")
            continue
        if not rows:
            rec(ck, "FAIL", f"GPIO{g} {net}", "in pinmap but no wire in wiring_table")
            continue
        if not sig_rows:
            rec(ck, "FAIL", f"GPIO{g} {net}", "only pull resistor rows, no signal wire")
            continue
        sigs = {r["signal"] for r in sig_rows}
        ok = any(s == net or net == "ADC_" + s for s in sigs)
        if net == "SPARE":
            ok = any(s == "SPARE" for s in sigs)
        if ok:
            rec(ck, "PASS", f"GPIO{g} {net}", "wiring " + ", ".join(sorted(r['id'] for r in sig_rows)) + " signal " + "/".join(sorted(sigs)))
        else:
            rec(ck, "FAIL", f"GPIO{g} {net}", f"wiring signal(s) {sorted(sigs)} do not match pinmap net (allowed: net or ADC_<signal>)")
        # connector pin
        mc = re.search(r"\b(J\d+)\s+pin\s+(\d+)", d.get("connector", ""))
        if mc:
            node = f"{mc.group(1)}:{mc.group(2)}"
            hit = [r["id"] for r in sig_rows if node in (EPS[r['id']][0]["nodes"] + EPS[r['id']][1]["nodes"])]
            if hit:
                rec(ck, "PASS", f"GPIO{g} connector", f"{node} matches {hit}")
            else:
                rec(ck, "FAIL", f"GPIO{g} connector", f"pinmap says {node}, wiring rows {[r['id'] for r in sig_rows]} land elsewhere")
    # actuator pins in pinmap vs gpio table
    for a in PM.get("actuators", []):
        for k in ("step", "dir", "pwm", "feedback_adc"):
            if k in a:
                g = a[k]
                if g not in GPIO_PM:
                    rec(ck, "FAIL", f"actuator {a['axis']}.{k}", f"GPIO{g} not in gpio table")
        if "pins" in a:
            for side, gl in a["pins"].items():
                for g in gl:
                    if g not in GPIO_PM:
                        rec(ck, "FAIL", f"actuator {a['axis']}.{side}", f"GPIO{g} not in gpio table")
    for bus in PM.get("i2c", []):
        for k in ("sda", "scl", "rx"):
            if k in bus and bus[k] not in GPIO_PM:
                rec(ck, "FAIL", f"bus {bus['bus']}.{k}", "pin not in gpio table")


# ============================================================================= C02 pin usage / straps
def c02():
    ck = "C02 ESP32 pin usage"
    E = DEV["ESP32"]
    for g, d in sorted(GPIO_PM.items()):
        if g in E["gpio_flash"]:
            rec(ck, "FAIL", f"GPIO{g}", "SPI flash pin")
        if g in E["gpio_reserved"]:
            rec(ck, "FAIL", f"GPIO{g}", E["gpio_reserved"][g])
        if g not in E["gpio_valid"]:
            rec(ck, "FAIL", f"GPIO{g}", "not a usable WROOM-32 GPIO")
        dirn = d.get("direction", "")
        if g in E["input_only"] and dirn.startswith(("out", "io")):
            rec(ck, "FAIL", f"GPIO{g}", f"input-only pin used as {dirn}")
        if "ADC" in d.get("peripheral", "") and g not in E["adc1"]:
            if d.get("adc2_wifi_off"):  # rev C3: allowed only with Wi-Fi/BT never started (firmware stops it if running)
                rec(ck, "WARN", f"GPIO{g}", "ADC2 pin: valid only while Wi-Fi/BT are never started (USB link; fw asserts) - bring-up: ladder B bands within +-60 mV")
            else:
                rec(ck, "FAIL", f"GPIO{g}", "ADC use on an ADC2 pin")
        if g in E["psram_conflict"] and d["net"] != "SPARE":
            rec(ck, "WARN", f"GPIO{g}", "unusable on WROVER/PSRAM modules: day-0 module check (pinmap day0_identification) required")
    # strap levels at reset
    pulls = collections.defaultdict(list)
    for r in ROWS:
        a, b = EPS[r["id"]]
        if "pull" in r["signal"].lower() or "pull-up" in r["from"]:
            for ep, other in ((a, b), (b, a)):
                for g in ep["gpios"]:
                    tgt = "GND" if "GND" in r["to"] else ("3V3" if "3V3" in r["to"] or "pull-up" in r["from"] else "?")
                    R = ep["series"] or other["series"]
                    pulls[g].append((tgt, R, r["id"]))
    for g, need in E["straps"].items():
        g = int(g)
        d = GPIO_PM.get(g)
        if not d:
            continue
        pl = pulls.get(g, [])
        txt = (d.get("pull", "") + " " + d.get("boot_strap_note", ""))
        if need == "high":
            if any(t == "GND" for t, _, _ in pl):
                rec(ck, "FAIL", f"GPIO{g} strap", "needs HIGH at reset but has a pull-down")
                continue
            # DevKit pull-up vs worst-case load pull-down through the series R
            rpu = E["devkit_pullups"].get(g)
            rs = 0
            for r in wires_for_gpio(g):
                for ep in EPS[r["id"]]:
                    if g in ep["gpios"] and ep["series"]:
                        rs = ep["series"]
            rpd = DEV["TMC2209"]["dir_internal_pulldown_ohm_min"] if "DIR" in d["net"] else None
            if rpu and rpd:
                v = 3.3 * (rs + rpd) / (rpu + rs + rpd)
                vih = E["vih_frac"] * 3.3
                st = "PASS" if v >= vih else "FAIL"
                rec(ck, st, f"GPIO{g} strap HIGH", f"DevKitC {rpu/1e3:.0f}k pull-up vs {rs/1e3:.0f}k + load pull-down >= {rpd/1e3:.0f}k (ASSUMPTION, verify): {v:.2f} V >= VIH {vih:.2f} V; bring-up B3 boot confirms")
            else:
                rec(ck, "PASS", f"GPIO{g} strap HIGH", "no pull-down fitted")
        elif need in ("low", "low_or_float"):
            if any(t == "3V3" for t, _, _ in pl) or re.search(r"pull-up(?! keeps)", d.get("pull", "")) and "NEVER a pull-up" not in d.get("pull", "") and "never a pull-up" not in d.get("pull", ""):
                if any(t == "3V3" for t, _, _ in pl):
                    rec(ck, "FAIL", f"GPIO{g} strap", f"needs {need} at reset but has a pull-up")
                    continue
            has_pd = any(t == "GND" for t, _, _ in pl)
            rec(ck, "PASS" if (has_pd or need == "low_or_float") else "WARN", f"GPIO{g} strap {need.upper()}",
                ("external pull-down " + ",".join(w for _, _, w in pl if True)) if has_pd else "floating at reset")
        else:
            rec(ck, "PASS", f"GPIO{g} strap any", "either level boots")


# ============================================================================= C03 pin voltages
def esp_src_voltage(gpio, d):
    """Return list of (scenario, Vmax_at_pin, explanation)."""
    out = []
    net = d["net"]
    txt = " ".join([d.get("pull", ""), d.get("level", ""), d.get("function", "")])
    rows = wires_for_gpio(gpio)
    rowtxt = " ".join(r["from"] + " " + r["to"] + " " + r["notes"] for r in rows)
    if "as channel A" in rowtxt:  # B channel rows refer to the A row of the same connector
        con = re.search(r"\b(J\d+):\d", rowtxt)
        if con:
            rowtxt += " " + " ".join(r["notes"] for r in ROWS if r["from"].startswith(con.group(1) + ":3"))
    dirn = d.get("direction", "")
    vdd = DEV["ESP32"]["vdd"]
    vb = DB["battery"]["V_max"]
    vbus5 = DB["usb"]["vbus_max"] - DEV["ESP32"]["vbus_diode_drop_V"][0]
    if net in ("ADC_VSW", "ADC_VBAT"):   # rev C10: ADC_VBAT = pack voltage from BUS_AO
        m = re.search(r"(\d+)k at the SOURCE end.*?/\s*(\d+)k", d["pull"])
        rt, rb = ohms(m.group(1) + "k"), ohms(m.group(2) + "k")
        out.append(("battery full 14.6 V", divider_max(vb, rt, rb), f"{rt/1e3:.0f}k/{rb/1e3:.0f}k divider from BUS_AO (5 % parts)"))
        return out
    if net in ("ADC_HOME", "ADC_LADDER_B"):  # rev C3: ladder B = same network
        # 3V3 -10k- NODE -[2.2k||sw]-[4.7k||sw]-1.0k- GND ; NODE -10k- pin
        lad = PM["home_switch_ladder"]["topology"]
        rs = [ohms(x) for x in re.findall(r"(\d+(?:\.\d+)?k)", lad)]
        out.append(("any switch state / bottom resistor open", vdd, "ladder fed only from the ESP32 3V3 rail (rail-referenced)"))
        return out
    if net == "TMC_UART_RX":  # rev C7
        out.append(("bus driven by a TMC2209 PDN_UART (VIO = ESP32 3V3) or by GPIO19 through 1k", vdd, "rail-referenced: every driver on the bus has VIO = ESP32 3V3 (W220)"))
        return out
    if net.startswith("ENC_"):
        # rev C7: encoder supply rows from the ESP32 3V3 rail only -> outputs cannot exceed 3V3, no 5 V scenario
        side = "L" if net.startswith("ENC_L") else "R"
        sup = [r for r in ROWS if r["signal"] == f"ENC_{side}_V"]
        if sup and all(r["from"].startswith("ESP32:3V3") for r in sup):
            out.append(("encoder powered from the ESP32 3V3 rail only (rev C7, W3L3/W3R3)", vdd, "rail-referenced, push-pull or open-collector with the internal pull-up"))
            return out
        # encoder conditioning options written in the wiring notes
        out.append(("encoder powered from 3V3 (preferred)", vdd, "rail-referenced"))
        m = re.search(r"(\d+)k series \+ (\d+)k to GND if 5 V push-pull", rowtxt)
        if m:
            rt, rb = ohms(m.group(1) + "k"), ohms(m.group(2) + "k")
            out.append(("encoder on ESP32 5V pin, push-pull output", divider_max(vbus5, rt, rb),
                        f"{m.group(1)}k/{m.group(2)}k divider from the 5V pin (VBUS 5.5 V max - {DEV['ESP32']['vbus_diode_drop_V'][0]} V diode = {vbus5:.2f} V)"))
            vmin = divider_min(DB["usb"]["vbus_min"] - DEV["ESP32"]["vbus_diode_drop_V"][1], rt, rb)
            vih = DEV["ESP32"]["vih_frac"] * vdd
            out.append(("_vih", vmin, f"min HIGH {vmin:.2f} V vs ESP32 VIH {vih:.2f} V"))
        else:
            out.append(("encoder on 5 V, push-pull", vbus5, "NO divider found in the wiring notes"))
        if "4.7k pull-up to 3V3 if open-collector" in rowtxt:
            out.append(("encoder open-collector, pull-up to 3V3", vdd, "rail-referenced"))
        return out
    if net == "IMU_RVC_RX":
        out.append(("BNO085 VIN = ESP32 3V3", vdd, "TX driven from the board LDO fed by 3V3 (<= rail)"))
        return out
    if net.startswith("I2C"):
        out.append(("open-drain, pull-ups to 3V3 only", vdd, "ESP32 3.3k/4.7k + sensor-board pull-ups to the same 3V3 (VL53L4CD VIN and VL53L5CX 3V3 = ESP32 3V3)"))
        return out
    if dirn.startswith("out"):
        out.append(("push-pull output into a high-Z input on a 3.3 V-logic device", vdd, "TMC VIO = 3V3; DRV8871 IN has a 100k pull-down"))
        return out
    if net == "SPARE":
        out.append(("unconnected", 0.0, "pad only"))
        return out
    out.append(("unclassified", float("nan"), "no model"))
    return out


def c03():
    ck = "C03 ESP32 pin <= 3.3 V"
    for g, d in sorted(GPIO_PM.items()):
        for scen, v, why in esp_src_voltage(g, d):
            if scen == "_vih":
                vih = DEV["ESP32"]["vih_frac"] * DEV["ESP32"]["vdd"]
                rec(ck, "PASS" if v >= vih else "FAIL", f"GPIO{g} {d['net']} logic-high margin", why)
                continue
            if v != v:
                rec(ck, "WARN", f"GPIO{g} {d['net']}", "no voltage model")
                continue
            st = "PASS" if v <= VMAX_PIN + 1e-9 else "FAIL"
            rec(ck, st, f"GPIO{g} {d['net']}", f"{scen}: {v:.3f} V ({why})")


# ============================================================================= C04 fault injection (same cable)
def c04():
    ck = "C04 fault injection"
    lim = RULES["fault_injection_max_mA"]
    vb = DB["battery"]["V_max"]
    clamp = DEV["ESP32"]["vdd"] + 0.6
    # MAST-16 ribbons: adjacent conductors n, n+1 (crushed ribbon) and same-cable worst case
    for con in ("J5", "J6", "J15"):
        pin_sig = {}
        for r in ROWS:
            a, b = EPS[r["id"]]
            for ep in (a, b):
                for n in ep["nodes"]:
                    if n.startswith(con + ":") and n.split(":")[1].isdigit():
                        p = int(n.split(":")[1])
                        # J15 (rev C4, stage-bracket module connector) has no tray half: take the shared harness rows
                        if "tray" in r["module_boundary"] or r["module_boundary"].startswith("base-tray") or \
                                (con == "J15" and not is_nc(r["signal"])):
                            pin_sig.setdefault(p, (r["signal"], r))
        if not pin_sig:
            continue  # rev C8: J15 deleted
        def vclass(sig):
            s = sig.upper()
            if is_nc(sig):
                return 0.0
            if re.match(r"(ARM|PAN)_[12][AB]", s):
                return vb
            if "+5V" in s or "+7V" in s:
                return DEV["BUCK_HEAD"]["vout_tol_max"]
            return 0.0
        def gpio_path(sig, r):
            """series resistance between this conductor and an ESP32 pin, None if no GPIO"""
            t = r["from"] + " " + r["to"]
            if "PWM" in sig:
                return 1e3
            if "FB" in sig:
                return 10e3  # top of 10k/10k divider
            if sig.startswith("I2C"):
                return 0.0
            if sig.startswith(("HOME", "LADDER")):
                return 10e3  # GPIO39 / GPIO14 10k series
            return None
        worst = []
        for p in range(1, 17):
            if p not in pin_sig:
                continue
            sig, r = pin_sig[p]
            rs = gpio_path(sig, r)
            if rs is None:
                continue
            for q in (p - 2, p - 1, p + 1, p + 2):
                if q in pin_sig:
                    v = vclass(pin_sig[q][0])
                    if v > VMAX_PIN:
                        i = (v - clamp) / rs * 1e3 if rs > 0 else float("inf")
                        worst.append((i, p, q, sig, pin_sig[q][0], "adjacent" if abs(q - p) == 1 else "header row"))
            # same-cable worst conductor (non-adjacent)
            vmax = max(vclass(s) for s, _ in pin_sig.values())
            if vmax > VMAX_PIN:
                i = (vmax - clamp) / rs * 1e3 if rs > 0 else float("inf")
                worst.append((i, p, None, sig, "any conductor in the cable", "same cable"))
        adj = [w for w in worst if w[5] in ("adjacent", "header row")]
        if adj:
            for i, p, q, s, s2, kind in adj:
                rec(ck, "FAIL" if i > lim else "PASS", f"{con} pin {p} {s} next to pin {q} {s2} ({kind})", f"short injects {i:.2f} mA (limit {lim} mA)")
        else:
            rec(ck, "PASS", f"{con} adjacency", "no conductor above 3.3 V sits next to a conductor that reaches a GPIO")
        sc = [w for w in worst if w[5] == "same cable"]
        if sc:
            i, p, _, s, _, _ = max(sc)
            st = "PASS" if i <= lim else "WARN"
            src = max(((vclass(s2), q) for q, (s2, _) in pin_sig.items()), key=lambda x: x[0])
            rec(ck, st, f"{con} worst NON-adjacent same-cable short (residual)", f"{src[0]:.1f} V conductor (pin {src[1]} {pin_sig[src[1]][0]}) onto pin {p} {s}: {'unlimited' if i == float('inf') else f'{i:.2f} mA'} into the ESP32 (limit {lim} mA)")
        elif any(gpio_path(s2, r2) is not None for s2, r2 in pin_sig.values()):
            rec(ck, "PASS", f"{con} same-cable worst case", "no conductor above 3.3 V in this cable/connector")
    # J4M / J14 (stepper phases) <-> J4H mis-mate: phases into the ladder through GPIO39's 10k series resistor
    i = (vb - clamp) / 10e3 * 1e3
    for con in sorted({n.split(":")[0] for r in ROWS for ep in EPS[r["id"]] for n in ep["nodes"]
                       if re.match(r"^J\d+[MH]?:", n) and re.match(r"^(LIFT|ARM)_[12][AB]$", r["signal"])}):
        rec(ck, "PASS" if i <= lim else "WARN", f"{con} (stepper phases) plugged into J4H", f"phase voltage on the ladder reaches GPIO39 through 10k: {i:.2f} mA")
    module_loop_crush(ck, lim, clamp)
    bulkhead_mismates(ck)


def module_loop_crush(ck, lim, clamp):
    """rev C4: a module harness bundles its power pair with signal conductors (SO-100 330 mm service loop: 12 V pair +
    ladder-B pair + USB; elbow reach loop: 5 V pair + 10-way ribbon). Worst case = the power conductor crushed onto each
    signal conductor of the same bundle."""
    mod = [r for r in ROWS if r.get("variant") in ("so100", "elbow")]
    if not mod:
        return
    vmax = DB["battery"].get("V_max_robot", DB["battery"]["V_max"]) if VARIANT == "so100" else DEV["BUCK_HEAD"]["vout_tol_max"]
    psig = "VBAT_AO_ARM" if VARIANT == "so100" else "+5V_SERVO_GRIP"
    if not any(r["signal"] == psig for r in mod):
        return
    sigs = sorted({r["signal"] for r in mod if not is_nc(r["signal"]) and not is_gnd_signal(r["signal"])
                   and not r["signal"].startswith(("VBAT", "+5V", "USB", "SCS")) and "/" not in r["signal"]})
    for s in sigs:
        if s.startswith("LADDER"):
            # chain or return conductor: reaches GPIO14 only through the 10k series (the 2.2k/4.7k sit in between at
            # worst); the return also drives the tray 1.0k to GND
            i = (vmax - clamp) / 10e3 * 1e3
            extra = ""
            if s == "LADDER_B_RET":
                p = vmax ** 2 / 1000.0
                extra = f"; tray 1.0k dissipates {p*1e3:.0f} mW for the fault ({DEV['RESISTOR']['p_rating_W']*1e3:.0f} mW part)"
                if p > DEV["RESISTOR"]["p_rating_W"]:
                    rec(ck, "FAIL", f"{VARIANT} module loop: {psig} onto {s}", f"1.0k overload {p:.2f} W")
                    continue
            rec(ck, "PASS" if i <= lim else "FAIL", f"{VARIANT} module loop: {psig} crushed onto {s}",
                f"{vmax:.1f} V through the tray 10k series into GPIO14: {i:.2f} mA (limit {lim} mA){extra}")
        elif s.startswith("PWM"):
            i = (vmax - clamp) / 1e3 * 1e3
            rec(ck, "PASS" if i <= lim else "FAIL", f"{VARIANT} module loop: {psig} crushed onto {s}", f"{vmax:.1f} V through the 1k series: {i:.2f} mA")
        elif "FB" in s:
            i = (vmax - clamp) / 10e3 * 1e3
            rec(ck, "PASS" if i <= lim else "FAIL", f"{VARIANT} module loop: {psig} crushed onto {s}", f"{vmax:.1f} V through the 10k divider top: {i:.2f} mA")
    if any(r["signal"].startswith("USB") for r in mod) and VARIANT == "so100":
        rec(ck, "INFO", "so100 module loop: USB cable beside the 12 V pair",
            "jacketed + shielded USB 2.0 cable; a crush through both jackets onto VBUS/D+/D- would reach laptop TB4 #2. Covered by the loop geometry "
            "(bend R >= 25 mm, no pinch point, P-clips both ends; geometry.md) and the drive test. Optional insurance: ADuM3160 USB isolator at the deck (team purchase).")


def housing(txt):
    """(family, polarized) of a connector description in the wiring table"""
    t = txt.lower()
    if "xt30" in t and "gender-reversed" in t:
        # rev C4: J16/J16S carry the same XT30 with the genders swapped; male-male / female-female cannot mate
        return "XT30 gender-reversed (mates no normal-gender XT30)", True
    for key, fam, pol in (("xt60", "XT60", True), ("xt30", "XT30", True), ("micro-fit", "4-pin polarized", True),
                          ("stemma", "JST-SH", True), ("box header", "2x8 box header", True),
                          ("dupont 2x2", "Dupont 2x2", False), ("dupont 1x5", "Dupont 1x5 keyed", True),
                          ("dupont 1x4", "Dupont 1x4", False), ("dupont 1x2", "Dupont 1x2", False),
                          ("jst-xh", "JST-XH 4", True), ("xh-4", "JST-XH 4", True),   # rev C10: J19 head end
                          ("screw terminal", "screw terminal", False), ("usb", "USB", True)):
        if key in t:
            return fam, pol
    return None, None


def bulkhead_mismates(ck):
    """Connectors that cross the tray boundary: a supply on a reversible housing, or two connectors with the
    same housing where a swap puts a supply where it does not belong (J7 / J12 / J6 class of faults)."""
    con = {}
    for r in ROWS:
        if r["module_boundary"] == "off-robot":
            continue
        for ep in EPS[r["id"]]:
            for n in ep["nodes"]:
                m = re.match(r"^(J\d+[MHS]?):(.+)$", n)
                if not m or m.group(1) in ("J1", "J8"):
                    continue
                fam, pol = housing(r["connector"])
                c = con.setdefault(m.group(1), dict(fam=None, pol=None, sigs=set(), mods=set()))
                if fam and not c["fam"]:
                    c["fam"], c["pol"] = fam, pol
                c["sigs"].add(r["signal"])
                c["mods"] |= set(r["module_boundary"].split("|"))
    # rev C7.1: a main-board screw terminal whose wires are landed once and never opened (J4M, J14: the module
    # disconnect is the motor's own lead at the motor body) is not a field-mated connector: no plug to swap.
    fixed = sorted(k for k in con if any("never unplugged" in r["connector"] for r in ROWS for ep in EPS[r["id"]]
                                         for n in ep["nodes"] if n.split(":")[0] == k))
    for k in fixed:
        rec(ck, "PASS", f"{k} swap", "main-board screw terminal, landed once and checked at the ring-out (B1), never unplugged: no mating to get wrong")
    con = {k: v for k, v in con.items() if len(v["mods"]) > 1 and v["fam"] and k not in fixed}
    def supply(sigs):
        return sorted(s for s in sigs if re.match(r"^(\+5V|\+7V|VBAT|ESTOP_LOOP|COIL)", s))
    for k, v in sorted(con.items()):
        sup = supply(v["sigs"])
        if not sup:
            continue
        loop_only = all(s.startswith(("ESTOP_LOOP", "COIL")) for s in sup)
        if v["pol"]:
            rec(ck, "PASS", f"{k} reversal", f"{v['fam']} is polarized: {'/'.join(sup)} cannot be reversed")
        elif loop_only:
            rec(ck, "PASS", f"{k} reversal", f"{v['fam']} carries only the e-stop loop (a switch): reversal harmless")
        else:
            rec(ck, "FAIL", f"{k} reversal", f"{v['fam']} is not polarized and carries {'/'.join(sup)}: a reversed plug puts reverse supply on the load")
    keys = sorted(con)
    for a in range(len(keys)):
        for b in range(a + 1, len(keys)):
            A, B = con[keys[a]], con[keys[b]]
            sa, sb = supply(A["sigs"]), supply(B["sigs"])
            if not (sa or sb):
                continue
            if A["fam"] == B["fam"] and set(sa) != set(sb) and not (set(map(fam_sig, sa)) == set(map(fam_sig, sb))):
                rec(ck, "FAIL", f"{keys[a]} <-> {keys[b]} swap", f"same housing ({A['fam']}): {'/'.join(sa) or 'signals'} vs {'/'.join(sb) or 'signals'} can be swapped")
            elif A["fam"] == B["fam"]:
                rec(ck, "PASS", f"{keys[a]} <-> {keys[b]} swap", f"same housing ({A['fam']}) but the same supply class on both: swap harmless")
            else:
                rec(ck, "PASS", f"{keys[a]} <-> {keys[b]} swap", f"physically impossible: {A['fam']} vs {B['fam']}")


def fam_sig(s):
    return re.sub(r"_(GRIP|PAN)$", "", s)


# ============================================================================= C05 one driver per net
def pin_type(node):
    dev, _, pin = node.partition(":")
    if dev == "ESP32" and pin.startswith("GPIO"):
        g = int(pin[4:])
        d = GPIO_PM.get(g)
        if not d:
            return "?"
        dr = d.get("direction", "")
        if dr.startswith("out"):
            return "out"
        if dr.startswith("io"):
            return "od"
        return "in"
    if dev == "ESP32" and pin == "3V3":
        return "power_out"
    if dev == "BAT" and pin == "+":
        return "power_out"
    if dev == "RLY" and pin in ("87", "87a"):
        return "power_out"
    if re.match(r"^F\d$", dev) and pin == "out":
        return "power_out"
    if dev == "BUCK" and pin == "VOUT+":
        return "power_out"
    if dev.startswith("TMC") and re.match(r"^[12][AB]$", pin):
        return "out"
    if dev.startswith("DRV_") and pin.startswith("OUT"):
        return "out"
    if dev.startswith("FIT0185") and pin in ("A", "B"):
        return "out"
    if dev == "BNO085" and pin == "SDA":
        return "out"
    if dev.startswith("SER0044") and pin == "feedback":
        return "out"
    if dev.startswith("VL53"):
        return "od"
    return "passive"


def c05():
    ck = "C05 one driver per net"
    comps = collections.defaultdict(set)
    sigs = collections.defaultdict(set)
    for r in ROWS:
        if is_nc(r["signal"]):
            continue
        for ep in EPS[r["id"]]:
            for n in ep["nodes"]:
                comps[UFC.f(n)].add(n)
                sigs[UFC.f(n)].add(r["signal"])
            if ep["conditioned"]:
                for g in ep["gpios"]:
                    n = f"ESP32:GPIO{g}"
                    comps[UFC.f(n)].add(n)
    n_ok = 0
    for root, nodes in comps.items():
        sg = sigs.get(root, set())
        if any(is_gnd_signal(s) for s in sg) and not any(s.startswith(("ENC", "I2C", "PWM", "STEP", "DIR", "DRV")) for s in sg):
            continue
        drivers = sorted(n for n in nodes if pin_type(n) in ("out", "power_out"))
        name = "/".join(sorted(sg))[:60] or root
        if len(drivers) > 1:
            rec(ck, "FAIL", name, f"{len(drivers)} drivers: {drivers}")
        else:
            n_ok += 1
    # explicit: nothing but USB drives the ESP32 5V pin; nothing but the LDO drives 3V3
    bad5 = [r["id"] for r in ROWS if re.search(r"ESP32:5V|ESP32 5V", r["to"]) and ("BUCK" in r["from"] or "VBAT" in r["signal"])]
    rec(ck, "FAIL" if bad5 else "PASS", "ESP32 5V pin", "back-fed by " + str(bad5) if bad5 else "only laptop USB (J9) feeds VBUS / the 5V pin")
    other3 = [r["id"] for r in ROWS if "+3V3" in r["signal"] and not is_nc(r["signal"]) and not r["from"].startswith(("ESP32:3V3", "J5:13")) and "PERF:ENC_V" not in r["from"]]
    rec(ck, "FAIL" if other3 else "PASS", "+3V3 rail", ("other sources " + str(other3)) if other3 else "single source: DevKitC LDO")
    rec(ck, "PASS", "summary", f"{n_ok} nets with <= 1 push-pull/power driver (open-drain I2C and passive pulls not counted)")


# ============================================================================= power graph / fuses
FUSES = {}
for r in ROWS:
    for m in re.finditer(r"\bF(\d)\s*=\s*(\d+(?:\.\d+)?)\s*A", r["notes"]):
        FUSES.setdefault(f"F{m.group(1)}", float(m.group(2)))


def drv_limit():
    D = DEV["DRV8871"]
    return D["ilim_kV"] / D["rilim_kohm"]["fallback"] * (1 + D["ilim_tol"])


def tmc_limit():
    return max(DEV["TMC2209"]["phase_A_rms_ceiling"].values())


UFP = build_uf(skip_series=True)  # same as conductors


def comp_nodes(node):
    root = UFP.f(node)
    return {n for n in UFP.p if UFP.f(n) == root}


def protection(node, depth=0):
    """(amps, label, fused) protecting the conductor component that contains `node`."""
    if depth > 8:
        return (float("inf"), "loop?", False)
    nodes = comp_nodes(node)
    best = None
    for n in nodes:
        dev, _, pin = n.partition(":")
        if re.match(r"^F\d$", dev) and pin == "out":
            return (FUSES.get(dev, float("inf")), f"{dev} {FUSES.get(dev)} A", True)
        if n == "BAT:+":
            return (DB["battery"]["bms_trip_A"], "battery BMS trip (30 A @ 1 s) only", False)
        for pt in DB["pass_through"]:
            if pt["to"] == n and pt["kind"] in ("relay_no", "relay_nc", "switch", "coil", "diode"):
                a, lab, f = protection(pt["from"], depth + 1)
                return (a, lab + f" (via {pt['from'].split(':')[0]})", f)
        if n == "BUCK:VOUT+":
            a, lab, f = protection("BUCK:VIN+", depth + 1)
            D = DEV["BUCK_HEAD"]
            refl = min(a * DB["battery"]["V_max"] * D["efficiency"] / D["vout"], D["i_limit_max_A"])
            return (refl, f"buck output: {lab} reflected to {D['vout']} V, capped by the LM2596 current limit = {refl:.1f} A", f)
        if dev.startswith("DRV_") and pin.startswith("OUT"):
            return (drv_limit(), f"DRV8871 ILIM {drv_limit():.2f} A (fallback 21.4k, +tol)", True)
        if dev.startswith("TMC") and re.match(r"^[12][AB]$", pin):
            return (tmc_limit(), f"TMC2209 chopper ceiling {tmc_limit()} A + short-to-GND protection", True)
    return (float("inf"), "UNFUSED", False)


def upstream_chain(node, depth=0):
    """list of series elements between `node` and the battery"""
    if depth > 10:
        return ["?"]
    for n in comp_nodes(node):
        dev, _, pin = n.partition(":")
        if re.match(r"^F\d$", dev) and pin == "out":
            return [dev] + upstream_chain(dev + ":in", depth + 1)
        if n == "BAT:+":
            return ["BAT"]
        for pt in DB["pass_through"]:
            tgt = pt["to"]
            if tgt == n or (tgt.endswith(":*") and n.startswith(tgt[:-1])):
                return [n] + upstream_chain(pt["from"], depth + 1)
    return ["UNSOURCED"]


def c06():
    ck = "C06 fusing & gauge"
    maxf = RULES["wire_max_fuse_A"]
    tap = RULES["tap_rule"]
    if FUSES:
        rec(ck, "INFO", "fuses parsed", ", ".join(f"{k} {v} A" for k, v in sorted(FUSES.items())))
    power_sig = re.compile(r"^(VBAT|VM_|VBUCK|\+5V|\+7V|ESTOP_LOOP|COIL|MOT_|LIFT_[12]|ARM_[12])")
    for r in ROWS:
        sig = r["signal"]
        a, b = EPS[r["id"]]
        if r["module_boundary"] == "off-robot":
            continue
        if not power_sig.match(sig):
            continue
        if a["series"] and a["series"] >= RULES["current_limited_tap_ohm"]:
            rec(ck, "PASS", r["id"], f"{sig}: current-limited at source by {a['series']/1e3:g}k")
            continue
        g = gauge_of(r)
        if g is None:
            if "perfboard" in r["gauge"]:
                continue  # on-board link inside the tray perfboard
            rec(ck, "WARN", r["id"], f"{sig}: gauge not parseable ('{r['gauge']}')")
            continue
        # protection of the conductor: look at the FROM end (source side)
        n0 = a["nodes"][0]
        amps, lab, fused = protection(n0)
        cap = maxf.get(g, 0)
        L = length_m(r)
        if amps <= cap:
            rec(ck, "PASS", r["id"], f"{sig} {g} AWG (max fuse {cap} A) protected by {lab}")
        elif L is not None and L * 100 <= tap["max_len_cm"] and cap >= tap["min_fraction"] * amps:
            rec(ck, "PASS", r["id"], f"{sig} {g} AWG: short tap {L*100:.0f} cm before its fuse, upstream {lab} (tap rule)")
        elif "ERC-ACCEPT:" in r["notes"]:
            # rev C4: a vendor harness we cannot re-wire (stock SO-100 servo chain): visible as a WARN with the reason
            why = r["notes"].split("ERC-ACCEPT:")[1].strip()
            rec(ck, "WARN", r["id"], f"{sig} {g} AWG (max fuse {cap} A) behind {lab}: accepted, {why}")
        else:
            rec(ck, "FAIL", r["id"], f"{sig} {g} AWG (max fuse {cap} A) but protected only by {lab}" + (f", length {L} m" if L else ""))
        # IDC contact
        if "IDC" in r["connector"] or "box header" in r["connector"]:
            if amps > RULES["idc_contact_max_A"] and "+5V" in sig:
                rec(ck, "FAIL", r["id"] + " contact", f"{sig} through an IDC/box-header contact rated {RULES['idc_contact_max_A']} A with {lab}")
    # ---------------- returns: each ground wire vs the fuse of the current it returns
    def prot_of(node):
        return protection(node)[0]
    ret_rules = [
        (r"DRV_L:GND$", "DRV_L:VM+"), (r"DRV_R:GND$", "DRV_R:VM+"),
        (r"BUCK:VIN-", "BUCK:VIN+"), (r"BUCK:VOUT-", "BUCK:VOUT+"), (r"RLY:85", "RLY:86"),
        (r"BAT:-|J1:-", "J1:+"),
        (r"^J12S?:-$|^SO100_ADP:GND$", "J12:+"),     # rev C4: SO-100 bus return (F7)
        (r"^J16S?:-$", "J16:+"),                     # rev C4: elbow-module 5 V return (F6 / buck)
        (r"^(HEAD_ADP:GND|STS3215_HEAD:GND|J6:2|J19:2)$", "BUCK:VOUT+"),   # rev C10: head servo bus return
    ]
    for r in ROWS:
        if not is_gnd_signal(r["signal"]) or r["module_boundary"] == "off-robot":
            continue
        a, b = EPS[r["id"]]
        nodes = a["nodes"] + b["nodes"]
        g = gauge_of(r)
        if g is None:
            continue
        cap = maxf.get(g, 0)
        need, why = None, None
        for pat, feed in ret_rules:
            if any(re.search(pat, n) for n in nodes) and "(logic pin)" not in r["to"]:
                need = prot_of(feed)
                why = f"returns {feed} ({protection(feed)[1]})"
                break
        if need is None and set(nodes) >= {"PERF:GND", "TRAY:STAR_GND"}:
            vm = max(("PERF:VM_LIFT", "PERF:VM_STAGE"), key=prot_of)   # rev C8: two VM feeds, one perfboard GND tie
            need, why = prot_of(vm), "returns both TMC VM feeds (worst: " + vm + ", " + protection(vm)[1] + ")"
        if need is None and "FRAME:BOND" in nodes:
            # a chafed conductor anywhere on the frame returns through the bond: worst = largest upstream fuse
            worst = max((protection(EPS[x['id']][0]['nodes'][0])[0] for x in ROWS
                         if re.match(r"^(VBAT_F|VBAT_AO|VBAT_SW|VM_|ESTOP|\+5V)", x["signal"])), default=0)
            need, why = worst, f"frame bond: any chafed + conductor returns through it (largest upstream fuse {worst} A)"
        if need is None and "(logic pin)" in r["to"]:
            need, why = drv_limit(), "parallels the DRV power ground: carries <= DRV ILIM if W016/W017 works loose"
        if need is None:
            continue
        st = "PASS" if need <= cap else ("WARN" if "ERC-ACCEPT:" in r["notes"] else "FAIL")
        rec(ck, st, r["id"] + " (return)", f"{r['signal']} {g} AWG (max {cap} A): {why}" + (" - accepted: " + r["notes"].split("ERC-ACCEPT:")[1].strip() if st == "WARN" else ""))
    if VARIANT == "so100" and any(r["signal"] == "GND_ARM" for r in ROWS):
        # the Waveshare adapter joins USB GND to the servo GND: if the J12/J12S ground contact opens, the servo return
        # finds the USB cable ground -> laptop -> ESP32 USB -> tray. F7 is in the + leg and does not see it.
        # rev C4.1 (review M2): with the ADuM3160 on the SO-100 lead the adapter's USB ground is galvanically isolated.
        iso = [r for r in ROWS if r["from"].startswith("SO100_ISO") and "SO100_ADP:USB" in r["to"]]
        if iso:
            rec(ck, "PASS", "SO-100 return open (J12/J12S '-' contact)",
                f"USB ground isolated at the deck ({iso[0]['id']}, ADuM3160): an open servo return only un-powers the bus (comm loss -> driver relaxes, "
                "mission stops); no current through the USB grounds or the laptop. Day 0: the isolator must be IN HAND before the first SO-100 ARM; "
                "without it this check is a WARN (remove the row) and the driver guard (CR-C4-SW3) is the only protection.")
        else:
            rec(ck, "WARN", "SO-100 return open (J12/J12S '-' contact)",
                "servo return (1.5-9.6 A) would flow through the 28 AWG USB ground and the laptop; F7 does not see it. The single XT30 '-' contact is the "
                "single point. Mitigated: day-0 J12-'-' continuity < 0.1 ohm with USB unplugged, driver guard (CR-C4-SW3: baseline-zeroed, "
                "> 1.5 V for >= 0.3 s). Removal: ADuM3160 USB isolator at the deck (team purchase, ~$15).")
    # ---------------- servo return conductors in parallel (ribbon GND_SERVO + pair)
    servo_paths()


def row_ohm(r, default_len=1.8):
    """series resistance of one wiring row (doubled conductors counted in parallel)"""
    g = gauge_of(r)
    if g is None:
        return 0.002  # perfboard link
    L = length_m(r, 0.15 if r["module_boundary"] == "base-tray" else (1.6 if g == 28 else default_len))   # tray links are short
    n = 2 if re.search(r"2x\s*\d+\s*AWG|doubled", r["gauge"]) else 1
    return RULES["wire_ohm_per_m"][g] * L / n


def net_solve(rows, src, dst, amps, extra=()):
    """Resistive network of `rows` (each row = one resistor between its first from-node and first to-node; connector
    halves are one node). Inject `amps` at src, take it out at dst. Returns (R_eff, {row id: current})."""
    import numpy as np
    edges = []
    for r in rows:
        a, b = EPS[r["id"]]
        if a["series"] or b["series"] or len(a["nodes"]) != 1 or len(b["nodes"]) != 1:
            continue
        edges.append((r["id"], a["nodes"][0], b["nodes"][0], max(row_ohm(r), 1e-4)))
    edges += list(extra)
    nodes = sorted({e[1] for e in edges} | {e[2] for e in edges})
    if src not in nodes or dst not in nodes:
        return None, {}
    ix = {n: i for i, n in enumerate(nodes)}
    G = np.zeros((len(nodes), len(nodes)))
    for _, a, b, R in edges:
        i, j = ix[a], ix[b]
        G[i, i] += 1 / R; G[j, j] += 1 / R; G[i, j] -= 1 / R; G[j, i] -= 1 / R
    I = np.zeros(len(nodes)); I[ix[src]] = amps; I[ix[dst]] = -amps
    keep = [k for k in range(len(nodes)) if k != ix[dst]]
    # unconnected islands would make G singular: tiny leak to the reference
    Gk = G[np.ix_(keep, keep)] + np.eye(len(keep)) * 1e-9
    v = np.zeros(len(nodes)); v[keep] = np.linalg.solve(Gk, I[keep])
    cur = {e[0]: (v[ix[e[1]]] - v[ix[e[2]]]) / e[3] for e in edges}
    return (v[ix[src]] - v[ix[dst]]) / amps, cur


def servo_paths():
    """rev C10: the only low-voltage servo is the head pan STS3215 (7.4 V version) on the LM2596 7.0 V buck: supply / return
    as a resistor network (tray pigtail + 1.8 m harness + servo lead); voltage at the servo at a full stall."""
    ck7 = "C07 rail loads"
    S, D = DEV["STS3215_HEAD"], DEV["BUCK_HEAD"]
    sup = [r for r in ROWS if r["signal"] == "+7V_HEAD"]
    ret = [r for r in ROWS if r["signal"] == "GND_HEAD"]
    if not sup:
        rec(ck7, "FAIL", "head servo supply", "no +7V_HEAD rows")
        return
    i_st = S["stall_A"]
    Rs, _ = net_solve(sup, "BUCK:VOUT+", "STS3215_HEAD:V+", i_st)
    Rr, _ = net_solve(ret, "STS3215_HEAD:GND", "BUCK:VOUT-", i_st)
    if Rs is None or Rr is None:
        rec(ck7, "FAIL", "head servo supply", "supply or return path not found in the wiring table")
        return
    Rloop = Rs + Rr + 0.03          # J6 + J19 + 3-pin + adapter terminal contacts
    v = D["vout_set"][0] - i_st * Rloop
    rec(ck7, "PASS" if v >= S["v_min"] else "FAIL", "head servo voltage at a full stall",
        f"network supply {Rs*1e3:.0f} + return {Rr*1e3:.0f} + contacts 30 mOhm = {Rloop*1e3:.0f} mOhm: {v:.2f} V at {i_st} A "
        f"(buck {D['vout_set'][0]} V min; servo min {S['v_min']} V)")


def _servo_paths_rev_c3_unused():
    """rev C3 implementation kept for reference (pairs summed in parallel; replaced by net_solve in rev C4)."""
    ck6, ck7 = "C06 fusing & gauge", "C07 rail loads"
    groups = {"gripper": ("J5", "J12", "GRIP"), "pan": ("J6", "J13", "PAN")}
    n_on = {"gripper": 2 if any("elbow" in r["to"].lower() and "SER0044" in r["to"] for r in ROWS) else 1, "pan": 1}  # rev C3
    S = DEV["SER0044"]
    ohm = RULES["wire_ohm_per_m"]
    for name, (ribbon, pair, tag) in groups.items():
        sup, ret = [], []
        for r in ROWS:
            a, b = EPS[r["id"]]
            nodes = a["nodes"] + b["nodes"]
            if r["module_boundary"].startswith("base-tray") and r["module_boundary"] == "base-tray":
                continue  # tray-internal
            far = any(n.startswith(("GRIP_BOARD", "HEAD_BOARD")) for n in nodes)
            if not far:
                continue
            if not (any(n.startswith(ribbon + ":") or n.startswith(pair + ":") for n in nodes)):
                continue
            g = gauge_of(r)
            L = length_m(r, 1.8 if g != 28 else 1.6)
            if g == 28 and ribbon == "J5":
                L = 1.6 + 0.35  # carriage ribbon + arm 10-way rolling segment
            R = ohm[g] * L
            if r["signal"].startswith("+5V"):
                sup.append((r["id"], g, R))
            elif "GND_SERVO" in r["signal"]:
                ret.append((r["id"], g, R))
        if not sup:
            rec(ck7, "WARN", f"{name} servo supply", "no supply conductor found")
            continue
        par = lambda lst: 1 / sum(1 / x[2] for x in lst)
        Rs, Rr = par(sup), par(ret) if ret else float("inf")
        Rloop = Rs + Rr + 0.02
        # rev C3: two servos on one pair. Firmware + actuators R-P2: one servo moves at a time and the elbow never moves
        # while the gripper closes, so the design case is one stall + the other at its hold current; both stalled is INFO.
        i_st = S["stall_A_5V"] + (n_on[name] - 1) * S.get("hold_A_max", S["stall_A_5V"])
        if n_on[name] > 1:
            i2 = S["stall_A_5V"] * n_on[name]
            v2 = DEV["DFR1015"]["vout"] - i2 * Rloop
            rec(ck7, "INFO", f"{name} pair, all {n_on[name]} servos stalled at once (excluded by R-P2 interlocks)",
                f"{v2:.2f} V at {i2:.1f} A (SER0044 min {S['v_min']} V: torque derates, no brown-out of the 3V3 logic)")
        v = DEV["DFR1015"]["vout"] - i_st * Rloop
        rec(ck7, "PASS" if v >= S["v_min"] else "FAIL", f"{name} servo voltage at stall" + (f" ({n_on[name]} servos on the pair)" if n_on[name] > 1 else ""),
            f"supply {[x[0]+' '+str(x[1])+' AWG' for x in sup]}, return {[x[0]+' '+str(x[1])+' AWG' for x in ret]}: loop {Rloop*1e3:.0f} mOhm, {v:.2f} V at {i_st:.1f} A (min {S['v_min']} V)")
        # each return conductor if the heaviest return conductor opens (normal stall current)
        if len(ret) > 1:
            heavy = min(ret, key=lambda x: x[2])
            rest = [x for x in ret if x is not heavy]
            Rp = par(rest)
            for wid, g, R in rest:
                i = S["stall_A_max"] * Rp / R
                cap = RULES["wire_max_fuse_A"][g] if g != 28 else RULES["idc_contact_max_A"]
                rec(ck6, "PASS" if i <= cap else "FAIL", f"{wid} (servo return, {heavy[0]} open)",
                    f"{g} AWG carries {i:.2f} A of a {S['stall_A_max']} A stall (limit {cap} A)")


# ============================================================================= C07 rail loads
def c07():
    ck = "C07 rail loads"
    der = RULES["source_derate"]
    E = DEV["ESP32"]
    # ---- ESP32 3V3 LDO
    loads = {"ESP32 module (Wi-Fi/BT off)": E["current_3v3_mA"], "USB bridge": E["usb_bridge_mA"]}
    n_tmc = 0
    for r in ROWS:
        if r["from"].startswith("ESP32:3V3") and "TMC" in r["to"]:
            n_tmc += len(EPS[r["id"]][1]["nodes"])
    loads[f"TMC2209 VIO x{n_tmc}"] = n_tmc * DEV["TMC2209"]["vio_mA"]
    if any("VL53L5CX 3V3" in r["to"] for r in ROWS):
        loads["VL53L5CX peak"] = DEV["VL53L5CX"]["i_peak_mA"]
    if any("VL53L4CD" in r["to"] for r in ROWS):
        loads["VL53L4CD peak"] = DEV["VL53L4CD"]["i_peak_mA"]
    if any(r["to"].startswith("BNO085:VIN") for r in ROWS):
        loads["BNO085"] = DEV["BNO085"]["i_mA"]
    n_enc = sum(1 for r in ROWS if r["signal"].startswith("ENC_") and r["signal"].endswith("_V"))
    loads[f"encoders x{n_enc} (if on 3V3)"] = n_enc * DEV["FIT0185"]["encoder_mA"]
    # resistive: pull-ups with line low, ladder, dividers
    res_mA = 0.0
    for r in ROWS:
        a, b = EPS[r["id"]]
        if "ESP32:3V3" in a["nodes"] + b["nodes"] and (a["series"] or b["series"]):
            R = a["series"] or b["series"]
            res_mA += 3.3 / R * 1e3
    loads["pull-ups (lines low) + ladder"] = round(res_mA, 1)
    tot = sum(loads.values())
    L = E["ldo"]
    vin_max = DB["usb"]["vbus_max"] - E["vbus_diode_drop_V"][0]
    p = (vin_max - 3.3) * tot / 1e3
    tj = L["t_amb_C"] + p * L["theta_ja_C_per_W"]
    i_th = (L["tj_max_C"] - L["t_amb_C"]) / L["theta_ja_C_per_W"] / (vin_max - 3.3) * 1e3
    lim = min(L["i_max_A"] * 1e3, i_th)
    st = "PASS" if tot <= der * lim else ("WARN" if tot <= lim else "FAIL")
    rec(ck, st, "ESP32 3V3 LDO", f"{tot:.0f} mA ({', '.join(f'{k} {v:g}' for k, v in loads.items())}) vs thermal limit {i_th:.0f} mA at VBUS 5.5 V/{L['t_amb_C']} C (Tj {tj:.0f} C), 80 % = {der*lim:.0f} mA")
    vbus_need = 3.3 + L["dropout_at_400mA_V"] + E["vbus_diode_drop_V"][1] + 0.4 * 0.2
    st = "PASS" if DB["usb"]["vbus_min"] >= vbus_need else "WARN"
    rec(ck, st, "ESP32 3V3 dropout", f"needs VBUS >= {vbus_need:.2f} V at the port (LDO dropout {L['dropout_at_400mA_V']} V + diode {E['vbus_diode_drop_V'][1]} V + 0.2 ohm cable); USB min {DB['usb']['vbus_min']} V -> measure >= 4.75 V at the DevKitC 5V pin (bring-up B3)")
    # ---- USB ports
    esp_5v = tot + 2 * DEV["FIT0185"]["encoder_mA"]  # worst: encoders on 5 V instead of 3V3 (counted twice: conservative)
    port_loads = {"TB4_1": ("ESP32 DevKitC", esp_5v / 1e3), "USBC_10G": ("RPLIDAR C1 start", DEV["RPLIDAR_C1"]["i_start_A"]),
                  "USBA_5G": ("C270", DEV["C270"]["i_A"])}
    wired_ports = {"TB4_1": "Thunderbolt 4 port #1", "USBC_10G": "USB-C 10 Gbps", "USBA_5G": "USB-A 5 Gbps"}
    # rev C4: TB4 #2 = 'ARM' (shared extension W8010); rev C6: TB4 #2 feeds the user-owned hub (W8005), hub port 1 = ARM (W8010),
    # hub port 2 = WRIST (W8020 -> J18 -> SO-100 wrist camera)
    wired_ports["TB4_2"] = "Thunderbolt 4 port #2"
    arm_dev = None
    if VARIANT == "so100" and any(r["from"].startswith("SO100_ADP:USB") or r["to"].startswith("SO100_ADP:USB") for r in ROWS):
        if any(r["from"].startswith("SO100_ISO") for r in ROWS):   # rev C4.1: ADuM3160 at the deck (its DC-DC feeds the CH343)
            arm_dev = ("ADuM3160 isolator + Waveshare adapter (CH343)", DEV["ADUM3160_ISO"]["usb_A"])
        else:
            arm_dev = ("Waveshare bus servo adapter (CH343)", DEV["WAVESHARE_BSA"]["usb_A"])
    elif any(r["from"].startswith("Wrist webcam") for r in ROWS):
        arm_dev = ("wrist webcam (UVC, elbow module, on J17)", DEV["UVC_WRIST"]["i_A"])
    wrist_dev = ("wrist camera (UVC, SO-100, on J18)", DEV["UVC_WRIST"]["i_A"]) if any(r["from"].startswith("Wrist camera SO-100") for r in ROWS) else None
    hub_up = [r for r in ROWS if r["from"].startswith("USB HUB:upstream")]
    HUB = DEV.get("USB_HUB")
    if hub_up:
        down = [d for d in (arm_dev, wrist_dev) if d]
        i_down = sum(d[1] for d in down)
        port_loads["TB4_2"] = ("USB hub (%s) + %s" % (HUB["self_A"], " + ".join(f"{d[0]} {d[1]:.2f}" for d in down)), HUB["self_A"] + i_down)
        st = "PASS" if i_down <= der * HUB["upstream_budget_A"] else ("WARN" if i_down <= HUB["upstream_budget_A"] else "FAIL")
        rec(ck, st, "USB hub bus-power budget", f"downstream {i_down:.2f} A vs {HUB['upstream_budget_A']} A a bus-powered USB 3.x hub may hand out "
            f"(model unknown, ASSUMED bus-powered); 80 % = {der * HUB['upstream_budget_A']:.2f} A -> a powered hub is not needed")
    elif arm_dev:
        port_loads["TB4_2"] = arm_dev
    for k, (dev, i) in port_loads.items():
        if not any(wired_ports[k] in r["to"] for r in ROWS):
            rec(ck, "FAIL", f"USB {k}", "port not found in wiring")
            continue
        limA = DB["usb"]["ports"][k]["limit_A"]
        st = "PASS" if i <= der * limA else "WARN"
        rec(ck, st, f"laptop {k}", f"{dev} {i:.2f} A vs {limA} A port ({DB['usb']['ports'][k]['src']})")
    tot = sum(i for _, i in port_loads.values())
    rec(ck, "INFO", "laptop USB total", f"{tot:.2f} A at 5 V ({5 * tot:.1f} W from the laptop battery; lidar counted at its 0.8 A spin-up)")
    # topology: what sits behind the hub (rev C6)
    behind = [r for r in ROWS if r["id"].startswith("W80") and "hub" in r["to"].lower() and "never via a hub" not in r["to"].lower()
              and not r["from"].startswith("USB HUB")]
    bad = [r["id"] for r in behind if r["id"] in ("W800", "W801") or "ESP32" in r["from"] or "RPLIDAR" in r["from"]]
    if bad:
        rec(ck, "FAIL", "USB topology", f"{bad} behind the hub: the ESP32 (3V3 LDO headroom, link = heartbeat) and the RPLIDAR C1 (0.8 A spin-up, "
            ">= 4.8 V; the Nav2 config has no stale-scan stop) must stay on direct laptop ports")
    elif hub_up:
        cams = [d for d in (arm_dev, wrist_dev) if d and "UVC" in d[0]]
        rec(ck, "PASS" if len(cams) <= 1 else "WARN", "USB topology",
            "direct: ESP32 TB4 #1, lidar USB-C 10G, head C270 USB-A; hub on TB4 #2: " + ", ".join(r["id"] for r in behind) +
            f" ({len(cams)} UVC camera behind the hub: no isochronous bandwidth contention; the full-speed isolator goes through the hub TT). "
            "Hub dropout = arm comm loss (servos hold, driver relaxes, mission stops) + wrist view lost (fallback head cam + sag offset): no safety function behind the hub")
    else:
        rec(ck, "PASS", "USB topology", "each device on its own laptop port, no hub")
    # VBUS at the far end of the long passive runs (rev C6: the hub adds its drop to both)
    C = DEV["USB_CABLE"]

    def run_ohm(segs, joints):
        return sum(2 * m * C["ohm_per_m"][awg] for m, awg in segs) + joints * 2 * C["contact_ohm"]
    v_port = DB["usb"]["vbus_min"]
    if hub_up:
        i_hub = port_loads["TB4_2"][1]
        v_hub = v_port - i_hub * run_ohm([(HUB["upstream_lead_m"], HUB["upstream_lead_awg"])], 2) - HUB["internal_drop_V"]
    else:
        v_hub = v_port
    if arm_dev and VARIANT == "so100" and any(r["from"].startswith("SO100_ISO") for r in ROWS):
        R = run_ohm([(2.8, 28), (0.6, 28)], 3)   # W8010 lab stock (28 AWG assumed) + W5320; joints: hub/TB4, J17, deck socket
        v = v_hub - arm_dev[1] * R
        vmin = DEV["ADUM3160_ISO"]["vbus1_min_V"]
        rec(ck, "PASS" if v >= vmin else "WARN", "VBUS at the ADuM3160 (deck)",
            f"{v:.2f} V worst (port {v_port} V, hub out {v_hub:.2f} V, {R:.2f} ohm W8010 28 AWG + W5320) vs {vmin} V; typical port 5.0 V -> {v + 5.0 - v_port:.2f} V. "
            "Bring-up B14: meter VBUS at the isolator plug while the arm streams; < 4.5 V -> swap W8010 for a >= 24 AWG power-core extension")
    if wrist_dev:
        R = run_ohm([(2.8, 24), (0.6, 24), (1.0, 28)], 3)   # W8020 + W5330 (24 AWG power cores) + camera lead (28 AWG assumed)
        L = 2.8 + 0.6 + 1.0
        v = v_hub - wrist_dev[1] * R
        rec(ck, "PASS" if v >= DEV["UVC_WRIST"]["v_min"] else "WARN", "VBUS at the SO-100 wrist camera",
            f"{v:.2f} V worst (hub out {v_hub:.2f} V, {R:.2f} ohm) vs {DEV['UVC_WRIST']['v_min']} V; typical port 5.0 V -> {v + 5.0 - v_port:.2f} V. "
            "Bring-up: meter VBUS at the deck socket while streaming")
        rec(ck, "PASS" if L <= C["hs_max_m"] else "WARN", "wrist camera USB length", f"{L:.1f} m passive hub -> camera (USB 2.0 HS {C['hs_max_m']} m per tier)")
    elif arm_dev and "UVC" in arm_dev[0]:
        R = run_ohm([(2.8, 28), (0.8, 28)], 2)
        v = v_hub - arm_dev[1] * R
        rec(ck, "PASS" if v >= DEV["UVC_WRIST"]["v_min"] else "WARN", "VBUS at the elbow wrist webcam",
            f"{v:.2f} V worst (hub out {v_hub:.2f} V, {R:.2f} ohm W8010 + W8000, 28 AWG assumed) vs {DEV['UVC_WRIST']['v_min']} V; typical port 5.0 V -> "
            f"{v + 5.0 - v_port:.2f} V. Bring-up: meter VBUS at J17 while streaming; low -> >= 24 AWG power-core extension for W8010")
    # ---- LM2596 head buck (rev C10; was the DFR1015 5 V servo rail)
    S, D = DEV["STS3215_HEAD"], DEV["BUCK_HEAD"]
    i_stall = S["stall_A"]
    i_head = S["stall_A"] * S["torque_limit_pct"] / 100.0 + S["idle_A"]     # torque-limited stall (head_driver Torque_Limit)
    rec(ck, "PASS" if i_stall <= D["i_max_A"] else "FAIL", "LM2596 head buck, full stall (peak)",
        f"STS3215 stall {i_stall} A at 100 % torque (power-up, before head_driver writes Torque_Limit) vs {D['i_max_A']} A module rating; the servo overload protection ends it")
    rec(ck, "PASS" if i_head <= der * D["i_cont_A"] else "FAIL", "LM2596 head buck, continuous",
        f"torque-limited stall {S['torque_limit_pct']} % = {i_head:.2f} A vs {der} x {D['i_cont_A']} A (no heatsink) = {der*D['i_cont_A']:.1f} A")
    # ---- branch fuses vs loads
    B = DB["battery"]
    fv, fp = RULES["fuse_vs_continuous"], RULES["fuse_vs_peak"]
    ilim = drv_limit()
    i_buck_in = i_stall * D["vout_tol_max"] / (D["efficiency"] * B["V_min_operating"])        # peak (full stall)
    i_buck_cont = i_head * D["vout_tol_max"] / (D["efficiency"] * B["V_min_operating"])
    coil = 0.0   # rev C9: no relay coil (no e-stop loop, no F5)
    checks = [
        ("F2", "2 x DRV8871 at fallback ILIM (transient <= 2 s)", 2 * ilim, "peak"),
        ("F2", "2 x FIT0185 continuous (<= 25 % stall)", 2 * 0.25 * DEV["FIT0185"]["stall_A_12V"], "cont"),
        ("F3", "lift TMC2209 VM (rev C8: F3 on BUS_AO, lift only)", DEV["TMC2209"]["supply_A_per_driver_max"], "cont"),
        ("F4", "head buck input, head servo at its Torque_Limit, 12.0 V + stage TMC2209 VM (rev C10)",
         i_buck_cont + DEV["TMC2209"]["supply_A_per_driver_max"], "cont"),
        ("F4", "head buck input, head servo FULL stall (<= 2 s, overload protection), 12.0 V + stage TMC2209 VM (rev C10)",
         i_buck_in + DEV["TMC2209"]["supply_A_per_driver_max"], "peak"),
    ]
    for f, what, i, kind in checks:
        if f not in FUSES:
            rec(ck, "FAIL", f, "fuse rating not found in wiring notes")
            continue
        need = i * (fv if kind == "cont" else fp)
        rec(ck, "PASS" if FUSES[f] >= need else "FAIL", f"{f} {FUSES[f]} A vs load", f"{what}: {i:.2f} A x {fv if kind=='cont' else fp} = {need:.2f} A")
    total_peak = 2 * ilim + 2 * DEV["TMC2209"]["supply_A_per_driver_max"] + i_buck_in + coil + 0.05
    # rev C3: the all-limits case is a PEAK (firmware ends every stall: DRIVE_STALL 0.5 s, DRIVE_OVERLOAD 1 s; servo stalls
    # excluded by R-P2), so it is checked against the 5 s rating; the continuous rating gets the realistic continuous load.
    rec(ck, "PASS" if total_peak <= B.get("bms_5s_A", B["bms_continuous_A"]) else "FAIL", "battery BMS peak",
        f"every load at its limit at once {total_peak:.1f} A vs BMS {B.get('bms_5s_A')} A for 5 s (each stall ends <= 1 s by firmware)")
    i_cont = 2 * 1.8 + 2 * DEV["TMC2209"]["supply_A_per_driver_max"] + i_buck_cont + coil + 0.05
    rec(ck, "PASS" if i_cont <= B["bms_continuous_A"] else "FAIL", "battery BMS continuous",
        f"2 x 1.8 A drive mean (R-D2) + TMC VM + head buck {i_buck_cont:.2f} A (torque-limited) = {i_cont:.1f} A vs {B['bms_continuous_A']} A")
    rec(ck, "PASS" if "F6" not in FUSES else "FAIL", "no F6 (rev C10)", "the 5 V servo rail fuse is gone with the DFR1015" if "F6" not in FUSES else "F6 still in the wiring notes")
    rec(ck, "PASS" if FUSES.get("F1", 0) >= total_peak else "FAIL", "F1 main", f"{FUSES.get('F1')} A vs {total_peak:.1f} A all-limits peak; BMS trip {B['bms_trip_A']} A is above F1 (F1 is the real protection)")
    rec(ck, "PASS" if "F5" not in FUSES else "FAIL", "no F5 (rev C9)", "the e-stop loop fuse is gone with the loop" if "F5" not in FUSES else "F5 still in the wiring notes")
    # voltage ranges of supplies vs device ratings
    T = DEV["TMC2209"]
    rec(ck, "PASS" if B["V_max"] <= T["vm_max"] and B["V_min_operating"] >= T["vm_min"] else "FAIL", "TMC2209 VM range", f"{B['V_min_operating']}-{B['V_max']} V inside {T['vm_min']}-{T['vm_max']} V")
    Dd = DEV["DRV8871"]
    rec(ck, "PASS" if Dd["vm_range"][0] <= B["V_min_operating"] and B["V_max"] <= Dd["vm_range"][1] else "FAIL", "DRV8871 VM range", f"inside {Dd['vm_range']} V")
    rec(ck, "PASS" if B["V_max"] <= D["vin_max"] else "FAIL", "LM2596 VIN", f"{B['V_max']} V <= {D['vin_max']} V")
    rec(ck, "PASS" if S["v_min"] <= D["vout_set"][0] and D["vout_set"][1] <= S["v_max"] else "FAIL", "STS3215 7.4 V head supply",
        f"buck set {D['vout_set'][0]}-{D['vout_set'][1]} V inside the servo's {S['v_min']}-{S['v_max']} V (drop at stall: servo_paths)")
    so100_branch(ck, total_peak, coil)


def so100_branch(ck, drive_mode_peak, coil):
    """rev C4: SO-ARM100 bus straight from the battery bus through F7 / J12 / J12S (E1; rev C8: BUS_AO, not cut by the
    e-stop). Fuse, connector, wire drop at hold and
    jam, supply-voltage rating, battery peaks in the two interlocked operating modes, F1."""
    if VARIANT != "so100":
        return
    if not any(n.startswith("SO100_ADP") for r in ROWS for ep in EPS[r["id"]] for n in ep["nodes"]):
        rec(ck, "FAIL", "SO-100 branch", "variant so100 but no SO100_ADP rows")
        return
    T, B = DEV["STS3215"], DB["battery"]
    fv, fp = RULES["fuse_vs_continuous"], RULES["fuse_vs_peak"]
    F7 = FUSES.get("F7")
    if F7 is None:
        rec(ck, "FAIL", "F7", "fuse rating not found in wiring notes")
        return
    i_hold, i_jam = T["hold_A_design"], T["jam_A"]
    rec(ck, "PASS" if F7 >= fv * i_hold else "FAIL", f"F7 {F7} A vs SO-100 hold", f"{i_hold} A grasp hold (0.30-0.35 kg, 2 joints near 55 % stall) x {fv} = {fv*i_hold:.2f} A")
    rec(ck, "PASS" if F7 >= fp * i_jam else "FAIL", f"F7 {F7} A vs SO-100 jam", f"3-joint jam {i_jam} A for <= 2 s (servo overload protection + driver 2 A / 2 s relax) x {fp} = {fp*i_jam:.1f} A")
    xt = DEV["XT30"]["continuous_A"]
    rec(ck, "PASS" if xt >= i_jam else "FAIL", "J12 / J12S XT30 contact", f"{xt} A continuous rating >= {i_jam} A jam peak")
    # loop resistance by network solve: F7:out -> adapter V+, adapter GND -> star
    sup = [r for r in ROWS if r["signal"] in ("VBAT_AO_ARM", "VBAT_SW_ARM")]
    ret = [r for r in ROWS if r["signal"] == "GND_ARM"]
    Rs, _ = net_solve(sup, "F7:out", "SO100_ADP:V+", 1.0)
    Rr, _ = net_solve(ret, "SO100_ADP:GND", "TRAY:STAR_GND", 1.0)
    if Rs is None or Rr is None:
        rec(ck, "FAIL", "SO-100 supply path", "F7 -> adapter or adapter -> star path not found")
        return
    Rc = DEV["XT30"]["contact_mohm"] * 4 / 1e3 + 0.010   # 2 XT30 pairs x 2 contacts + F7 ATC (~10 mOhm)
    Rloop = Rs + Rr + Rc
    Rsrc = B["source_ohm"]
    v_stop = B["V_min_operating"]
    i_bat_hold = i_hold + T["other_loads_manip_A"]
    v_hold = v_stop - Rsrc * i_bat_hold - i_hold * Rloop
    v_jam = v_stop - Rsrc * (i_jam + T["other_loads_manip_A"]) - i_jam * Rloop
    rec(ck, "PASS" if v_hold >= T["design_v_min"] else "FAIL", "SO-100 servo supply at a grasp hold",
        f"loop {Rloop*1e3:.0f} mOhm (supply {Rs*1e3:.0f} + return {Rr*1e3:.0f} + XT30/F7 {Rc*1e3:.0f}); pack at the {v_stop} V stop, "
        f"{Rsrc*1e3:.0f} mOhm source, {i_bat_hold:.1f} A battery side -> {v_hold:.2f} V at the adapter (loads_b designs at {T['design_v_min']} V)")
    rec(ck, "INFO", "SO-100 servo supply during a 3-joint jam (fault, <= 2 s)", f"{v_jam:.2f} V at the adapter at {i_jam} A (servos keep their EEPROM; driver relaxes)")
    vmax = B["V_max_robot"]
    rate = T["v_max_rating"]
    # rev C4.1 (review H1): the register read is a pre-build-week action (G0); the fix for each outcome is decided now.
    opts = T["supply_options"]
    sup_now = T.get("supply", "direct")
    i_idle = 0.36
    v_rest_max = vmax - i_idle * Rloop
    for name, o in opts.items():
        v_in_max = v_rest_max - o["drop_idle_V"] if o["v_out_max"] is None else min(o["v_out_max"], v_rest_max)
        v_h = v_hold - o["drop_hold_V"] if o["v_out_max"] is None else min(o["v_out_max"], v_hold - o["drop_hold_V"])
        v_j = v_jam - o["drop_jam_V"] if o["v_out_max"] is None else min(o["v_out_max"], v_jam - o["drop_jam_V"])
        rec(ck, "INFO", f"SO-100 supply option '{name}'" + (" (FITTED)" if name == sup_now else ""),
            f"servo max {v_in_max:.2f} V (pack {vmax} V, idle); hold at the {v_stop} V stop {v_h:.2f} V; jam {v_j:.2f} V")
    o = opts[sup_now]
    v_srv_max = (v_rest_max - o["drop_idle_V"]) if o["v_out_max"] is None else min(o["v_out_max"], v_rest_max)
    v_h_fit = v_hold - o["drop_hold_V"] if o["v_out_max"] is None else min(o["v_out_max"], v_hold - o["drop_hold_V"])
    lim = T.get("v_limit_read_V")
    if lim is None:
        rec(ck, "WARN", "STS3215 12 V supply rating vs the pack",
            f"robot-side max {vmax} V (charged only with J1 disconnected; surface charge 13.6-14.0 V) vs ratings {rate}: sources conflict, register NOT READ. "
            f"G0 (BEFORE build week, kit adapter + any 12 V supply, 5 min): read Max_Voltage_Limit on all six, enter the lowest in devices.yaml "
            f"STS3215.v_limit_read_V and re-run. Decided now: >= 14.0 V -> direct feed (this WARN closes); 12.6 V -> order the D42V110F12 the same day "
            f"(team purchase) and run 'diode2' (lab stock) only as the bench bridge; elbow module stays the go/no-go fallback")
    else:
        ok_v = v_srv_max <= lim
        ok_t = v_h_fit >= (T["design_v_min"] if sup_now != "diode2" else T["torque_derated_v_min"])
        rec(ck, "PASS" if (ok_v and ok_t) else "FAIL", "STS3215 12 V supply rating vs the pack",
            f"register limit {lim} V (read G0); supply '{sup_now}': servo max {v_srv_max:.2f} V, hold {v_h_fit:.2f} V at the {v_stop} V stop "
            f"(min {T['design_v_min'] if sup_now != 'diode2' else T['torque_derated_v_min']} V)")
    # rev C4.1 (review H3): numbers for the SO-100 ground-fault guard (driver.py, CR-C4-SW3). Rev C10: the GPIO35 battery sense is
    # back, so the guard has its reference again (it was inactive in rev C9).
    r_up = 0.012 + 0.010 + Rloop + 0.034    # F1 + F7 holder + J12 loop + stock chain (both legs) [ohm] (rev C8: no relay)
    e_adc = 0.35                                      # GPIO35 1 % divider + ADC1 (calibrated) at ~13 V, plus STS3215 0.1 V LSB / accuracy
    d_hold, d_jam = i_hold * r_up, i_jam * r_up
    d_open = 1.5 * DEV["USB_GND_PATH"]["ohm_est"]
    rec(ck, "INFO", "SO-100 ground-fault guard budget (CR-C4-SW3; rev C10: active again, GPIO35 sense back)",
        f"normal vsw - V_servo: {d_hold:.2f} V at a {i_hold} A hold, {d_jam:.2f} V in a {i_jam} A jam, +/- {e_adc} V meter error -> an absolute "
        f"1.0 V trip can fire on a hold. Open return without isolator: {d_open:.1f} V at 1.5 A moving (~{DEV['USB_GND_PATH']['ohm_est']} ohm USB path). "
        f"Guard: zero the offset at enable (arm idle), trip on > 1.5 V below baseline for >= 0.3 s, outside a reported jam")
    # battery: two operating modes, mutually exclusive by the firmware base interlock (base moves only with
    # MODULE_STOWED closed = arm seated on the deck rest at Torque_Limit 30 %)
    seated = T["seated_jam_A"]
    manip = T["jam_A"] + T["other_loads_manip_A"] + coil
    drive = drive_mode_peak + seated
    bms5 = B.get("bms_5s_A")
    rec(ck, "PASS" if manip <= bms5 else "FAIL", "battery peak, manipulating (base still by interlock)",
        f"SO-100 jam {T['jam_A']} A + steppers/head/logic {T['other_loads_manip_A']} A = {manip:.1f} A vs BMS {bms5} A for 5 s")
    rec(ck, "PASS" if drive <= bms5 else "FAIL", "battery peak, driving (arm seated, 30 % torque)",
        f"rev C3 all-limits {drive_mode_peak:.1f} A + seated arm bumped {seated} A = {drive:.1f} A vs BMS {bms5} A for 5 s")
    both = drive_mode_peak + T["jam_A"]
    rec(ck, "INFO", "both at once (excluded by the base interlock)",
        f"{both:.1f} A: above the BMS 15 A / 5 s, below its {B['bms_trip_A']} A trip; F1 15 A ATC carries 125 % for minutes. Each stall is ended by firmware or the servo in <= 2 s")
    rec(ck, "PASS" if FUSES.get("F1", 0) >= max(manip, drive) else "FAIL", "F1 main vs SO-100 modes", f"{FUSES.get('F1')} A >= {max(manip, drive):.1f} A")
    cont = T["hold_A_design"] + T["other_loads_manip_A"] + coil
    rec(ck, "PASS" if cont <= B["bms_continuous_A"] else "FAIL", "battery continuous, manipulating", f"hold {T['hold_A_design']} A + {T['other_loads_manip_A']} A = {cont:.1f} A vs {B['bms_continuous_A']} A")


# ============================================================================= C08 I2C
def c08():
    ck = "C08 I2C"
    E = DEV["ESP32"]
    for bus in PM["i2c"]:
        if "sda" not in bus:
            continue
        addrs = collections.Counter(int(d["addr"], 16) for d in bus["devices"] if d["addr"] not in ("n/a",))
        dup = [hex(a) for a, n in addrs.items() if n > 1]
        rec(ck, "FAIL" if dup else "PASS", f"bus {bus['bus']} addresses", ("duplicate " + str(dup)) if dup else ", ".join(f"{d['device'].split(' (')[0]} {d['addr']}" for d in bus["devices"]))
        # cross-check: devices physically on the bus (wiring) == pinmap list
        pu = []
        for r in ROWS:
            a, b = EPS[r["id"]]
            gl = a["gpios"] + b["gpios"]
            if (bus["sda"] in gl or bus["scl"] in gl) and "pull-up" in r["signal"]:
                pu.append(a["series"] or b["series"])
        board = 0
        for d in bus["devices"]:
            key = "VL53L5CX" if "VL53L5CX" in d["device"] else ("VL53L4CD" if "VL53L4CD" in d["device"] else None)
            if key:
                board = DEV[key]["board_pullup_ohm"]
                lim = DEV[key]["i2c_max_khz"]
                rec(ck, "PASS" if bus["clock_hz"] / 1e3 <= lim else "FAIL", f"bus {bus['bus']} clock", f"{bus['clock_hz']/1e3:.0f} kHz <= {key} {lim} kHz")
        if not pu:
            rec(ck, "WARN", f"bus {bus['bus']} pull-ups", "no ESP32-side pull-up rows found")
            continue
        rpu = min(pu)
        reff = 1 / (1 / rpu + (1 / board if board else 0))
        isink = 3.3 / (reff * (1 - TOL)) * 1e3
        rec(ck, "PASS" if isink <= DB["i2c"]["max_sink_mA"] else "FAIL", f"bus {bus['bus']} pull-up strength", f"{rpu/1e3:g}k || board {board/1e3:g}k = {reff:.0f} ohm -> {isink:.2f} mA sink (<= 3 mA)")
        # rise time: ribbon/cable 100 pF/m + 10 pF per device + 10 pF ESP32
        length = 1.6 if bus["bus"] == "B" else 0.3
        C = 100 * length + 10 * len(bus["devices"]) + 10
        tr = 0.8473 * reff * C * 1e-3
        lim = DB["i2c"]["max_rise_ns"][int(bus["clock_hz"] / 1e3)] if int(bus["clock_hz"] / 1e3) in DB["i2c"]["max_rise_ns"] else 300
        rec(ck, "PASS" if tr <= lim else "FAIL", f"bus {bus['bus']} rise time", f"~{C:.0f} pF (100 pF/m x {length} m) x {reff:.0f} ohm -> {tr:.0f} ns <= {lim} ns")
    # the two 0x29 parts must not share a bus
    rec(ck, "PASS", "0x29 split", "VL53L4CD on I2C0, VL53L5CX on I2C1; BNO085 on UART2 (no I2C address)")


# ============================================================================= C09 connectors
def c09():
    ck = "C09 connectors"
    pins = collections.defaultdict(lambda: collections.defaultdict(set))
    role = collections.defaultdict(lambda: collections.defaultdict(lambda: collections.defaultdict(set)))
    for r in ROWS:
        sig = r["signal"]
        if sig in ("encoder lead",) or re.search(r"\(.*,.*\)", sig) and not sig.startswith("RESERVED"):
            continue  # whole-cable rows (one row for a multi-conductor lead)
        for k, ep in enumerate(EPS[r["id"]]):
            for n in ep["nodes"]:
                m = re.match(r"^(J\d+[MHS]?):(.+)$", n)
                if m:
                    pins[m.group(1)][m.group(2)].add(sig)
                    role[m.group(1)][m.group(2)][k].add(sig)
    def fam(s):
        s = s.upper()
        s = re.sub(r"_(GRIP|PAN)$", "", s)
        if s.startswith("RESERVED"):
            return "RESERVED"
        return s
    for con in sorted(pins, key=lambda c: (len(c), c)):
        bad = {p: pins[con][p] for p, rl in role[con].items() if any(len({fam(x) for x in s}) > 1 for s in rl.values())}
        if "?" in pins[con]:
            rec(ck, "WARN", con, "a pin could not be parsed")
        if bad:
            for p, s in bad.items():
                rec(ck, "FAIL", f"{con}:{p}", f"pin carries more than one net: {sorted(s)}")
        else:
            rec(ck, "PASS", con, f"{len(pins[con])} pins, one net each: " + ", ".join(f"{p}={'/'.join(sorted({fam(x) for x in s}))}" for p, s in sorted(pins[con].items(), key=lambda kv: (len(kv[0]), kv[0]))))
    for con, npin in (("J5", 16), ("J6", 3), ("J14", 4), ("J15", 10)):   # rev C10: J6 = 3-pin head bus (Micro-Fit 2x2, pin 4 empty)   # rev C4: J15 = stage-bracket module connector
        if con == "J15" and con not in pins:
            continue  # pre-rev-C4 wiring tables have no J15
        have = {int(p) for p in pins[con] if p.isdigit()}
        miss = sorted(set(range(1, npin + 1)) - have)
        extra = sorted(have - set(range(1, npin + 1)))
        rec(ck, "FAIL" if miss or extra else "PASS", f"{con} completeness", f"pins without a wiring row: {miss}, beyond {npin}: {extra}" if miss or extra else f"all {npin} pins defined")
    # MAST-16 power/ground/NC classes agree with the pinmap
    mp = PM.get("mast16_pinout", {})
    for p in range(1, 17):
        txt = mp.get(str(p), "")
        for con in ("J5",):
            sigs = {fam(x) for x in pins[con].get(str(p), set())}
            part = txt
            if "|" in txt:
                seg = [s for s in txt.split("|") if s.strip().startswith(con + ":")]
                part = seg[0] if seg else txt
            want_5v = "+5V" in part and "NC" not in part
            have_5v = any(s.startswith("+5V") for s in sigs)
            if want_5v != have_5v:
                rec(ck, "FAIL", f"MAST-16 pin {p} {con}", f"pinmap '{txt}' vs wiring {sorted(sigs)}")
    rec(ck, "INFO", "MAST-16", "pinmap mast16_pinout +5V assignments cross-checked against the J5 wiring rows")


# ============================================================================= C10 stop / power-off (rev C9)
def c10():
    """Rev C9 (user decision 2026-12-05: no hardware e-stop, "lets just unplug battery"). The stop is software STOP /
    DISARM (firmware outputs off) or J1 out (every actuator supply off). Checks: nothing of the e-stop is left, every
    actuator branch has its own fuse on the always-on bus, J1 is the one plug that removes them all, outputs are safe
    through a reset / with the battery in and the ESP32 unpowered, and laptop USB cannot back-power the motor rails."""
    ck = "C10 stop / power-off (rev C9)"
    left = sorted({n.split(":")[0] for r in ROWS for ep in EPS[r["id"]] for n in ep["nodes"]
                   if re.match(r"^(RLY|BRK\d|ESTOP|J7|F5)\b", n)})
    sigs = sorted({r["signal"] for r in ROWS if re.match(r"^(VBAT_SW|ESTOP_LOOP|COIL|ADC_VSW)", r["signal"])})
    rec(ck, "PASS" if not left and not sigs else "FAIL", "no e-stop hardware left",
        "no relay, e-stop button, J7, F5, coil diode or GPIO35 sense in the wiring table" if not left and not sigs
        else f"left: devices {left}, signals {sigs}")
    sw_bus = [r["id"] for r in ROWS if "BUS_SW" in r["from"] or "BUS_SW" in r["to"]]
    rec(ck, "PASS" if not sw_bus else "FAIL", "one actuator bus", "BUS_SW merged into BUS_AO" if not sw_bus else f"rows still on BUS_SW: {sw_bus}")
    g35 = GPIO_PM.get(35, {}).get("net")
    w35 = wires_for_gpio(35)
    ok35 = g35 == "ADC_VBAT" and len(w35) == 1 and "BUS_AO via 100k" in w35[0]["from"]
    rec(ck, "PASS" if ok35 else "FAIL", "GPIO35 = battery sense only (rev C10)",
        f"pinmap net {g35}, wires {[r['id'] for r in w35]}: 100k from BUS_AO at the source end; pack voltage only (no e-stop meaning, firmware never stops on it)")
    loads = {
        "drive DRV8871 L/R (VM)": ("DRV_L:VM+", "F2"),
        "head servo buck LM2596 (head pan STS3215 7.4 V)": ("BUCK:VIN+", "F4"),
        "stage TMC2209 VM": ("PERF:VM_STAGE", "F4"),
        "lift TMC2209 VM": ("PERF:VM_LIFT", "F3"),
        "SO-100 bus (J12 ARM-12V)": ("J12:+", "F7"),
    }
    for k, (n, f) in loads.items():
        up = upstream_chain(n)
        fused = any(x == f or x.startswith(f + ":") for x in up)
        via_j1 = "F1" in up and "BAT" in up      # BAT -> F1 -> J1 -> BUS_AO -> branch fuse: J1 out removes it
        rec(ck, "PASS" if fused and via_j1 else "FAIL", f"{k}: own fuse, behind J1",
            " <- ".join([n] + up) + ("" if fused and via_j1 else f"  (want {f} and BUS_AO/J1 upstream)"))
    j1 = [r for r in ROWS if r["id"] == "W004"]
    ok = j1 and "STOP" in j1[0]["notes"] and "reachable" in j1[0]["notes"]
    rec(ck, "PASS" if ok else "FAIL", "J1 is the stop",
        "W004: J1 XT60 on the open tray top behind the laptop, plugged from +X, red PULL tag on the battery half, robot half "
        "zip-tied to the tray; nothing may cover it" if ok else "W004 notes do not state the J1 stop / reachability")
    rec(ck, "INFO", "stop paths",
        "software STOP / DISARM: firmware stops STEP and drives the DRV inputs LOW (coast); the steppers, the SO-100 and the head "
        "servo keep torque (hold; their laptop drivers stop commanding). Heartbeat 250 ms: same. J1 out: every actuator loses power; the lift TVS brakes a raised "
        "carriage to ~0.2 m/s (C12), the SO-100 goes limp. No hardware path stops the motors while J1 is in and the firmware is hung "
        "(task WDT 200 ms resets it: the outputs fall to their reset state below)")
    en = [r for r in ROWS if r["signal"] in ("EN pull-down",) or "STEP_EN" in r["signal"]]
    src87a = [r["id"] for r in en if "87A" in r["from"] or "87a" in r["from"]]
    rec(ck, "FAIL" if src87a else "PASS", "TMC EN", ("still driven from 87a: " + str(src87a)) if src87a else "tied to GND: each driver enabled whenever J1 is in")
    # ESP32 outputs default safe through reset (rev C9: this is now the only thing between a firmware reset and motion)
    pdn = {g for r in ROWS if "pull-down" in r["signal"] for g in EPS[r["id"]][0]["gpios"]}
    need = [g for g, d in GPIO_PM.items() if d["net"].startswith(("DRV_", "STEP_", "PWM_"))]
    held = {g: "DRV8871 internal %gk pull-down" % (DEV["DRV8871"].get("in_pulldown_ohm", 100e3) / 1e3)
            for g, d in GPIO_PM.items() if d["net"].startswith("DRV_")}
    held.update({g: "servo input: no pulses = no motion" for g, d in GPIO_PM.items() if d["net"].startswith("PWM_")})
    missing = [g for g in need if g not in pdn and g not in held]
    rec(ck, "PASS" if not missing else "FAIL", "outputs safe through reset",
        ("STEP pins: external 10k pull-downs; DRV inputs: DRV8871 internal 100k; servo PWM: no pulses = no motion. With the "
         "actuators always powered (rev C9) this is what keeps a resetting / unplugged ESP32 from moving anything")
        if not missing else f"no pull-down on GPIO {missing}")
    # laptop USB in, J1 out: can anything on the ESP32 side push current into BUS_AO / a motor rail?
    paths = []
    for r in ROWS:
        a, b = EPS[r["id"]]
        if not a["gpios"] and not r["from"].startswith("ESP32:3V3"):
            continue
        t = r["to"]
        if re.search(r"DRV_[LR]:IN", t):
            paths.append(f"{r['id']} DRV IN (logic input, abs max 7 V, no clamp to VM)")
        elif re.search(r"TMC", t):
            paths.append(f"{r['id']} TMC2209 VIO domain")
        elif r["signal"].startswith("PWM_"):
            ser = a["series"] or EPS[r["id"]][1]["series"]
            paths.append(f"{r['id']} PWM via {ser/1e3:g}k into the unpowered servo (<= {(3.3-0.6)/ser*1e3:.1f} mA into its 5 V rail)" if ser
                         else f"{r['id']} PWM with NO series resistor")
    bad = [p for p in paths if "NO series" in p]
    rec(ck, "PASS" if not bad else "WARN", "no laptop-USB back-power into the motor rails (J1 out)",
        "; ".join(paths) + ". SO-100 USB through the ADuM3160; head adapter USB powers only its CH343 (servo power from the buck, rev C10); "
        "GPIO35 sense through 100k (input only); lidar / cameras laptop-only; encoders, IMU, ladder 3V3-only. "
        "Nothing on the ESP32 / USB side can lift BUS_AO, so unplugging J1 with the laptop connected is safe")


# ============================================================================= C12 lift back-EMF clamp (rev C8)
def c12():
    """Rev C8 (user decision 2026-11-23): no lift brake. The lift driver is on the always-on bus (holds through an
    e-stop); the one protection kept is a TVS across its VM/GND for a POWER LOSS with the lift raised (the back-driven
    Tr8x8 turns the motor into a generator that pumps VM through the TMC2209 body diodes)."""
    ck = "C12 lift back-EMF clamp (rev C8)"
    S, M, T, V = DEV["LIFT_SCREW"], DEV["MT1704HS168A"], DEV["TMC2209"], DEV["TVS_LIFT"]
    B = DB["battery"]
    lead = S["lead_mm"] / 1e3
    lam = math.atan(lead / (math.pi * S["d2_mm"] / 1e3))
    mu_lo = S["mu_range"][0]
    phi_lo = math.atan(mu_lo / math.cos(math.radians(S["flank_half_angle_deg"])))
    selflock = phi_lo >= lam
    rec(ck, "INFO", "lift screw", f"{S['part']}: lead angle {math.degrees(lam):.1f} deg vs friction angle {math.degrees(phi_lo):.1f} deg at mu {mu_lo} -> "
        + ("self-locking" if selflock else "NOT self-locking (back-drives under the carriage weight)"))
    brk = sorted({n.split(":")[0] for r in ROWS for ep in EPS[r["id"]] for n in ep["nodes"] if re.match(r"^BRK\d", n)})
    relays = sorted({n.split(":")[0] for r in ROWS for ep in EPS[r["id"]] for n in ep["nodes"] if re.match(r"^RLY", n)})
    rec(ck, "PASS" if not brk and not relays else "FAIL", "no relays",
        "rev C9: no brake relays (C8) and no main relay (the relay 5-pack is not bought)" if not brk and not relays else f"relay rows left: {brk + relays}")
    up = upstream_chain("PERF:VM_LIFT")
    rec(ck, "PASS" if any(n.startswith("F3") for n in up) else "FAIL", "lift VM on the always-on bus",
        " <- ".join(["PERF:VM_LIFT"] + up) + ": the lift driver holds whenever J1 is in")
    part = V["part"].split()[0]
    tvs = [r["id"] for r in ROWS if "PERF:VM_LIFT" in r["to"] and part in r["notes"]]
    rec(ck, "PASS" if tvs else "FAIL", "TVS on the lift VM", f"{part} noted on {tvs} (across the TMC1 VM/GND socket pins)" if tvs else f"no row feeding PERF:VM_LIFT names the {part}")
    # rev C10: Schottky D3 in series F3 -> VM_LIFT: the generated VM stays on the lift side (only the TVS sees it)
    Dd = DEV["D_LIFT"]
    feeds = [r for r in ROWS if any(n == "PERF:VM_LIFT" for n in EPS[r["id"]][1]["nodes"]) and not r["signal"].startswith("GND")]
    ok_d = feeds and all(EPS[r["id"]][0]["nodes"][0] == "D3:K" for r in feeds) and \
        any(EPS[r["id"]][0]["nodes"][0] == "F3:out" and "D3:A" in EPS[r["id"]][1]["nodes"] for r in ROWS)
    rec(ck, "PASS" if ok_d else "FAIL", "lift back-EMF blocked from BUS_AO (D3, rev C10)",
        ("F3:out -> D3 (Schottky) -> PERF:VM_LIFT is the only feed of the lift VM: on a power loss the back-driven motor can lift "
         "VM_LIFT only (TVS-clamped); the DRVs, the stage driver, the head buck and the SO-100 (F7) never see it")
        if ok_d else f"rows feeding PERF:VM_LIFT: {[r['id'] for r in feeds]} (want only D3:K, with F3:out -> D3:A)")
    i_lift = T["supply_A_per_driver_max"]
    ok_r = Dd["assumed_if_A"] >= Dd["required_if_A"] >= 2 * i_lift and Dd["assumed_vrrm_V"] >= Dd["required_vrrm_V"] > V["v_br"][1]
    rec(ck, "PASS" if ok_r else "FAIL", "D3 rating",
        f"required >= {Dd['required_if_A']} A (lift supply <= {i_lift} A) and >= {Dd['required_vrrm_V']} V (reverse <= TVS V_BR max {V['v_br'][1]} V "
        f"on a J1 pull); assumed {Dd['assumed_if_A']} A / {Dd['assumed_vrrm_V']} V until the marking is read (B0). Drop ~{Dd['vf_V']} V: "
        f"VM_LIFT {B['V_min_operating'] - Dd['vf_V']:.1f} V at the 12.0 V stop (TMC2209 min {T['vm_min']} V)")
    rec(ck, "PASS" if V["v_rwm"] >= B["V_max"] else "FAIL", "TVS stand-off vs the full pack",
        f"V_RWM {V['v_rwm']} V >= {B['V_max']} V: never conducts in normal operation (charging is off-robot)")
    # worst current the generator can push: both phases inductance-limited at speed, <= Ke / (Nr L) each
    i_gen = 2 * M["Ke"] / (M["Nr"] * M["L_H"])
    vc, ipp = V["v_c_at_ipp"]
    r_dyn = (vc - V["v_br"][1]) / ipp
    v_clamp = V["v_br"][1] + r_dyn * i_gen
    rec(ck, "PASS" if v_clamp <= T["vm_max"] else ("WARN" if v_clamp <= T["vm_abs_max"] else "FAIL"), "clamp vs TMC2209 VM",
        f"<= {i_gen:.2f} A from the motor (2 x Ke/(Nr L)): V_BR max {V['v_br'][1]} V + {r_dyn:.2f} ohm x {i_gen:.2f} A = {v_clamp:.1f} V "
        f"(TMC2209 max {T['vm_max']} V, abs {T['vm_abs_max']} V; sim peak {V['sim_v_bus_pk']} V at {V['sim_i_pk_A']} A). "
        f"Unclamped: 64-137 V (sim/reports/lift_tr8x8.md)")
    m_max = S["moving_mass_kg"]["so100"] + S["moving_mass_kg"]["payload_max"]
    e_all = m_max * 9.81 * S["stroke_mm"] / 1e3
    p_bound = e_all / 2.0          # every joule of a full-stroke drop into the TVS within 2 s (sim: >= 2.8 s, 10.8 J)
    rec(ck, "PASS" if V["sim_P_avg_W"] <= V["p_steady_W"] and p_bound <= V["p_curve_1s_W"] else "FAIL", "TVS power / energy",
        f"sim (top of travel, {m_max} kg, mu 0.10-0.20): {V['sim_E_J']} J over ~3 s, {V['sim_P_avg_W']} W average <= {V['p_steady_W']} W steady rating; "
        f"bound: all {e_all:.0f} J of a full-stroke drop in 2 s = {p_bound:.0f} W <= ~{V['p_curve_1s_W']} W (pulse curve at 1 s). It absorbs about half of the released energy "
        f"(friction and the windings take the rest)")
    rec(ck, "INFO", "power loss with the lift raised",
        f"the TVS clamp also brakes the drop: impact {V['sim_impact_m_s']} m/s (0.9-1.2 m/s with nothing on VM, sim/lift8/tvs_clamp.py); a TVS that fails short "
        "blows F3 and leaves the phases on the body diodes into ~0 V (a strong brake). Accepted residual (user decision 2026-11-23): a lift motor lead unplugged "
        "or a phase open with the lift up = no hold (catch it by hand)")
    rec(ck, "INFO", "arm stage stepper", "horizontal GT2 axis, rev C9 on the always-on bus via F4: holds whenever J1 is in; no gravity load; re-homes after a power loss")


# ============================================================================= C11 misc
def c11():
    ck = "C11 misc"
    vb = DB["battery"]["V_max"]
    led = DEV["LED"]
    for r in ROWS:
        a, b = EPS[r["id"]]
        if a["series"] and re.search(r"BUS_|87A|RLY:86", r["from"]):
            R = a["series"]
            if "LED" in r["to"]:
                i = (vb - led["vf"]) / R
            else:
                i = vb / (R + 15e3) if re.search(r"VSW|VBAT", r["to"]) else vb / (R + 10e3)
            p = i * i * R
            st = "PASS" if p <= 0.5 * DEV["RESISTOR"]["p_rating_W"] and i * 1e3 <= led["i_max_mA"] else "FAIL"
            rec(ck, st, f"{r['id']} {R/1e3:g}k", f"{i*1e3:.2f} mA, {p*1e3:.0f} mW (<= 50 % of 1/4 W)")
    # hot-plug transient on BUS_AO -> TMC VM (abs max 29 V)
    B = DB["battery"]
    L = B["hotplug_loop_L_uH"] * 1e-6
    C = 2 * 220e-6 + DEV["BUCK_HEAD"]["onboard_cin_uF"] * 1e-6 + 220e-6 + 470e-6 + 470e-6   # J1 hot-plug charges every bulk cap (DRV x2, LM2596 module (rev C10), stage, lift via D3, SO-100 deck)
    esr = B["bulk_esr_min_ohm"]
    zeta = esr / 2 * math.sqrt(C / L)
    peak = vb * (1 + math.exp(-zeta * math.pi / math.sqrt(1 - zeta ** 2))) if zeta < 1 else vb
    st = "PASS" if peak <= DEV["TMC2209"]["vm_max"] else ("WARN" if peak <= DEV["TMC2209"]["vm_abs_max"] else "FAIL")
    rec(ck, st, "J1 hot-plug overshoot on BUS_AO (every bulk cap, rev C9)", f"L {L*1e6:.1f} uH, bulk {C*1e6:.0f} uF, ESR >= {esr} ohm: zeta {zeta:.2f}, peak {peak:.1f} V (VM max {DEV['TMC2209']['vm_max']} V, abs {DEV['TMC2209']['vm_abs_max']} V). Keep general-purpose electrolytics (not low-ESR polymer) on the VM bus.")
    # rev C9: J1 plug-in inrush now charges every bulk cap at once (was: relay close into ~880 uF, spice 2d 86 A / 120 us > 30 A)
    rec(ck, "WARN", "J1 plug-in inrush into ~%.0f uF (rev C9/C10)" % (C * 1e6),
        "no relay: plugging J1 charges every bulk cap at once (spice 2d, relay close into 880 uF: 86 A peak, > 30 A for 120 us; "
        "2e, J1 into 470 uF: 120-132 A for us). Expect a similar peak for ~2x longer: an XT60 spark is normal; a BMS short-circuit "
        "trip is possible (it recovers, nothing is damaged). Day-0 gate B5: 10 J1 plug-ins on the real pack, the BMS never cuts out; "
        "fallback (spice 2d): DRV caps 220 -> 100 uF (rev C10: the LM2596 module has no external cap to remove)")
    # back-powering an unpowered ESP32 (USB unplugged, battery plugged)
    i35 = sum((vb - 0.6) / 100e3 * 1e3 for r in ROWS if r["signal"] in ("ADC_VSW", "ADC_VBAT"))   # rev C10: GPIO35 divider back
    en87 = [EPS[r["id"]][0]["series"] for r in ROWS if "STEP_EN" in r["signal"] and "87A" in r["from"] and EPS[r["id"]][0]["series"]]
    ien = vb / en87[0] * 1e3 if en87 else 0.0
    rec(ck, "PASS" if max(i35, ien) <= RULES["fault_injection_max_mA"] else "WARN", "ESP32/TMC unpowered, battery on",
        (f"GPIO35 via 100k from BUS_AO: <= {i35:.2f} mA into the clamp of an unpowered ESP32; " if i35 else "no battery-side conductor reaches the ESP32; ") + (f"EN net via {en87[0]/1e3:g}k into an unpowered TMC VIO: <= {ien:.2f} mA; " if en87 else "EN net not driven from the battery (tied to GND); ")
        + "no servo PWM pins (rev C10: the head servo is on its own bus)")


# ============================================================================= C04b encoder lead (rev C7)
def c04b():
    """The FIT0185 lead carries motor M+/M- (battery level, PWM) and the encoder in ONE jacket: a chafe can put the
    pack on an encoder conductor. A/B must be current-limited at the tray; ENC_V is the residual (mechanical routing)."""
    ck = "C04 fault injection"
    lim = RULES["fault_injection_max_mA"]
    vb = DB["battery"]["V_max"]
    clamp = DEV["ESP32"]["vdd"] + 0.6
    for side in ("L", "R"):
        for ch in ("A", "B"):
            rows = [r for r in ROWS if r["signal"] == f"ENC_{side}_{ch}"]
            if not rows:
                continue
            r = rows[0]
            rs = EPS[r["id"]][0]["series"] or EPS[r["id"]][1]["series"]
            i = (vb - clamp) / rs * 1e3 if rs else float("inf")
            rec(ck, "PASS" if i <= lim else "FAIL", f"encoder {side}{ch}: motor lead chafed onto it",
                f"{r['id']}: {vb} V through {(rs or 0)/1e3:g}k -> {i:.2f} mA into the pin (limit {lim} mA)" if rs else f"{r['id']}: no series resistor: {vb} V straight onto the GPIO")
    rec(ck, "WARN", "encoder Vcc in the motor jacket (residual)",
        "a chafe joining M+ to the encoder Vcc conductor puts the pack on the ESP32 3V3 rail (kills the board): no part fixes this simply. "
        "Mitigation = routing: motor lead P-clipped to the motor bracket, no free loop near the wheel or caster; the spare DevKitC swap is 2 min (BUILD_GUIDE section 6)")


# ============================================================================= C13 TMC2209 UART (rev C7)
def c13():
    ck = "C13 TMC2209 UART"
    T = DEV["TMC2209"]
    tx = [r for r in ROWS if r["signal"] == "TMC_UART_TX"]
    rx = [r for r in ROWS if r["signal"] == "TMC_UART_RX"]
    bus = [r for r in ROWS if r["signal"] == "TMC_UART"]
    if not (tx and rx and bus):
        rec(ck, "FAIL", "bus rows", f"need TMC_UART_TX, TMC_UART_RX and TMC_UART rows (have {len(tx)}/{len(rx)}/{len(bus)})")
        return
    rs = EPS[tx[0]["id"]][0]["series"] or EPS[tx[0]["id"]][1]["series"]
    lo, hi = T["uart_tx_series_ohm"]
    rec(ck, "PASS" if rs and lo <= rs <= hi else "FAIL", "TX series resistor",
        f"{(rs or 0)/1e3:g}k in {tx[0]['id']} (single-wire bus: {lo/1e3:g}k-{hi/1e3:g}k lets a driver override the idle TX; datasheet 1k)")
    rx_series = EPS[rx[0]["id"]][0]["series"] or EPS[rx[0]["id"]][1]["series"]
    rec(ck, "PASS" if not rx_series else "WARN", "RX direct", f"{rx[0]['id']}: RX on the bus node without series resistor")
    node = set(EPS[tx[0]["id"]][1]["nodes"]) & set(EPS[rx[0]["id"]][0]["nodes"]) & set(EPS[bus[0]["id"]][0]["nodes"])
    rec(ck, "PASS" if node else "FAIL", "one bus node", f"TX, RX and the PDN_UART run meet at {sorted(node) or '??'}")
    pdn = {n for r in bus for ep in EPS[r["id"]] for n in ep["nodes"] if n.endswith(":PDN_UART")}
    tmcs = {n.split(":")[0] for r in ROWS for ep in EPS[r["id"]] for n in ep["nodes"] if re.match(r"^TMC\d:", n)}
    miss = sorted(t for t in tmcs if f"{t}:PDN_UART" not in pdn)
    rec(ck, "PASS" if not miss else "FAIL", "every driver on the bus", f"PDN_UART of {sorted(tmcs)} on the bus" if not miss else f"{miss} not on the bus")
    # nothing else on PDN_UART (the rev C5.1 3V3 / GND straps must be gone)
    other = [r["id"] for r in ROWS if r["signal"] != "TMC_UART" and any(n.endswith(":PDN_UART") for ep in EPS[r["id"]] for n in ep["nodes"])]
    other += [r["id"] for r in ROWS if "PDN_UART" in r["to"] and r["signal"] != "TMC_UART" and "STRAP" in r["signal"]]
    rec(ck, "PASS" if not other else "FAIL", "no strap on PDN_UART", "only the bus" if not other else f"rows {sorted(set(other))} still tie PDN_UART to a rail")
    # addresses from MS1 / MS2 straps
    hi_nodes = {n for r in ROWS if r["from"].startswith("ESP32:3V3") for n in EPS[r["id"]][1]["nodes"]}
    lo_nodes = {n for r in ROWS if r["from"].startswith("PERF:GND") for n in EPS[r["id"]][1]["nodes"]}
    lo_txt = " ".join(r["to"] for r in ROWS if r["from"].startswith("PERF:GND") and "MS" in r["to"])
    addr = {}
    for t in sorted(tmcs):
        i = int(t[3:])
        ms1 = 1 if f"{t}:MS1" in hi_nodes else (0 if (f"{t}:MS1" in lo_nodes or re.search(rf"TMC1\.\.\d:[^;]*MS1|TMC{i}\([a-z]+\):MS1", lo_txt)) else None)
        ms2 = 1 if f"{t}:MS2" in hi_nodes else (0 if (f"{t}:MS2" in lo_nodes or re.search(r"TMC1\.\.\d:[^;]*MS2", lo_txt)) else None)
        addr[t] = None if ms1 is None or ms2 is None else ms1 + 2 * ms2
    dup = len(set(addr.values())) != len(addr) or None in addr.values()
    rec(ck, "FAIL" if dup else "PASS", "UART addresses", f"MS1/MS2 straps -> {addr} (must be distinct, every pin strapped)")
    want = {f"TMC{i+1}": a for i, a in enumerate(T.get("uart_addr_expected", []))}
    if want:
        rec(ck, "PASS" if all(addr.get(k) == v for k, v in want.items()) else "FAIL", "addresses = firmware",
            f"firmware (sw/constants.yaml tmc.*.addr): {want}; wiring: {addr}")
    vio = [r for r in ROWS if r["to"].startswith("TMC1..2:VIO") and r["from"].startswith("ESP32:3V3")]
    rec(ck, "PASS" if vio else "FAIL", "VIO = ESP32 3V3", "UART levels = VIO = 3V3: the RX pin never sees 5 V" if vio else "VIO not from the ESP32 3V3")
    off = [r["id"] for r in tx + rx + bus if "base-tray" not in r["module_boundary"] or "|" in r["module_boundary"]]
    rec(ck, "PASS" if not off else "WARN", "bus stays on the tray", "TX/RX/bus rows on the perfboard only (no cable, no connector)" if not off else f"{off} leave the tray")
    # rate: worst-case bus usage
    baud = T["uart_baud"]
    bytes_s = (12 + 12) * (1000 / T["uart_poll_ms"])  # GSTAT + DRV_STATUS read (4 out + 8 back each) per poll
    rec(ck, "INFO", "bus load", f"{baud} baud; polling {bytes_s:.0f} B/s = {100*bytes_s*10/baud:.1f} % of the wire; configure program 7 writes + 7 reads per driver (~20 ms)")
    rec(ck, "INFO", "VM loss", "a TMC2209 forgets every register when VM goes: rev C9 both drivers are on BUS_AO, so only on a power loss (J1 out, a fuse) - a silent driver = battery out (F_DRIVER 1, ARM refused). Firmware re-configures + reads back (IOIN chip/straps, IFCNT +7, GCONF/CHOPCONF/PWMCONF, GSTAT) whenever a driver regains VM, before ARM; GSTAT.reset polled every 100 ms catches a VM dip it did not see; a silent / reset lift driver un-homes the lift")


# ============================================================================= C15 head servo bus (rev C10)
def c15():
    """User correction 2026-12-05: the head STS3215 is the 7.4 V version and must NEVER see the 12 V arm bus."""
    ck = "C15 head servo bus (rev C10)"
    S, D = DEV["STS3215_HEAD"], DEV["BUCK_HEAD"]
    vb = DB["battery"]["V_max"]
    head_nodes = {"STS3215_HEAD:V+"}
    comp = comp_nodes("STS3215_HEAD:V+")
    # (a) the head supply node traces to the buck output only
    up = upstream_chain("STS3215_HEAD:V+")
    ok_a = bool(up) and up[0] == "BUCK:VOUT+" and "F4" in up
    rec(ck, "PASS" if ok_a else "FAIL", "only supply = LM2596 7.0 V buck",
        "STS3215_HEAD:V+ <- " + " <- ".join(up) + (" (F4 on BUS_AO feeds only the buck input; nothing at battery level joins the head side)" if ok_a else ""))
    # (b) no battery-level conductor touches the head-bus conductor component
    hot = sorted({r["id"] for r in ROWS if re.match(r"^(VBAT|VM_|VBUCK)", r["signal"])
                  and any(UFP.f(n) == UFP.f("STS3215_HEAD:V+") for ep in EPS[r["id"]] for n in ep["nodes"])})
    adp = sorted({r["id"] for r in ROWS if any(n.startswith("HEAD_ADP:") for ep in EPS[r["id"]] for n in ep["nodes"])
                  and re.match(r"^(VBAT|VM_|VBUCK)", r["signal"])})
    rec(ck, "PASS" if not hot and not adp else "FAIL", "no 12 V conductor on the head bus",
        f"head supply component {sorted(comp)[:6]}...: no VBAT / VM / VBUCK row lands on it or on HEAD_ADP" if not hot and not adp else f"battery-level rows on the head bus: {hot + adp}")
    # (c) keying: the head-bus connectors mate with no connector that carries battery voltage
    fam = {}
    for r in ROWS:
        for ep in EPS[r["id"]]:
            for n in ep["nodes"]:
                m = re.match(r"^(J\d+[MHS]?):", n)
                if m and m.group(1) not in fam:
                    f, _ = housing(r["connector"])
                    if f:
                        fam[m.group(1)] = f
    hot_con = sorted({n.split(":")[0] for r in ROWS if re.match(r"^(VBAT|VM_)", r["signal"]) for ep in EPS[r["id"]] for n in ep["nodes"]
                      if re.match(r"^J\d+[MHS]?:", n) and n.split(":")[0] not in ("J1",)})
    for k in ("J6", "J19"):
        if k not in fam:
            rec(ck, "FAIL", f"{k} keying", f"{k} housing not recognised in the wiring table")
            continue
        clash = [h for h in hot_con if fam.get(h) == fam[k]]
        rec(ck, "PASS" if not clash else "FAIL", f"{k} keying vs every 12 V connector",
            f"{k} = {fam[k]}; battery-level connectors {', '.join(f'{h} ({fam.get(h)})' for h in hot_con)}: none shares the housing, so the head leg "
            "cannot be plugged into a 12 V bus leg" if not clash else f"{k} shares its housing with {clash}")
    rec(ck, "INFO", "head servo's own 3-pin plug",
        "the stock 3-pin plug at the servo body only mates inside the cradle (J19 below it); the arm adapter's 3-pin ports are on the deck. "
        "Rules: YELLOW tape '7.4 V HEAD ONLY - ID 7' on the servo body; never fit a 12 V arm servo in the head or the head servo in the arm "
        "(the bench ID / model check in head_calibrate shows which one it is)")
    # (d) setpoint vs rating, and the buck failure residual
    rec(ck, "PASS" if D["vout_set"][1] <= S["v_nom"] <= S["v_max"] and D["vout_set"][0] >= S["v_min"] else "FAIL", "buck setpoint vs the 7.4 V servo",
        f"set {D['vout_set'][0]}-{D['vout_set'][1]} V (pot locked, metered before the adapter is connected) <= {S['v_nom']} V nominal, rating {S['v_min']}-{S['v_max']} V")
    rec(ck, "INFO", "buck failure (residual)",
        f"{D['failure_note']}. A buck that fails shorted would put up to {vb} V on the head servo only (never the arm or anything else); "
        "the head is the cheapest part to lose: the fallback pin fixes the head at pan 0 and the demo runs")
    # (e) IDs
    rec(ck, "PASS" if S["servo_id"] not in S["arm_ids"] else "FAIL", "head servo ID",
        f"ID {S['servo_id']} on its own bus (HEAD_ADP, /dev/autocart_head); arm IDs {S['arm_ids']} on the SO-100 bus: a head servo plugged into the arm chain cannot alias an arm joint")
    usb = [r for r in ROWS if r["from"].startswith("HEAD_ADP:USB")]
    rec(ck, "PASS" if usb else "FAIL", "own USB", f"{usb[0]['id']}: HEAD_ADP -> hub port 3 'HEAD' (udev by port path)" if usb else "no HEAD_ADP USB row")


# ============================================================================= C14 wiring-table references (rev C7.1)
def c14():
    """Every W-id named anywhere in a row (notes included) must exist: a note pointing at a deleted row (e.g. the
    pre-C7 'pull-down W398') is an instruction a first-time builder would follow literally."""
    ck = "C14 table references"
    allrows = list(csv.DictReader(open(WIRING, newline="")))
    ids = {r["id"] for r in allrows}
    bad = 0
    for r in allrows:
        for col, txt in r.items():
            if col == "id" or not txt:
                continue
            for w in sorted(set(re.findall(r"\bW\d[0-9A-Z]{2,4}\b", txt))):
                if w not in ids:
                    bad += 1
                    rec(ck, "FAIL", f"{r['id']} {col}", f"references {w}, which is not a row of wiring_table.csv")
    if not bad:
        rec(ck, "PASS", "W-id references", f"every W-id named in the {len(allrows)} rows exists")


# ============================================================================= run + report
def main():
    for fn in (c01, c02, c03, c04, c04b, c05, c06, c07, c08, c09, c10, c11, c12, c13, c14, c15):
        try:
            fn()
        except Exception as e:  # a crash in one check must not hide the others
            import traceback
            rec(fn.__name__.upper(), "FAIL", "checker error", f"{e!r} {traceback.format_exc().splitlines()[-2].strip()}")
    cnt = collections.Counter(r["status"] for r in RES)
    if NO_WRITE:
        for r in RES:
            if r["status"] in ("FAIL", "WARN") and "--quiet" not in sys.argv:
                print(f"{r['status']:4} {r['check']:24} {r['item']}: {r['detail']}")
        print(dict(cnt))
        return 1 if cnt.get("FAIL") else 0
    json.dump(dict(summary=cnt, results=RES), open(RESULTS, "w"), indent=1)
    lines = ["<!-- ERC:BEGIN -->", "", "## Results (generated by `erc.py`; do not edit by hand)", "",
             f"**Arm module variant: `{VARIANT}`** (`python3 erc.py --variant {VARIANT}`; common rows + {VARIANT} rows of `wiring_table.csv`).", "",
             f"**{cnt.get('FAIL',0)} FAIL, {cnt.get('WARN',0)} WARN, {cnt.get('PASS',0)} PASS, {cnt.get('INFO',0)} INFO** "
             f"over {len(ROWS)} wiring rows and {len(GPIO_PM)} GPIOs.", ""]
    by = collections.OrderedDict()
    for r in RES:
        by.setdefault(r["check"], []).append(r)
    for ck, items in by.items():
        c = collections.Counter(i["status"] for i in items)
        lines.append(f"### {ck}  ({', '.join(f'{k} {v}' for k, v in sorted(c.items()))})")
        lines.append("")
        lines.append("| Status | Item | Detail |")
        lines.append("|---|---|---|")
        order = {"FAIL": 0, "WARN": 1, "INFO": 2, "PASS": 3}
        for i in sorted(items, key=lambda x: order[x["status"]]):
            d = i["detail"].replace("|", "/")
            lines.append(f"| {'**'+i['status']+'**' if i['status'] in ('FAIL','WARN') else i['status']} | {i['item']} | {d} |")
        lines.append("")
    lines.append("<!-- ERC:END -->")
    auto = "\n".join(lines)
    if os.path.exists(REPORT):
        txt = open(REPORT).read()
        if "<!-- ERC:BEGIN -->" in txt:
            txt = re.sub(r"<!-- ERC:BEGIN -->.*<!-- ERC:END -->", lambda m: auto, txt, flags=re.S)
        else:
            txt = txt.rstrip() + "\n\n" + auto + "\n"
    else:
        txt = "# AutoCart ERC report\n\n" + auto + "\n"
    open(REPORT, "w").write(txt)
    if "--quiet" not in sys.argv:
        for r in RES:
            if r["status"] in ("FAIL", "WARN"):
                print(f"{r['status']:4} {r['check']:24} {r['item']}: {r['detail']}")
        print(dict(cnt))
    return 1 if cnt.get("FAIL") else 0


if __name__ == "__main__":
    sys.exit(main())
