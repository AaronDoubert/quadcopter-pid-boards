"""Schematic-drawing engine for PID_Board_Mini (KiCad 10 s-expressions).

Derived from revisions/02_smt_digipot/scripts/gen_smt.py. Inside a block parts are joined by wires;
labels only join blocks and sheets. Every intended connection is recorded with expect(), so the
netlist KiCad extracts from the drawing can be checked against the intent.
"""
import json, math, os, re, uuid

SYMDIR = os.environ.get("KICAD_SYMBOLS", "/usr/share/kicad/symbols")
PROJECT = "PID_Board_Mini"
DATE = "2026-12-25"
PROJ_DIR = None          # set by gen_schematic.py
POWER = {"+5V", "+5VA", "+3V3", "GND"}
GLOBAL = set()           # nets shared between sheets
LCSC = {}                # (value, footprint key) or value -> LCSC number
FP = {}
def lcsc(value, fp):
    return LCSC.get((value.replace(" DNP", ""), fp)) or LCSC.get(value)

NS = uuid.UUID("6f1d1f0e-0f3b-4a55-9f0e-7d6b0c3a2e10")
_n = [0]
def U(key=None):
    """Repeatable UUIDs: symbols are keyed by reference + unit, so the board keeps matching after a regenerate."""
    if key is None:
        _n[0] += 1
        key = f"item{_n[0]}"
    return str(uuid.uuid5(NS, key))

def fmt(v):
    v = round(v, 2)
    return str(int(v)) if v == int(v) else str(v)

def block_at(s, i):
    d = 0
    for k in range(i, len(s)):
        if s[k] == "(":
            d += 1
        elif s[k] == ")":
            d -= 1
            if d == 0:
                return s[i:k + 1]

# ---------------------------------------------------------------- library
def parse_pins(blk):
    pins = {}
    for m in re.finditer(r'\(symbol "[^"]*?_(\d+)_(\d+)"', blk):
        unit, style = int(m.group(1)), int(m.group(2))
        if style not in (0, 1):
            continue
        sub = block_at(blk, m.start())
        for p in re.finditer(r'\(pin \w+ \w+\s*\(at ([-\d.]+) ([-\d.]+) (\d+)\).*?\(number "([^"]*)"', sub, re.S):
            pins.setdefault(unit, []).append((p.group(4), float(p.group(1)), float(p.group(2)), int(p.group(3))))
    return pins

_lib = {}
def lib(libname, name):
    """Symbol block (derived symbols are flattened onto their base) and its pins."""
    key = f"{libname}:{name}"
    if key in _lib:
        return _lib[key]
    s = open(os.path.join(SYMDIR, libname + ".kicad_sym"), encoding="utf-8").read()
    def raw(n):
        i = s.find(f'\n\t(symbol "{n}"')
        assert i >= 0, f"{libname}:{n}"
        return block_at(s, i + 2)
    blk = raw(name)
    props = {}
    while True:
        m = re.search(r'\(extends "([^"]+)"\)', blk)
        if not m:
            break
        for p in re.finditer(r'\(property "([^"]+)"', blk):
            props.setdefault(p.group(1), block_at(blk, p.start()))
        blk = raw(m.group(1)); base = m.group(1)
        blk = blk.replace(f'(symbol "{base}"', f'(symbol "{name}"', 1).replace(f'(symbol "{base}_', f'(symbol "{name}_')
    for k, new in props.items():
        i = blk.find(f'(property "{k}"')
        if i >= 0:
            blk = blk.replace(block_at(blk, i), new, 1)
    blk = blk.replace(f'(symbol "{name}"', f'(symbol "{key}"', 1)
    _lib[key] = (blk, parse_pins(blk))
    return _lib[key]

# ---------------------------------------------------------------- sheet
class Sheet:
    def __init__(self, fname, title, inst_path, pwr_prefix):
        self.fname, self.title, self.inst_path = fname, title, inst_path
        self.pwr_prefix, self.pwr_n = pwr_prefix, 0
        self.libs, self.items = {}, []
        self.nets = {}

    # --- connectivity bookkeeping
    def expect(self, net, *nodes):
        self.nets.setdefault(net, set()).update(nodes)

    # --- primitives
    def place(self, libname, name, ref, value, fp, x, y, rot=0, unit=1, dnp=False, extra=None,
              ref_xy=None, val_xy=None, hide_val=False, hide_ref=False, just=None):
        key = f"{libname}:{name}"
        blk, pins = lib(libname, name)
        self.libs[key] = blk
        r = math.radians(rot)
        tips = {}
        for u in (0, unit):
            for num, px, py, ang in pins.get(u, []):
                rx = px * math.cos(r) - py * math.sin(r)
                ry = px * math.sin(r) + py * math.cos(r)
                tips[num] = (round(x + rx, 2), round(y - ry, 2), (ang + rot + 180) % 360)  # (x, y, outward dir)
        is_pwr = ref.startswith("#")
        rx_, ry_ = ref_xy if ref_xy else (x, y - 2.54)
        vx_, vy_ = val_xy if val_xy else (x, y + 2.54)
        ang = rot if rot in (90, 270) else 0  # field angles are relative to the symbol; keep text horizontal

        def prop(pname, val, px, py, hide):
            h = "\n\t\t\t(hide yes)" if hide else ""
            j = f"\n\t\t\t\t(justify {just})" if just and pname in ("Reference", "Value") else ""
            return (f'\t\t(property "{pname}" "{val}"\n\t\t\t(at {fmt(px)} {fmt(py)} {ang}){h}\n'
                    f'\t\t\t(effects\n\t\t\t\t(font\n\t\t\t\t\t(size 1.27 1.27)\n\t\t\t\t){j}\n\t\t\t)\n\t\t)\n')
        s = (f'\t(symbol\n\t\t(lib_id "{key}")\n\t\t(at {fmt(x)} {fmt(y)} {rot})\n\t\t(unit {unit})\n'
             f'\t\t(exclude_from_sim no)\n\t\t(in_bom {"no" if is_pwr else "yes"})\n\t\t(on_board {"no" if is_pwr else "yes"})\n'
             f'\t\t(dnp {"yes" if dnp else "no"})\n\t\t(uuid "{U(f'{ref}/{unit}')}")\n')
        s += prop("Reference", ref, rx_, ry_, is_pwr or hide_ref)
        s += prop("Value", value, vx_, vy_, hide_val)
        s += prop("Footprint", fp, x, y, True)
        s += prop("Datasheet", "", x, y, True)
        extra = dict(extra or {})
        code = None if is_pwr else lcsc(value, fp)
        if code:
            extra.setdefault("LCSC", code)
        for k, v in extra.items():
            s += prop(k, v, x, y, True)
        for num in tips:
            s += f'\t\t(pin "{num}"\n\t\t\t(uuid "{U()}")\n\t\t)\n'
        s += (f'\t\t(instances\n\t\t\t(project "{PROJECT}"\n\t\t\t\t(path "{self.inst_path}"\n'
              f'\t\t\t\t\t(reference "{ref}")\n\t\t\t\t\t(unit {unit})\n\t\t\t\t)\n\t\t\t)\n\t\t)\n\t)\n')
        self.items.append(s)
        return {k: v for k, v in tips.items()}

    def wire(self, *pts):
        for (a, b), (c, d) in zip(pts, pts[1:]):
            if (a, b) == (c, d):
                continue
            self.items.append(f'\t(wire\n\t\t(pts (xy {fmt(a)} {fmt(b)}) (xy {fmt(c)} {fmt(d)}))\n'
                              f'\t\t(stroke\n\t\t\t(width 0)\n\t\t\t(type default)\n\t\t)\n\t\t(uuid "{U()}")\n\t)\n')

    def junc(self, x, y):
        self.items.append(f'\t(junction\n\t\t(at {fmt(x)} {fmt(y)})\n\t\t(diameter 0)\n\t\t(color 0 0 0 0)\n\t\t(uuid "{U()}")\n\t)\n')

    def nc(self, x, y):
        self.items.append(f'\t(no_connect\n\t\t(at {fmt(x)} {fmt(y)})\n\t\t(uuid "{U()}")\n\t)\n')

    def label(self, net, x, y, out):
        """Label at (x, y) whose text runs in direction `out` (0 right, 90 up, 180 left, 270 down)."""
        just = "left" if out in (0, 90) else "right"
        if net in GLOBAL:
            self.items.append(f'\t(global_label "{net}"\n\t\t(shape passive)\n\t\t(at {fmt(x)} {fmt(y)} {out})\n'
                              f'\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n\t\t\t(justify {just})\n\t\t)\n'
                              f'\t\t(uuid "{U()}")\n\t)\n')
        else:
            self.items.append(f'\t(label "{net}"\n\t\t(at {fmt(x)} {fmt(y)} {out})\n'
                              f'\t\t(effects\n\t\t\t(font\n\t\t\t\t(size 1.27 1.27)\n\t\t\t)\n\t\t\t(justify {just} bottom)\n\t\t)\n'
                              f'\t\t(uuid "{U()}")\n\t)\n')

    def pwr(self, net, x, y, rot=0):
        """Power symbol whose pin sits at (x, y). rot 0: +5V points up, GND hangs down."""
        self.pwr_n += 1
        ref = f"#PWR{self.pwr_prefix}{self.pwr_n:03d}"
        if rot == 0:
            vxy = (x, y - 3.81) if net != "GND" else (x, y + 3.81)
        elif rot == 180:
            vxy = (x, y + 3.81) if net != "GND" else (x, y - 3.81)
        else:
            sgn = -1 if rot == 90 else 1
            vxy = (x + sgn * 5.08 * (1 if net != "GND" else -1), y)
        self.place("power", net, ref, net, "", x, y, rot, val_xy=vxy, hide_val=(net == "GND" and rot in (90, 270)))

    def flag(self, x, y, rot=0):
        self.pwr_n += 1
        self.place("power", "PWR_FLAG", f"#FLG{self.pwr_prefix}{self.pwr_n:03d}", "PWR_FLAG", "", x, y, rot,
                   val_xy=(x, y - 3.81 if rot == 0 else y + 3.81))

    def text(self, txt, x, y, size=2.0, bold=True):
        txt = txt.replace('"', '\\"')
        b = "\n\t\t\t\t(bold yes)" if bold else ""
        self.items.append(f'\t(text "{txt}"\n\t\t(exclude_from_sim no)\n\t\t(at {fmt(x)} {fmt(y)} 0)\n'
                          f'\t\t(effects\n\t\t\t(font\n\t\t\t\t(size {size} {size}){b}\n\t\t\t)\n\t\t\t(justify left bottom)\n\t\t)\n'
                          f'\t\t(uuid "{U()}")\n\t)\n')

    def rect(self, x1, y1, x2, y2):
        self.items.append(f'\t(rectangle\n\t\t(start {fmt(x1)} {fmt(y1)})\n\t\t(end {fmt(x2)} {fmt(y2)})\n'
                          f'\t\t(stroke\n\t\t\t(width 0)\n\t\t\t(type dash)\n\t\t)\n\t\t(fill\n\t\t\t(type none)\n\t\t)\n'
                          f'\t\t(uuid "{U()}")\n\t)\n')

    # --- composite helpers
    def pin_net(self, tips, ref, num, net, stub=2.54):
        """Stub from a pin in its outward direction, then a label or power symbol."""
        x, y, out = tips[num]
        dx, dy = {0: (stub, 0), 180: (-stub, 0), 90: (0, -stub), 270: (0, stub)}[out]
        ex, ey = x + dx, y + dy
        if stub:
            self.wire((x, y), (ex, ey))
        if net is None:
            self.nc(x, y)
            return
        if net in POWER:
            rot = {("V", 90): 0, ("V", 270): 180, ("V", 180): 90, ("V", 0): 270,
                   ("GND", 270): 0, ("GND", 90): 180, ("GND", 180): 270, ("GND", 0): 90}[("GND" if net == "GND" else "V", out)]
            self.pwr(net, ex, ey, rot)
        else:
            self.label(net, ex, ey, out)
        self.expect(net, f"{ref}.{num}")

    def two(self, kind, ref, val, fp, x, y, horizontal=True, dnp=False, flip=False, extra=None):
        """2-pin part. Returns (left_or_top_pin_tip, right_or_bottom_pin_tip, (left_num, right_num))."""
        if kind in ("D", "DS"):
            # Device:D rot 0 = K left, A right. flip=True puts the anode on the left.
            rot = 180 if flip else 0
            t = self.place("Device", "D" if kind == "D" else "D_Schottky", ref, val, fp, x, y, rot,
                           ref_xy=(x, y - 2.54), val_xy=(x, y + 2.54), extra=extra)
            nums = ("2", "1") if flip else ("1", "2")
        else:
            libname, name = ("Device", "C_Polarized") if kind == "CP" else ("Device", "C" if kind == "C" else "R")
            if horizontal:
                d = 2.54 if name == "R" else 3.81
                t = self.place(libname, name, ref, val, fp, x, y, 90, dnp=dnp, ref_xy=(x, y - d), val_xy=(x, y + d), extra=extra)
            else:
                t = self.place(libname, name, ref, val, fp, x, y, 0, dnp=dnp, ref_xy=(x + 2.54, y - 1.27), val_xy=(x + 2.54, y + 1.27),
                               extra=extra, just="left")
            nums = ("1", "2")
        return t[nums[0]][:2], t[nums[1]][:2], nums

    def pot(self, ref, val, note, x, y):
        """Trimpot as a rheostat on row y: pin 1 left, wiper (2) looped over to pin 3 on the right."""
        t = self.place("Device", "R_Potentiometer_Trim", ref, val, FP["RV"], x, y, 90, extra={"Function": note},
                       ref_xy=(x, y + 3.175), val_xy=(x, y + 5.715))
        l, w, r = t["1"][:2], t["2"][:2], t["3"][:2]
        self.wire(w, (r[0], w[1]), r)
        self.junc(*r)
        return l, r, (f"{ref}.1", f"{ref}.3"), [f"{ref}.2"], []

    def dual_diode(self, ref, unit, x, y, forward):
        """Half of a BAV99S (two diodes in series) on row y. forward=True conducts left -> right."""
        a, k, mid = {1: ("1", "2", "6"), 2: ("4", "5", "3")}[unit]
        t = self.place("Diode", "BAV99S", ref, "BAV99S", FP["SOT363"], x, y, 0 if forward else 180, unit,
                       ref_xy=(x, y - 2.54 if forward else y + 2.54), hide_val=True)
        self.nc(*t[mid][:2])
        nums = (a, k) if forward else (k, a)
        return t[nums[0]][:2], t[nums[1]][:2], (f"{ref}.{nums[0]}", f"{ref}.{nums[1]}"), [], []

    def element(self, e, x, y):
        kind = e[0]
        if kind == "RV":
            _, ref, val, note = e
            return self.pot(ref, val, note, x, y)
        if kind == "DD":
            _, ref, unit, forward = e
            return self.dual_diode(ref, unit, x, y, forward)
        _, ref, val, fp = e[:4]
        opts = e[4] if len(e) > 4 else {}
        l, r, n = self.two(kind, ref, val, fp, x, y, dnp=opts.get("dnp", False), flip=opts.get("flip", False))
        return l, r, (f"{ref}.{n[0]}", f"{ref}.{n[1]}"), [], []

    def chain(self, elems, x_left, x_right, y, left_net, right_net):
        """Series elements between two x's on row y; ends wired to x_left / x_right."""
        if not elems:
            self.wire((x_left, y), (x_right, y))
            return
        n = len(elems)
        span = x_right - x_left
        step = span / n
        prev = (x_left, y)
        prev_net = left_net
        for i, e in enumerate(elems):
            cx = round((x_left + step * (i + 0.5)) / 1.27) * 1.27
            l, r, (ln, rn), extra_nodes, left_extra = self.element(e, cx, y)
            self.wire(prev, l)
            self.expect(prev_net, ln, *left_extra)
            nxt = right_net if i == n - 1 else f"~{rn}"
            self.expect(nxt, rn, *extra_nodes)
            prev, prev_net = r, nxt
        self.wire(prev, (x_right, y))

    def chain_left_of(self, elems, x_end, y, src_net):
        """Input row ending at x_end (right side), elements right-aligned, label at the left end."""
        x = x_end - 2.54
        placed = []
        for e in reversed(elems):
            cx = x - 3.81
            placed.append((e, cx))
            x = cx - 3.81 - 2.54
        placed.reverse()
        prev = None
        prev_net = src_net
        first_left = None
        for i, (e, cx) in enumerate(placed):
            l, r, (ln, rn), extra_nodes, left_extra = self.element(e, cx, y)
            if prev is None:
                first_left = l
            else:
                self.wire(prev, l)
            self.expect(prev_net, ln, *left_extra)
            prev_net = f"~{rn}"
            self.expect(prev_net, rn, *extra_nodes)
            prev = r
        self.wire(prev, (x_end, y))
        lx = first_left[0] - 2.54
        self.wire(first_left, (lx, y))
        self.label(src_net, lx, y, 180) if src_net not in POWER else None
        return prev_net  # anon net at the right end

    def write(self, file_uuid, paper="A3", extra_tail=""):
        libs = "".join("\t\t" + v.replace("\n", "\n\t") + "\n" for k, v in sorted(self.libs.items()))
        out = (f'(kicad_sch\n\t(version 20260306)\n\t(generator "eeschema")\n\t(generator_version "10.0")\n'
               f'\t(uuid "{file_uuid}")\n\t(paper "{paper}")\n\t(title_block\n\t\t(title "{self.title}")\n\t\t(date "{DATE}")\n'
               f'\t\t(comment 1 "Analog PID quad flight controller")\n\t)\n'
               f'\t(lib_symbols\n{libs}\t)\n' + "".join(self.items) + extra_tail + '\t(embedded_fonts no)\n)\n')
        open(os.path.join(PROJ_DIR, self.fname), "w", encoding="utf-8", newline="\n").write(out)

# ---------------------------------------------------------------- op-amp stages
# ---------------------------------------------------------------- op-amp stages
OPA = ("Amplifier_Operational", "LM2902")   # base symbol; pinout = TLV9004 (standard quad)
OPA_VAL = "TLV9004IPWR"
SW_VAL = "74HC4066PW"
UNIT_PINS = {1: ("3", "2", "1"), 2: ("5", "6", "7"), 3: ("10", "9", "8"), 4: ("12", "13", "14")}  # (+, -, out)
SW_PINS = {1: ("1", "2", "13"), 2: ("4", "3", "5"), 3: ("8", "9", "6"), 4: ("11", "10", "12")}     # CD4066 (left, right, control)

def stage(sh, X, Y, ref, unit, guide, plus, inputs, fb, out_net, tp=None, title=None, plus_row=None, out_custom=False):
    """Op-amp unit with:
       plus      : net on the + input (label) unless plus_row is given
       plus_row  : (src_net, [elems], ref_leg_elem, ref_leg_net)  -> diff-amp + side
       inputs    : [(src_net, [elems])] rows into the - node
       fb        : [[elems]] branches between - node and output
    """
    pp, pm, po = UNIT_PINS[unit]
    if title:
        sh.text(title, X - 30.48, Y - 25.4, 1.8)
    t = sh.place(*OPA, ref, OPA_VAL, FP["TSSOP14"], X, Y, 0, unit, ref_xy=(X + 2.54, Y - 7.62), val_xy=(X + 2.54, Y - 5.08))
    P, M, O = t[pp][:2], t[pm][:2], t[po][:2]
    xL, xR = X - 10.16, X + 10.16
    N = (xL, M[1])
    nN = f"~{ref}.{pm}"
    sh.expect(nN, f"{ref}.{pm}")
    # + side
    Pn = (xL, P[1])
    sh.wire(P, Pn)
    if plus_row:
        src, elems, leg, leg_net = plus_row
        nP = f"~{ref}.{pp}"
        sh.expect(nP, f"{ref}.{pp}")
        right_anon = sh.chain_left_of(elems, xL, P[1], src)
        sh.nets[nP] |= sh.nets.pop(right_anon)
        # reference leg straight up from the + node
        _, ref_, val, fp = leg
        top, bot, nums = sh.two("R", ref_, val, fp, xL, P[1] - 7.62, horizontal=False)
        sh.wire(bot, Pn)
        sh.junc(*Pn)
        sh.expect(nP, f"{ref_}.{nums[1]}")
        sh.wire(top, (top[0], top[1] - 2.54))
        sh.label(leg_net, top[0], top[1] - 2.54, 90)
        sh.expect(leg_net, f"{ref_}.{nums[0]}")
    else:
        sh.label(plus, *Pn, 180)
        sh.expect(plus, f"{ref}.{pp}")
    # - node and output node
    sh.wire(M, N)
    On = (xR, O[1])
    sh.wire(O, On)
    if not out_custom:
        end = (X + 22.86, O[1])
        if tp:
            tpx = X + 15.24
            sh.wire(On, (tpx, O[1]), end)
            sh.junc(tpx, O[1])
            sh.place("Connector", "TestPoint", tp, out_net, FP["TP"], tpx, O[1], 0,
                     ref_xy=(tpx + 1.27, O[1] - 6.35), hide_val=True)
            sh.expect(out_net, f"{tp}.1")
        else:
            sh.wire(On, end)
        sh.label(out_net, *end, 0)
    sh.expect(out_net, f"{ref}.{po}")
    # feedback rows and input rows
    ys_fb, y, pad = [], M[1] - 7.62, 0
    for row in fb:
        y += 12.7 + pad + (7.62 if isinstance(row, dict) else 0)   # switch rows need room for their control label
        ys_fb.append(y)
        pad = 10.16 if not isinstance(row, dict) and any(e[0] == "RV" for e in row) else 0  # pot body hangs below its row
    # diff amps: drop the - input row below the first feedback row so it clears the + input row
    off = 2 if plus_row else 0
    ys_in = [M[1] + 12.7 * k + (5.08 + 12.7 * len(fb) - 5.08 + 7.62 if off else 0) for k in range(len(inputs))]
    for y, elems in zip(ys_fb, fb):
        if isinstance(elems, dict):
            sw_ref, sw_unit, ctrl = elems["sw"]
            l_pin, r_pin, c_pin = SW_PINS[sw_unit]
            t2 = sh.place("4xxx", "4016", sw_ref, SW_VAL, FP["TSSOP14"], X, y, 0, sw_unit,
                          ref_xy=(X - 2.54, y + 3.175), val_xy=(X, y + 5.715), extra={"Function": "integrator reset"})
            sh.wire((xL, y), t2[l_pin][:2]); sh.wire(t2[r_pin][:2], (xR, y))
            cx, cy, _ = t2[c_pin]
            sh.label(ctrl, cx, cy, 0)
            sh.expect(nN, f"{sw_ref}.{l_pin}"); sh.expect(out_net, f"{sw_ref}.{r_pin}"); sh.expect(ctrl, f"{sw_ref}.{c_pin}")
            continue
        sh.chain(elems, xL, xR, y, nN, out_net)
    for y, (src, elems) in zip(ys_in, inputs):
        right_anon = sh.chain_left_of(elems, xL, y, src)
        sh.nets[nN] |= sh.nets.pop(right_anon)
    # rails
    left = sorted(set([N[1]] + ys_fb + ys_in))
    for a, b in zip(left, left[1:]):
        sh.wire((xL, a), (xL, b))
    for y in left:
        deg = (y != left[0]) + (y != left[-1]) + (y in ys_fb or y == N[1]) + (y in ys_in)
        if deg >= 3:
            sh.junc(xL, y)
    right = sorted(set([O[1]] + ys_fb))
    for a, b in zip(right, right[1:]):
        sh.wire((xR, a), (xR, b))
    for y in right:
        deg = (y != right[0]) + (y != right[-1]) + 1 + (y == O[1] and not out_custom)
        if deg >= 3:
            sh.junc(xR, y)
    return On

