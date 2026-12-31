"""Generate the KiCad 9/10 schematic (.kicad_sch) from design.py.

Layout: functional blocks (titled), each part with short wire stubs ending in a net label,
power symbol or no-connect flag.  All connectivity comes from design.PARTS.
"""
import math, os, uuid, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design
from libs import get_symbol, symbol_pins, PROJ
from sexpr import dump, find, findall, Q

PROJECT = 'mill-control-board-compact'
NS = uuid.UUID('6f1f4a52-3c1e-4d55-9a0b-6a1c0b9d2e11')
ROOT_UUID = str(uuid.uuid5(NS, 'root'))
POWER_SYMS = {'GND': 'power:GND', '+5V': 'power:+5V', '+3V3': 'power:+3V3', '+12V': 'power:+12V'}
GRID = 2.54
STUB = 2.54


def U(*k):
    return str(uuid.uuid5(NS, '/'.join(str(x) for x in k)))


def snap(v, g=GRID):
    return round(v / g) * g


def rot(x, y, deg):
    """screen coords (y down), CCW rotation on screen."""
    t = math.radians(deg)
    c, s = round(math.cos(t)), round(math.sin(t))
    return (x * c + y * s, -x * s + y * c)


def pin_geom(p, sx, sy, srot):
    ex, ey = rot(p['x'], -p['y'], srot)
    a = math.radians(p['angle'])
    dx, dy = rot(math.cos(a), -math.sin(a), srot)
    return (sx + ex, sy + ey), (-round(dx), -round(dy))   # endpoint, stub direction (away from body)


items = []          # top-level s-expressions
lib_used = {}
pwr_n = [1]
flg_n = [1]


def eff(size=1.27, justify=None, hide=False, bold=False):
    e = ['effects', ['font', ['size', size, size]] + ([['bold', 'yes']] if bold else [])]
    if justify:
        e.append(['justify'] + justify.split())
    if hide:
        e.append(['hide', 'yes'])
    return e


def r2(v):
    return round(v, 4)


def place_symbol(lib_id, ref, value, x, y, srot=0, fp='', fields=None, dnp=False, pins=None, prop_pos=None,
                 unit=1, in_bom=True, on_board=True):
    sym = get_symbol(lib_id)
    lib_used[lib_id] = sym
    sid = U('sym', ref)
    e = ['symbol', ['lib_id', Q(lib_id)], ['at', r2(x), r2(y), srot], ['unit', unit],
         ['exclude_from_sim', 'no'], ['in_bom', 'yes' if in_bom else 'no'], ['on_board', 'yes' if on_board else 'no'],
         ['dnp', 'yes' if dnp else 'no'], ['uuid', Q(sid)]]
    props = [('Reference', ref), ('Value', value), ('Footprint', fp), ('Datasheet', '~'), ('Description', '')]
    libprops = {p[1]: p for p in findall(sym, 'property')}
    for k in ('Datasheet', 'Description'):
        if k in libprops and str(libprops[k][2]):
            props = [(a, (str(libprops[k][2]) if a == k and not b else b)) for a, b in props]
    fields = dict(fields or {})
    props = [(a, fields.pop(a) if a in fields else b) for a, b in props]
    for name, val in props + list(fields.items()):
        if prop_pos and name in prop_pos:
            px, py, just = prop_pos[name]
            e.append(['property', Q(name), Q(val), ['at', r2(px), r2(py), 0], eff(justify=just)])
        else:
            lp = libprops.get(name)
            if lp is not None and name in ('Reference', 'Value'):
                at = find(lp, 'at')
                ox, oy = rot(float(at[1]), -float(at[2]), srot)
                hidden = ref.startswith('#') and name == 'Reference'
                e.append(['property', Q(name), Q(val), ['at', r2(x + ox), r2(y + oy), 0], eff(hide=hidden)])
            else:
                e.append(['property', Q(name), Q(val), ['at', r2(x), r2(y), 0], eff(hide=True)])
    for p in symbol_pins(sym):
        e.append(['pin', Q(p['number']), ['uuid', Q(U('pin', ref, p['number']))]])
    e.append(['instances', ['project', Q(PROJECT), ['path', Q('/' + ROOT_UUID), ['reference', Q(ref)], ['unit', unit]]]])
    items.append(e)
    return sym


def wire(a, b):
    items.append(['wire', ['pts', ['xy', r2(a[0]), r2(a[1])], ['xy', r2(b[0]), r2(b[1])]],
                  ['stroke', ['width', 0], ['type', 'default']], ['uuid', Q(U('w', a, b))]])


def label(net, at, d):
    ang = {(-1, 0): 180, (1, 0): 0, (0, -1): 90, (0, 1): 270}[d]
    just = 'left bottom' if ang in (0, 90) else 'right bottom'
    just = 'left' if ang in (0, 90) else 'right'
    items.append(['global_label', Q(net), ['shape', 'passive'], ['at', r2(at[0]), r2(at[1]), ang],
                  ['fields_autoplaced', 'yes'], eff(justify=just), ['uuid', Q(U('lbl', net, at))],
                  ['property', Q('Intersheetrefs'), Q('${INTERSHEET_REFS}'), ['at', r2(at[0]), r2(at[1]), 0],
                   eff(justify=just, hide=True)]])


def power(net, at, d):
    lib_id = POWER_SYMS[net]
    if net == 'GND':
        r = {(0, 1): 0, (1, 0): 90, (0, -1): 180, (-1, 0): 270}[d]
    else:
        r = {(0, -1): 0, (-1, 0): 90, (0, 1): 180, (1, 0): 270}[d]
    ref = '#PWR%03d' % pwr_n[0]; pwr_n[0] += 1
    place_symbol(lib_id, ref, net, at[0], at[1], r)


def noconnect(at):
    items.append(['no_connect', ['at', r2(at[0]), r2(at[1])], ['uuid', Q(U('nc', at))]])


def text(s, x, y, size=2.5, bold=True):
    items.append(['text', Q(s), ['exclude_from_sim', 'no'], ['at', r2(x), r2(y), 0],
                  eff(size=size, justify='left bottom', bold=bold), ['uuid', Q(U('txt', s, x, y))]])


# ---------------------------------------------------------------- per-part footprint (extent) estimation
def part_rot(p):
    if p['lib_id'] in ('Device:R', 'Device:C', 'Device:Polyfuse', 'Device:C_Polarized'):
        return 90
    return 0


def extent(p):
    sym = get_symbol(p['lib_id'])
    pins = symbol_pins(sym)
    srot = part_rot(p)
    xs, ys = [0.0], [0.0]
    for pp in pins:
        if pp['unit'] not in (0, 1):
            continue
        (ex, ey), (dx, dy) = pin_geom(pp, 0, 0, srot)
        net = p['pins'].get(pp['number'])
        ln = STUB + (len(net) * 1.1 + 1.5 if net and net not in POWER_SYMS else 5.0)
        xs += [ex, ex + dx * ln]
        ys += [ey, ey + dy * ln]
    return min(xs), min(ys), max(xs), max(ys)


def draw_part(p, x, y):
    srot = part_rot(p)
    sym = get_symbol(p['lib_id'])
    fields = {'MPN': p['mpn'], 'Manufacturer': p['mfr'], 'Description': p['desc']}
    prop_pos = None
    if srot == 90:
        prop_pos = {'Reference': (x, y - 2.8, 'bottom'), 'Value': (x, y + 2.8, 'top')}
    place_symbol(p['lib_id'], p['ref'], p['value'], x, y, srot, p['fp'], fields, p['dnp'], prop_pos=prop_pos,
                 in_bom=not p['ref'].startswith('H'), on_board=True)
    for pp in symbol_pins(sym):
        if pp['unit'] not in (0, 1):
            continue
        (ex, ey), d = pin_geom(pp, x, y, srot)
        if pp['number'] not in p['pins']:
            continue
        net = p['pins'][pp['number']]
        if net is None:
            noconnect((ex, ey))
            continue
        end = (ex + d[0] * STUB, ey + d[1] * STUB)
        wire((ex, ey), end)
        if net in POWER_SYMS:
            power(net, end, d)
        else:
            label(net, end, d)


# ---------------------------------------------------------------- layout
ORDER = ['Power', 'ESP32', 'Ethernet', 'microSD', 'STM32', 'Step/Dir', 'Limits', 'Z limits + E-Stop',
         'Probe + AUX', 'MPG X/Y', 'MPG Z + RS-485', 'Mechanical']
TITLES = {'Power': 'POWER IN: 5V PTC + reverse-polarity Schottky, 3V3 field PTC, 12V fans, 3V3 LDO',
          'ESP32': 'ESP32 DevKitC V4 (FluidNC) + boot switch header',
          'Ethernet': 'W5500 Ethernet (VSPI 13/14/27, CS 26, INT 25), RJ45 at the front edge',
          'microSD': 'microSD (SPI 19/18/5, CS 17), slot at the front edge',
          'STM32': 'STM32 Blue Pill I/O expander (UART1 PA9->gpio4, PA10<-gpio16; AUX on PB8/PB7)',
          'Step/Dir': '74AHCT595 I2SO step/dir -> DB15 (EN = E-Stop 5V OUT)',
          'Limits': 'J1 stacked: A = X limits, B = Y limits (TVS + 4.7k + 100nF)',
          'Z limits + E-Stop': 'J2 stacked: A = Z limits, B = E-Stop (5V OUT -> DB15 EN, fault -> PA15)',
          'Probe + AUX': 'J3 stacked: A = Probe D1/D2, B = AUX IO1 (PB8) / IO2 (PB7)',
          'MPG X/Y': 'J4 stacked: A = MPG X, B = MPG Y (TVS + 220R + 1nF)',
          'MPG Z + RS-485': 'J5 stacked: A = MPG Z, B = VFD RS-485 (MAX3485, SM712, DNP term/bias)',
          'Mechanical': 'Mounting holes'}

PAGE_W, PAGE_H = 841.0, 594.0
MARGIN = 20.0
GAP = 12.0


def layout_block(parts, maxw):
    """shelf-pack parts; returns placements [(part, x, y)] relative and (w, h)."""
    placed, x, y, rowh, w = [], 0.0, 0.0, 0.0, 0.0
    for p in parts:
        x0, y0, x1, y1 = extent(p)
        pw, ph = x1 - x0, y1 - y0
        if x > 0 and x + pw > maxw:
            x, y, rowh = 0.0, y + rowh + GAP, 0.0
        placed.append((p, snap(x - x0), snap(y - y0)))
        x += pw + GAP
        rowh = max(rowh, ph)
        w = max(w, x)
    return placed, w, y + rowh


def main():
    groups = {}
    for p in design.PARTS:
        groups.setdefault(p['group'], []).append(p)
    bx, by, rowh = MARGIN, MARGIN + 10, 0.0
    for g in ORDER:
        parts = groups.get(g, [])
        if not parts:
            continue
        maxw = 250 if g in ('Power', 'ESP32', 'STM32', 'RS-485') else 120
        placed, w, h = layout_block(parts, maxw)
        w = max(w, len(TITLES.get(g, g)) * 2.2)
        if bx + w > PAGE_W - MARGIN:
            bx, by, rowh = MARGIN, by + rowh + 40, 0.0
        text(TITLES.get(g, g), bx, by - 3)
        for p, x, y in placed:
            draw_part(p, snap(bx + x), snap(by + y + 4))
        bx += w + 25
        rowh = max(rowh, h + 8)
    # power flags
    fx, fy = snap(PAGE_W - 120), snap(PAGE_H - 110)
    text('Power flags', fx, fy - 12, size=2.0)
    place_symbol('power:PWR_FLAG', '#FLG01', 'PWR_FLAG', fx, fy, 0)
    wire((fx, fy), (fx, fy + 5.08))
    power('GND', (fx, fy + 5.08), (0, 1))
    for i, net in enumerate(('+5V', '+12V')):
        x = fx + 15.24 * (i + 1)
        place_symbol('power:PWR_FLAG', '#FLG%02d' % (i + 2), 'PWR_FLAG', x, fy, 180)
        wire((x, fy), (x, fy - 5.08))
        power(net, (x, fy - 5.08), (0, -1))
    text('Notes: USB-A jacks are field-harness connectors (not USB). Harness order = USB pins VBUS/D-/D+/GND. '
         'DNP = do not populate by default.', MARGIN, PAGE_H - 12, size=2.0, bold=False)

    sch = ['kicad_sch', ['version', 20250114], ['generator', Q('eeschema')], ['generator_version', Q('9.0')],
           ['uuid', Q(ROOT_UUID)], ['paper', Q('A1')],
           ['title_block', ['title', Q('Mill Control Board')], ['date', Q('2026-12-31')], ['rev', Q('A')],
            ['company', Q('Epoxy Granite Mill')],
            ['comment', 1, Q('ESP32 DevKitC V4 (FluidNC) + STM32 Blue Pill expander + W5500 + 74AHCT595 I2SO')],
            ['comment', 2, Q('Generated by scripts/gen_sch.py from scripts/design.py')]],
           ['lib_symbols'] + list(lib_used.values())]
    sch += items
    sch.append(['sheet_instances', ['path', Q('/'), ['page', Q('1')]]])
    sch.append(['embedded_fonts', 'no'])
    out = os.path.join(PROJ, PROJECT + '.kicad_sch')
    with open(out, 'w') as f:
        f.write(dump(sch) + '\n')
    print('wrote', out, len(items), 'items')


if __name__ == '__main__':
    main()
