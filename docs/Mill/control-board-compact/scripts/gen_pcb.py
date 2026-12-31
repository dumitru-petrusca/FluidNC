"""Build the PCB (placement, nets, outline, zones, silkscreen) with KiCad's pcbnew API.

Run with KiCad's bundled python:
  .../KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3 scripts/gen_pcb.py
Outputs mill-control-board-compact.kicad_pcb (unrouted) and mill-control-board-compact.dsn (for Freerouting).
"""
import os, sys, uuid
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew
import design
from libs import FP_DIR, PROJ, get_symbol, symbol_pins

NAME = 'mill-control-board-compact'
PCB = os.path.join(PROJ, NAME + '.kicad_pcb')
NS = uuid.UUID('6f1f4a52-3c1e-4d55-9a0b-6a1c0b9d2e11')
mm = pcbnew.FromMM


def V(x, y):
    return pcbnew.VECTOR2I(mm(x), mm(y))


def sym_uuid(ref):
    return str(uuid.uuid5(NS, 'sym/' + ref))


def fp_path(lib):
    return os.path.join(PROJ, 'lib', 'MillBoard.pretty') if lib == 'MillBoard' else os.path.join(FP_DIR, lib + '.pretty')


def add_text(board, s, x, y, size=1.0, layer=pcbnew.F_SilkS, angle=0, bold=False, thick=None):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s)
    t.SetPosition(V(x, y))
    t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(mm(size), mm(size)))
    t.SetTextThickness(mm(thick if thick else max(0.12, size * 0.15)))
    if angle:
        t.SetTextAngleDegrees(angle)
    if layer in (pcbnew.B_SilkS, pcbnew.B_Cu):
        t.SetMirrored(True)
    t.SetBold(bold)
    board.Add(t)
    return t


def rect(board, x0, y0, x1, y1, layer, w=0.1):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_RECT)
    s.SetStart(V(x0, y0))
    s.SetEnd(V(x1, y1))
    s.SetLayer(layer)
    s.SetWidth(mm(w))
    board.Add(s)


def line(board, x0, y0, x1, y1, layer, w=0.15):
    s = pcbnew.PCB_SHAPE(board)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(V(x0, y0))
    s.SetEnd(V(x1, y1))
    s.SetLayer(layer)
    s.SetWidth(mm(w))
    board.Add(s)


def zone(board, net, layer, pts, prio=0):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(net)
    o = z.Outline()
    o.NewOutline()
    for x, y in pts:
        o.Append(mm(x), mm(y))
    z.SetLocalClearance(mm(0.3))
    z.SetMinThickness(mm(0.25))
    z.SetThermalReliefGap(mm(0.4))
    z.SetThermalReliefSpokeWidth(mm(0.5))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.SetAssignedPriority(prio)
    board.Add(z)
    return z


def keepout(board, pts, name):
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(True)
    ls = pcbnew.LSET()
    ls.AddLayer(pcbnew.F_Cu)
    ls.AddLayer(pcbnew.B_Cu)
    z.SetLayerSet(ls)
    o = z.Outline()
    o.NewOutline()
    for x, y in pts:
        o.Append(mm(x), mm(y))
    for meth in ('SetDoNotAllowZoneFills', 'SetDoNotAllowCopperPour'):
        if hasattr(z, meth):
            getattr(z, meth)(True)
    z.SetDoNotAllowTracks(False)
    z.SetDoNotAllowVias(False)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(False)
    z.SetZoneName(name)
    board.Add(z)


def build():
    board = pcbnew.NewBoard(PCB)
    W, H = design.BOARD_W, design.BOARD_H
    nets = {}
    for n in design.nets():
        ni = pcbnew.NETINFO_ITEM(board, n)
        board.Add(ni)
        nets[n] = ni

    # KiCad names the net of every unconnected symbol pin 'unconnected-(REF-PIN-PadN)'
    for p in design.PARTS:
        names = {sp['number']: sp['name'] for sp in symbol_pins(get_symbol(p['lib_id']))}
        for num, net in list(p['pins'].items()):
            if net is None:
                nm = names.get(num, '')
                n = 'unconnected-(%s-%sPad%s)' % (p['ref'], (nm + '-') if nm else '', num)
                p['pins'][num] = n
                ni = pcbnew.NETINFO_ITEM(board, n)
                board.Add(ni)
                nets[n] = ni

    for p in design.PARTS:
        lib, name = p['fp'].split(':')
        fp = pcbnew.FootprintLoad(fp_path(lib), name)
        if fp is None:
            raise RuntimeError('footprint not found: ' + p['fp'])
        lid = pcbnew.LIB_ID()
        lid.Parse(pcbnew.UTF8(p['fp']))
        fp.SetFPID(lid)
        fp.SetReference(p['ref'])
        fp.SetValue(p['value'])
        fp.SetPosition(V(p['x'], p['y']))
        fp.SetOrientationDegrees(p['rot'])
        fp.SetPath(pcbnew.KIID_PATH('/' + sym_uuid(p['ref'])))
        if hasattr(fp, 'SetSheetname'):
            fp.SetSheetname('/')
            fp.SetSheetfile(NAME + '.kicad_sch')
        if p['dnp'] and hasattr(fp, 'SetDNP'):
            fp.SetDNP(True)
        if p['ref'].startswith('H') and hasattr(fp, 'SetBoardOnly'):
            pass
        board.Add(fp)
        for pad in fp.Pads():
            net = p['pins'].get(pad.GetNumber())
            if net:
                pad.SetNet(nets[net])
        # keep reference readable: 1 mm silk refs for small parts
        ref = fp.Reference()
        if p['fp'].startswith(('Resistor_SMD', 'Capacitor_SMD', 'LED_SMD', 'Fuse', 'Package_TO_SOT_SMD:SOT-23')):
            ref.SetTextSize(pcbnew.VECTOR2I(mm(0.8), mm(0.8)))
            ref.SetTextThickness(mm(0.12))
        fp.SetField('MPN', p['mpn'])
        fp.SetField('Manufacturer', p['mfr'])
        fp.SetField('Description', p['desc'])
        for fname in ('MPN', 'Manufacturer', 'Description'):
            f = fp.GetField(fname)
            if f is not None:
                f.SetVisible(False)
                f.SetLayer(pcbnew.F_Fab)
        if p['ref'].startswith('H') and hasattr(fp, 'SetExcludedFromBOM'):
            fp.SetExcludedFromBOM(True)

    # outline + mounting
    rect(board, 0, 0, W, H, pcbnew.Edge_Cuts, 0.1)

    # GND pours both layers (filled after routing)
    outline = [(0.5, 0.5), (W - 0.5, 0.5), (W - 0.5, H - 0.5), (0.5, H - 0.5)]
    # routing keep-out strip along the board edge (tracks/vias stay >= 0.8 mm from the edge)
    for pts in ([(0, 0), (W, 0), (W, 0.8), (0, 0.8)], [(0, H - 0.8), (W, H - 0.8), (W, H), (0, H)],
                [(0, 0), (0.8, 0), (0.8, H), (0, H)], [(W - 0.8, 0), (W, 0), (W, H), (W - 0.8, H)]):
        z = pcbnew.ZONE(board)
        z.SetIsRuleArea(True)
        ls = pcbnew.LSET()
        ls.AddLayer(pcbnew.F_Cu)
        ls.AddLayer(pcbnew.B_Cu)
        z.SetLayerSet(ls)
        o = z.Outline()
        o.NewOutline()
        for x, y in pts:
            o.Append(mm(x), mm(y))
        z.SetDoNotAllowTracks(True)
        z.SetDoNotAllowVias(True)
        z.SetDoNotAllowPads(False)
        z.SetDoNotAllowFootprints(False)
        for meth in ('SetDoNotAllowZoneFills', 'SetDoNotAllowCopperPour'):
            if hasattr(z, meth):
                getattr(z, meth)(False)
        z.SetZoneName('edge keep-out')
        board.Add(z)
    # (zones are added in finish_pcb.py after routing, so Freerouting routes GND with real tracks)

    # ---- silkscreen legends (front-side names are on the connectors; full pinouts on the bottom side)
    for ref, cx, (ta, la), (tb, lb) in design.HARNESS:
        add_text(board, '%s  A: %s  B: %s' % (ref, ta, tb), cx, design.STACK_Y + 5.2, 0.9, pcbnew.B_SilkS, bold=True)
        add_text(board, 'A 1-4: ' + ' '.join(la), cx, design.STACK_Y + 7.0, 0.8, pcbnew.B_SilkS)
        add_text(board, 'B 5-8: ' + ' '.join(lb), cx, design.STACK_Y + 8.4, 0.8, pcbnew.B_SilkS)
    add_text(board, 'J10 DE-15 F: 1 ZS 2 ZD 3 YS 4 YD 7 XD 11 EN 13 XS 14 AD 15 AS, 5/6/8/9/10/12 GND', 101.0,
             design.FRONT_Y - 1.4, 0.8, pcbnew.B_SilkS)
    add_text(board, 'J11 PWR IN', 20.1, design.FRONT_Y - 11.2, 1.0, bold=True)
    for i, s in enumerate(['3V3', '5V', '12V', 'GND']):
        add_text(board, s, 12.5 + i * 5.08, design.FRONT_Y - 1.5, 1.0, pcbnew.B_SilkS, bold=True)
    for ref, x in (('J13', 14), ('J14', 26)):
        add_text(board, ref + ' FAN', x + 2.54, 12.6, 0.8, bold=True)
    add_text(board, 'J12 BOOT', 128.54, 10.6, 0.8, bold=True)
    add_text(board, 'IO0 IO2 GND', 128.54, 2.6, 0.8)
    add_text(board, 'MILL CONTROL BOARD  compact rev B', 66, 9.5, 1.3, bold=True)
    add_text(board, 'ESP32 + Blue Pill + W5500 + 74AHCT595', 66, 12.0, 0.9)
    add_text(board, 'MILL CONTROL BOARD compact rev B - bottom', 66, 9.5, 1.2, pcbnew.B_SilkS, bold=True)

    pcbnew.SaveBoard(PCB, board)
    return board


if __name__ == '__main__':
    build()
    # reload so the project's net classes (.kicad_pro) apply, then export DSN for Freerouting
    b = pcbnew.LoadBoard(PCB)
    ok = pcbnew.ExportSpecctraDSN(b, os.path.join(PROJ, NAME + '.dsn'))
    print('saved', PCB, 'dsn export:', ok, 'footprints', len(b.GetFootprints()), 'nets', b.GetNetCount())
