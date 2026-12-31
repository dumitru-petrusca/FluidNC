"""Import the Freerouting session, add GND stitching vias, fill zones, save.

Run with KiCad's bundled python after Freerouting produced route/mill-control-board-compact.ses.
"""
import math, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew
import design
from gen_pcb import zone, keepout
from libs import PROJ

NAME = 'mill-control-board-compact'
PCB = os.path.join(PROJ, NAME + '.kicad_pcb')
SES = os.path.join(PROJ, 'route', NAME + '.ses')
mm = pcbnew.FromMM
to_mm = pcbnew.ToMM


def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def stitch(board, pitch=6.0, via_d=0.8, drill=0.4):
    gnd = board.FindNet('GND')
    W, H = design.BOARD_W, design.BOARD_H
    tracks = [(to_mm(t.GetStart().x), to_mm(t.GetStart().y), to_mm(t.GetEnd().x), to_mm(t.GetEnd().y),
               to_mm(t.GetWidth()) / 2, t.GetNetCode()) for t in board.GetTracks()]
    pads = []
    for fp in board.GetFootprints():
        for p in fp.Pads():
            bb = p.GetBoundingBox()
            pads.append((to_mm(bb.GetLeft()), to_mm(bb.GetTop()), to_mm(bb.GetRight()), to_mm(bb.GetBottom()),
                         p.GetNetCode()))
    # keep clear of mounting holes, the antenna keep-out, and connector shells
    blocked = [(0, 0, 9, 9), (W - 9, 0, W, 9), (0, H - 9, 9, H), (W - 9, H - 9, W, H), (135, 9, 143, 39)]
    r = via_d / 2
    added = 0
    y = 3.0
    while y < H - 2.0:
        x = 3.0
        while x < W - 2.0:
            ok = not any(a <= x <= c and b <= y <= d for a, b, c, d in blocked)
            if ok:
                for a, b, c, d, n in pads:
                    m = r + (0.35 if n != gnd.GetNetCode() else 0.0) + 0.3
                    if a - m <= x <= c + m and b - m <= y <= d + m:
                        ok = False
                        break
            if ok:
                for ax, ay, bx, by, hw, n in tracks:
                    if seg_dist(x, y, ax, ay, bx, by) < r + hw + 0.35:
                        ok = False
                        break
            if ok:
                v = pcbnew.PCB_VIA(board)
                v.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))
                v.SetWidth(mm(via_d))
                v.SetDrill(mm(drill))
                v.SetNet(gnd)
                board.Add(v)
                tracks.append((x, y, x, y, r, gnd.GetNetCode()))
                added += 1
            x += pitch
        y += pitch
    return added


def main():
    b = pcbnew.LoadBoard(PCB)
    if os.path.exists(SES):
        try:
            ok = pcbnew.ImportSpecctraSES(b, SES)
        except TypeError:
            ok = pcbnew.ImportSpecctraSES(SES)
        print('SES import:', ok)
    W, H = design.BOARD_W, design.BOARD_H
    gnd = b.FindNet('GND')
    outline = [(0.5, 0.5), (W - 0.5, 0.5), (W - 0.5, H - 0.5), (0.5, H - 0.5)]
    zone(b, gnd, pcbnew.F_Cu, outline)
    zone(b, gnd, pcbnew.B_Cu, outline)
    keepout(b, [(135.5, 10.0), (142.5, 10.0), (142.5, 38.5), (135.5, 38.5)], 'ESP32 antenna: no pour')
    for t in b.GetTracks():
        if t.GetClass() == 'PCB_VIA' and t.GetWidth(pcbnew.F_Cu) - t.GetDrillValue() < mm(0.3):
            t.SetDrill(t.GetWidth(pcbnew.F_Cu) - mm(0.3))
    n = stitch(b)
    print('stitching vias:', n)
    filler = pcbnew.ZONE_FILLER(b)
    filler.Fill(b.Zones())
    pcbnew.SaveBoard(PCB, b)
    print('tracks', len(b.GetTracks()))


if __name__ == '__main__':
    main()
