"""Load symbols from KiCad libraries (stock + project), flatten 'extends'."""
import copy, os
from sexpr import parse, find, findall, Q

KICAD_SHARE = '/Applications/KiCad/KiCad.app/Contents/SharedSupport'
SYM_DIR = KICAD_SHARE + '/symbols'
FP_DIR = KICAD_SHARE + '/footprints'
HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)

_libcache = {}


def lib_path(lib):
    if lib == 'MillBoard':
        return os.path.join(PROJ, 'lib', 'MillBoard.kicad_sym')
    return os.path.join(SYM_DIR, lib + '.kicad_sym')


def load_lib(lib):
    if lib not in _libcache:
        tree = parse(open(lib_path(lib)).read())
        _libcache[lib] = {s[1]: s for s in findall(tree, 'symbol')}
    return _libcache[lib]


def get_symbol(lib_id):
    """Return a flattened deep copy of the symbol, renamed to lib_id."""
    lib, name = lib_id.split(':')
    syms = load_lib(lib)
    s = copy.deepcopy(syms[name])
    ext = find(s, 'extends')
    if ext:
        parent = get_symbol(lib + ':' + ext[1])
        pname = parent[1].split(':')[1]
        # take parent, replace properties with child's
        new = [x for x in parent if not (isinstance(x, list) and x[0] == 'property')]
        pprops = {p[1]: p for p in findall(parent, 'property')}
        props = findall(s, 'property')
        cnames = set(p[1] for p in props)
        for p in props:
            if str(p[2]) == '' and p[1] in pprops and str(pprops[p[1]][2]) != '':
                p[2] = pprops[p[1]][2]
        props += [p for k, p in pprops.items() if k not in cnames]
        # insert props after header tokens
        idx = next(i for i, x in enumerate(new) if isinstance(x, list) and x[0] == 'symbol') if any(isinstance(x, list) and x[0] == 'symbol' for x in new) else len(new)
        new = new[:idx] + props + new[idx:]
        for x in new:
            if isinstance(x, list) and x[0] == 'symbol':
                x[1] = Q(x[1].replace(pname, name, 1))
        s = new
    s[1] = Q(lib_id)
    return s


def symbol_pins(sym):
    """Return list of dict(number,name,type,x,y,angle,length,unit) for a flattened symbol."""
    pins = []
    for u in findall(sym, 'symbol'):
        uname = u[1]
        parts = uname.rsplit('_', 2)
        unit = int(parts[-2]) if len(parts) >= 3 and parts[-2].isdigit() else 1
        if len(parts) >= 3 and parts[-1] == '2':
            continue
        for p in findall(u, 'pin'):
            at = find(p, 'at')
            pins.append(dict(number=str(find(p, 'number')[1]), name=str(find(p, 'name')[1]), type=p[1],
                             x=float(at[1]), y=float(at[2]), angle=float(at[3]) if len(at) > 3 else 0.0,
                             length=float(find(p, 'length')[1]), unit=unit))
    return pins


if __name__ == '__main__':
    import sys
    for lid in sys.argv[1:]:
        s = get_symbol(lid)
        fp = [p for p in findall(s, 'property') if p[1] == 'Footprint']
        print(lid, fp[0][2] if fp else '')
        for p in symbol_pins(s):
            print('  ', p)
