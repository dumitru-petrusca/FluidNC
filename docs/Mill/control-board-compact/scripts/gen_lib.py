"""Generate project-local symbol + footprint library (MillBoard)."""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(os.path.dirname(HERE), 'lib')
os.makedirs(os.path.join(LIB, 'MillBoard.pretty'), exist_ok=True)

FONT = '(effects (font (size 1.27 1.27)))'
HIDE = '(effects (font (size 1.27 1.27)) (hide yes))'

# ---------------------------------------------------------------- module pin lists
ESP32_LEFT = ['3V3', 'EN', 'GPIO36', 'GPIO39', 'GPIO34', 'GPIO35', 'GPIO32', 'GPIO33', 'GPIO25', 'GPIO26',
              'GPIO27', 'GPIO14', 'GPIO12', 'GND', 'GPIO13', 'GPIO9', 'GPIO10', 'GPIO11', '5V']
ESP32_RIGHT = ['GND', 'GPIO23', 'GPIO22', 'GPIO1', 'GPIO3', 'GPIO21', 'GND', 'GPIO19', 'GPIO18', 'GPIO5',
               'GPIO17', 'GPIO16', 'GPIO4', 'GPIO0', 'GPIO2', 'GPIO15', 'GPIO8', 'GPIO7', 'GPIO6']
BP_LEFT = ['PB12', 'PB13', 'PB14', 'PB15', 'PA8', 'PA9', 'PA10', 'PA11', 'PA12', 'PA15', 'PB3', 'PB4', 'PB5',
           'PB6', 'PB7', 'PB8', 'PB9', '5V', 'GND', '3V3']
BP_RIGHT = ['VBAT', 'PC13', 'PC14', 'PC15', 'PA0', 'PA1', 'PA2', 'PA3', 'PA4', 'PA5', 'PA6', 'PA7', 'PB0', 'PB1',
            'PB10', 'PB11', 'NRST', '3V3', 'GND', 'GND']
W5500_LEFT = ['GND', 'GND', 'MOSI', 'SCLK', 'CS', 'INT']
W5500_RIGHT = ['GND', '3V3', '3V3', 'NC', 'RST', 'MISO']

# short silk labels for socket footprints
def short(n):
    return n.replace('GPIO', '').replace('VBAT', 'VB').replace('NRST', 'R')


MODULES = {
    'ESP32_DevKitC_V4': dict(left=ESP32_LEFT, right=ESP32_RIGHT, row=25.4, ref='U',
                             desc='Espressif ESP32-DevKitC V4 module, socketed (2x19 female headers, 25.4 mm rows)',
                             outline=(-1.27, -7.0, 26.67, 47.7), top='ANTENNA', bot='USB'),
    'BluePill_STM32F103C8': dict(left=BP_LEFT, right=BP_RIGHT, row=15.24, ref='U',
                                 desc='STM32F103C8 Blue Pill module, socketed (2x20 female headers, 15.24 mm rows)',
                                 outline=(-3.78, -2.4, 19.02, 50.66), top='USB', bot='SWD'),
    'W5500_Mini': dict(left=W5500_LEFT, right=W5500_RIGHT, row=20.32, ref='U',
                       desc='W5500 mini Ethernet module (WIZ850io-style), socketed (2x6 female headers, 20.32 mm rows)',
                       outline=(-1.34, -6.5, 21.66, 18.5), top='RJ45', bot=''),
}


def pin(num, name, x, y, ang, length=5.08, etype='passive', hide_name=False):
    return ('(pin %s line (at %g %g %d) (length %g) (name "%s" (effects (font (size 1.27 1.27))))'
            ' (number "%s" (effects (font (size 1.27 1.27)))))' % (etype, x, y, ang, length, name, num))


def sym(name, ref, value, fp, desc, body, pins, ref_at, val_at):
    s = ['(symbol "%s" (pin_names (offset 1.016)) (exclude_from_sim no) (in_bom yes) (on_board yes)' % name]
    s.append('(property "Reference" "%s" (at %g %g 0) %s)' % (ref, ref_at[0], ref_at[1], FONT))
    s.append('(property "Value" "%s" (at %g %g 0) %s)' % (value, val_at[0], val_at[1], FONT))
    s.append('(property "Footprint" "%s" (at 0 0 0) %s)' % (fp, HIDE))
    s.append('(property "Datasheet" "" (at 0 0 0) %s)' % HIDE)
    s.append('(property "Description" "%s" (at 0 0 0) %s)' % (desc, HIDE))
    x0, y0, x1, y1 = body
    s.append('(symbol "%s_0_1" (rectangle (start %g %g) (end %g %g) (stroke (width 0.254) (type default)) (fill (type background))))'
             % (name, x0, y0, x1, y1))
    s.append('(symbol "%s_1_1" %s)' % (name, ' '.join(pins)))
    s.append('(embedded_fonts no))')
    return '\n'.join(s)


symbols = []
for name, m in MODULES.items():
    L, R = m['left'], m['right']
    n = max(len(L), len(R))
    h = (n + 1) * 2.54
    top = round((n - 1) / 2.0 * 2.54 / 2.54) * 2.54
    pins = []
    for i, nm in enumerate(L):
        pins.append(pin(i + 1, nm, -15.24, top - i * 2.54, 0))
    for i, nm in enumerate(R):
        pins.append(pin(len(L) + i + 1, nm, 15.24, top - i * 2.54, 180))
    body = (-10.16, top + 2.54, 10.16, top - n * 2.54)
    symbols.append(sym(name, 'U', name, 'MillBoard:%s_Socket' % name, m['desc'], body, pins,
                       (0, top + 3.81), (0, top - n * 2.54 - 1.27)))

# TPD4E1U06 4-ch TVS array, SOT-23-6 (DBV)
tp = [pin(1, 'IO1', -7.62, 3.81, 0), pin(3, 'IO2', -7.62, 1.27, 0), pin(4, 'IO3', -7.62, -1.27, 0),
      pin(6, 'IO4', -7.62, -3.81, 0), pin(2, 'GND', -1.27, -10.16, 90), pin(5, 'NC(GND)', 1.27, -10.16, 90)]
symbols.append(sym('TPD4E1U06', 'U', 'TPD4E1U06', 'Package_TO_SOT_SMD:SOT-23-6_Handsoldering',
                   'TI TPD4E1U06DBVR 4-channel 5.5 V ESD/TVS array, SOT-23-6', (-5.08, 6.35, 5.08, -5.08), tp,
                   (0, 7.62), (0, -12.7)))

# USB-A receptacle used as a 4-wire field harness connector (all pins passive)
ua = [pin(1, 'VBUS', 10.16, 3.81, 180), pin(2, 'D-', 10.16, 1.27, 180), pin(3, 'D+', 10.16, -1.27, 180),
      pin(4, 'GND', 10.16, -3.81, 180), pin('SH', 'Shield', 0, -10.16, 90)]
symbols.append(sym('USB_A_Harness', 'J', 'USB_A_Harness', 'Connector_USB:USB_A_Molex_67643_Horizontal',
                   'USB-A receptacle, right angle, used as a 4-wire field-harness connector (not USB)',
                   (-5.08, 6.35, 5.08, -6.35), ua, (0, 7.62), (0, -12.7)))

# dual stacked USB-A receptacle used as two 4-wire harness connectors (all pins passive)
us = [pin(1, 'A_VBUS', 12.7, 8.89, 180), pin(2, 'A_D-', 12.7, 6.35, 180), pin(3, 'A_D+', 12.7, 3.81, 180),
      pin(4, 'A_GND', 12.7, 1.27, 180), pin(5, 'B_VBUS', 12.7, -1.27, 180), pin(6, 'B_D-', 12.7, -3.81, 180),
      pin(7, 'B_D+', 12.7, -6.35, 180), pin(8, 'B_GND', 12.7, -8.89, 180), pin('SH', 'Shield', 0, -15.24, 90)]
symbols.append(sym('USB_A_Stacked_Harness', 'J', 'USB_A_Stacked_Harness',
                   'Connector_USB:USB_A_Wuerth_61400826021_Horizontal_Stacked',
                   'Dual stacked USB-A receptacle, right angle, used as two 4-wire field-harness connectors (not USB)',
                   (-7.62, 11.43, 7.62, -11.43), us, (0, 12.7), (0, -17.78)))

with open(os.path.join(LIB, 'MillBoard.kicad_sym'), 'w') as f:
    f.write('(kicad_symbol_lib (version 20241209) (generator "millboard_gen") (generator_version "1.0")\n')
    f.write('\n'.join(symbols))
    f.write('\n)\n')

# ---------------------------------------------------------------- socket footprints
for name, m in MODULES.items():
    L, R, row = m['left'], m['right'], m['row']
    x0, y0, x1, y1 = m['outline']
    o = ['(footprint "%s_Socket" (version 20241229) (generator "millboard_gen") (layer "F.Cu")' % name,
         '(descr "%s")' % m['desc'], '(tags "socket module female header")',
         '(property "Reference" "REF**" (at %g %g 0) (layer "F.SilkS") (effects (font (size 1.2 1.2) (thickness 0.18))))' % (row / 2, y0 - 1.5),
         '(property "Value" "%s" (at %g %g 0) (layer "F.Fab") (effects (font (size 1 1) (thickness 0.15))))' % (name, row / 2, y1 + 1.5),
         '(attr through_hole)']
    for lay, w, g in (('F.SilkS', 0.15, 0.11), ('F.Fab', 0.1, 0), ('F.CrtYd', 0.05, 0.25)):
        o.append('(fp_rect (start %g %g) (end %g %g) (stroke (width %g) (type solid)) (fill no) (layer "%s"))'
                 % (x0 - g, y0 - g, x1 + g, y1 + g, w, lay))
    # module name + orientation hints inside outline (under the module)
    o.append('(fp_text user "%s" (at %g %g 90) (layer "F.SilkS") (effects (font (size 1.2 1.2) (thickness 0.18))))'
             % (name.replace('_', ' '), row / 2, (y0 + y1) / 2))
    if m['top']:
        o.append('(fp_text user "%s" (at %g %g 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))' % (m['top'], row / 2, y0 + 1.5))
    if m['bot']:
        o.append('(fp_text user "%s" (at %g %g 0) (layer "F.SilkS") (effects (font (size 1 1) (thickness 0.15))))' % (m['bot'], row / 2, y1 - 1.5))
    for col, names, x, dx in ((0, L, 0.0, 1.0), (1, R, row, -1.0)):
        for i, nm in enumerate(names):
            num = i + 1 + (len(L) if col else 0)
            shape = 'rect' if num == 1 else 'circle'
            o.append('(pad "%d" thru_hole %s (at %g %g) (size 1.7 1.7) (drill 1) (layers "*.Cu" "*.Mask") (remove_unused_layers no))'
                     % (num, shape, x, i * 2.54))
            o.append('(fp_text user "%s" (at %g %g 0) (layer "F.SilkS") (effects (font (size 0.8 0.8) (thickness 0.12)) (justify %s)))'
                     % (short(nm), x + dx * 1.3, i * 2.54, 'left' if dx > 0 else 'right'))
    nmax = max(len(L), len(R))
    for col, x in ((0, 0.0), (1, row)):
        cnt = len(L) if col == 0 else len(R)
        o.append('(model "${KICAD10_3DMODEL_DIR}/Connector_PinSocket_2.54mm.3dshapes/PinSocket_1x%02d_P2.54mm_Vertical.step"'
                 ' (offset (xyz %g 0 0)) (scale (xyz 1 1 1)) (rotate (xyz 0 0 0)))' % (cnt, x))
    o.append(')')
    with open(os.path.join(LIB, 'MillBoard.pretty', name + '_Socket.kicad_mod'), 'w') as f:
        f.write('\n'.join(o) + '\n')

print('library written to', LIB)
