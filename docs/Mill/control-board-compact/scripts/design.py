"""Mill Control Board - COMPACT revision: single source of truth for parts, nets and PCB placement.

All panel connectors on the front edge: 4-pole power terminal, 5 stacked dual USB-A harness jacks
(10 ports: 9 harnesses + 1 AUX), DE-15, W5500 RJ45 module and microSD slot.
Coordinates in mm (KiCad, y down); the front (panel) edge is y = BOARD_H.
"""

BOARD_W = 200.0
BOARD_H = 70.0
FRONT_Y = BOARD_H

R0805 = 'Resistor_SMD:R_0805_2012Metric_Pad1.20x1.40mm_HandSolder'
C0805 = 'Capacitor_SMD:C_0805_2012Metric_Pad1.18x1.45mm_HandSolder'
LED0805 = 'LED_SMD:LED_0805_2012Metric_Pad1.15x1.40mm_HandSolder'
F1812 = 'Fuse:Fuse_1812_4532Metric_Pad1.30x3.40mm_HandSolder'
F1206 = 'Fuse:Fuse_1206_3216Metric_Pad1.42x1.75mm_HandSolder'
USBA2 = 'Connector_USB:USB_A_Wuerth_61400826021_Horizontal_Stacked'
SOT236 = 'Package_TO_SOT_SMD:SOT-23-6_Handsoldering'

PARTS = []


def P(ref, lib_id, fp, value, pins, xy, rot=0, mpn='', mfr='', desc='', dnp=False, group=''):
    PARTS.append(dict(ref=ref, lib_id=lib_id, fp=fp, value=value, pins=pins, x=xy[0], y=xy[1], rot=rot,
                      mpn=mpn, mfr=mfr, desc=desc, dnp=dnp, group=group))


def R(ref, value, n1, n2, xy, rot=90, dnp=False, group='', desc=''):
    P(ref, 'Device:R', R0805, value, {'1': n1, '2': n2}, xy, rot, mpn='0805 1%% %s' % value, mfr='generic',
      desc=desc or 'Resistor 0805 1%', dnp=dnp, group=group)


def C(ref, value, n1, n2, xy, rot=90, fp=C0805, group='', desc='', volt='16V'):
    P(ref, 'Device:C', fp, value, {'1': n1, '2': n2}, xy, rot,
      mpn='0805 %s %s %s' % (value, volt, 'X5R' if 'u' in value else 'X7R'),
      mfr='generic', desc=desc or 'Ceramic capacitor', group=group)


# ------------------------------------------------------------------ power input (front-left)
G = 'Power'
P('J11', 'Connector_Generic:Conn_01x04', 'TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-4-5.08_1x04_P5.08mm_Horizontal',
  'PWR IN', {'1': '3V3_BOX', '2': 'VIN_5V', '3': 'VIN_12V', '4': 'GND'}, (12.5, FRONT_Y - 4.8), 0,
  mpn='1729144', mfr='Phoenix Contact', desc='Screw terminal 4p 5.08 mm, wire entry at the front edge (3V3, 5V, 12V, GND)', group=G)
P('F1', 'Device:Polyfuse', F1812, '1.5A', {'1': 'VIN_5V', '2': '5V_FUSED'}, (14, 53), 0,
  mpn='MF-MSMF150-2', mfr='Bourns', desc='PTC 1.5 A hold, 1812', group=G)
P('D1', 'Diode:SS34', 'Diode_SMD:D_SMA_Handsoldering', 'SS34', {'1': '+5V', '2': '5V_FUSED'}, (24, 53), 180,
  mpn='SS34', mfr='onsemi/Vishay', desc='Schottky 40 V 3 A, reverse-polarity protection, SMA', group=G)
P('C1', 'Device:C_Polarized', 'Capacitor_THT:CP_Radial_D10.0mm_P5.00mm', '470uF', {'1': '+5V', '2': 'GND'}, (16.5, 40), 0,
  mpn='EEU-FR1C471', mfr='Panasonic', desc='Electrolytic 470 uF 16 V, 10 mm radial', group=G)
C('C2', '100nF', '+5V', 'GND', (30, 46), group=G)
R('R1', '1k', '+5V', 'PWR_LED', (30, 40), group=G)
P('LED1', 'Device:LED', LED0805, 'GREEN', {'1': 'GND', '2': 'PWR_LED'}, (30, 34), 90,
  mpn='LTST-C171GKT', mfr='Lite-On', desc='LED green 0805 (5V power)', group=G)
P('F2', 'Device:Polyfuse', F1206, '200mA', {'1': '3V3_BOX', '2': '+3V3_FIELD'}, (8, 28), 90,
  mpn='MF-NSMF020-2', mfr='Bourns', desc='PTC 0.2 A hold, 1206 (harness 3V3)', group=G)
C('C5', '10uF', '+3V3_FIELD', 'GND', (8, 22), group=G)
P('F3', 'Device:Polyfuse', F1206, '500mA', {'1': 'VIN_12V', '2': '+12V'}, (22, 28), 90,
  mpn='MF-NSMF050-2', mfr='Bourns', desc='PTC 0.5 A hold, 1206 (fans)', group=G)
C('C6', '4.7uF', '+12V', 'GND', (22, 22), group=G, volt='25V')
P('J13', 'Connector_Generic:Conn_01x03', 'Connector:FanPinHeader_1x03_P2.54mm_Vertical', 'FAN1 12V',
  {'1': 'GND', '2': '+12V', '3': None}, (14, 8), 90, mpn='47053-1000', mfr='Molex', desc='3-pin fan header', group=G)
P('J14', 'Connector_Generic:Conn_01x03', 'Connector:FanPinHeader_1x03_P2.54mm_Vertical', 'FAN2 12V',
  {'1': 'GND', '2': '+12V', '3': None}, (26, 8), 90, mpn='47053-1000', mfr='Molex', desc='3-pin fan header', group=G)
P('U4', 'Regulator_Linear:AMS1117-3.3', 'Package_TO_SOT_SMD:SOT-223-3_TabPin2', 'AMS1117-3.3',
  {'1': 'GND', '2': '+3V3', '3': '+5V'}, (112, 8), 0, mpn='AMS1117-3.3', mfr='Advanced Monolithic Systems',
  desc='LDO 3.3 V 1 A, SOT-223 (peripheral 3V3)', group=G)
C('C3', '10uF', '+5V', 'GND', (105, 8), group=G)
C('C4', '22uF', '+3V3', 'GND', (119, 8), group=G, volt='10V')

# ------------------------------------------------------------------ ESP32 DevKitC V4 (U1)
G = 'ESP32'
esp = {
    1: None, 2: None, 3: 'MPG_X_A', 4: 'MPG_X_B', 5: 'MPG_Y_A', 6: 'MPG_Y_B', 7: 'MPG_Z_A', 8: 'MPG_Z_B',
    9: 'ETH_INT', 10: 'ETH_CS', 11: 'ETH_SCLK', 12: 'ETH_MOSI', 13: None, 14: 'GND', 15: 'ETH_MISO',
    16: None, 17: None, 18: None, 19: '+5V',
    20: 'GND', 21: 'RS485_RO', 22: 'RS485_DE', 23: None, 24: None, 25: 'RS485_DI', 26: 'GND',
    27: 'SD_MISO', 28: 'SD_MOSI', 29: 'SD_SCK', 30: 'SD_CS', 31: 'ESP_TX_STM_RX', 32: 'STM_TX_ESP_RX',
    33: 'I2S_DATA', 34: 'I2S_WS', 35: 'I2S_BCK', 36: None, 37: None, 38: None}
P('U1', 'MillBoard:ESP32_DevKitC_V4', 'MillBoard:ESP32_DevKitC_V4_Socket', 'ESP32-DevKitC-V4',
  {str(k): v for k, v in esp.items()}, (143, FRONT_Y - 33), 90, mpn='ESP32-DevKitC-V4 + 2x PPTC191LFBN-RC (1x19 F hdr)',
  mfr='Espressif / Sullins', desc='ESP32 DevKitC V4 on 2x 1x19 2.54 mm female headers (25.4 mm rows)', group=G)
P('J12', 'Connector_Generic:Conn_01x03', 'Connector_PinHeader_2.54mm:PinHeader_1x03_P2.54mm_Vertical', 'BOOT SW',
  {'1': 'I2S_DATA', '2': 'I2S_WS', '3': 'GND'}, (126, 6), 90, mpn='PH1-03-UA', mfr='Adam Tech',
  desc='Boot/programming switch header (GPIO0, GPIO2, GND)', group=G)

# ------------------------------------------------------------------ Blue Pill (U2)
G = 'STM32'
bp = {i: None for i in range(1, 41)}
bp.update({4: 'LIM_Z_P_MCU', 5: 'LIM_Z_N_MCU', 6: 'STM_TX_ESP_RX', 7: 'ESP_TX_STM_RX', 8: 'LIM_Y_P_MCU',
           9: 'LIM_Y_N_MCU', 10: 'ESTOP_MCU', 13: 'LIM_X_P_MCU', 14: 'LIM_X_N_MCU', 15: 'AUX2_MCU',
           16: 'AUX1_MCU', 17: 'I2S_OE_N', 18: '+5V', 19: 'GND', 35: 'HOLDER_D2_MCU', 36: 'PROBE_D1_MCU',
           39: 'GND', 40: 'GND'})
P('U2', 'MillBoard:BluePill_STM32F103C8', 'MillBoard:BluePill_STM32F103C8_Socket', 'BluePill STM32F103C8',
  {str(k): v for k, v in bp.items()}, (40, FRONT_Y - 34), 90, mpn='STM32F103C8T6 Blue Pill + 2x PPTC201LFBN-RC (1x20 F hdr)',
  mfr='generic / Sullins', desc='Blue Pill on 2x 1x20 2.54 mm female headers (15.24 mm rows); firmware my-changes', group=G)

# ------------------------------------------------------------------ W5500 (U3), RJ45 facing the front edge
G = 'Ethernet'
P('U3', 'MillBoard:W5500_Mini', 'MillBoard:W5500_Mini_Socket', 'W5500 mini',
  {'1': 'GND', '2': 'GND', '3': 'ETH_MOSI', '4': 'ETH_SCLK', '5': 'ETH_CS', '6': 'ETH_INT', '7': 'GND',
   '8': '+3V3', '9': '+3V3', '10': None, '11': 'ETH_RST', '12': 'ETH_MISO'}, (174.66, FRONT_Y - 6.5), 180,
  mpn='W5500 mini module (WIZ850io pinout) + 2x PPTC061LFBN-RC', mfr='WIZnet-compatible / Sullins',
  desc='W5500 Ethernet module on 2x 1x6 female headers (20.32 mm rows), RJ45 at the front edge', group=G)
R('R2', '10k', 'ETH_RST', '+3V3', (158, FRONT_Y - 28.4), rot=0, group=G, desc='W5500 RST pull-up')
C('C7', '100nF', 'ETH_RST', 'GND', (162.5, FRONT_Y - 28.4), rot=0, group=G, desc='W5500 power-on reset delay')
C('C8', '100nF', '+3V3', 'GND', (167, FRONT_Y - 28.4), rot=0, group=G)
C('C9', '10uF', '+3V3', 'GND', (171.5, FRONT_Y - 28.4), rot=0, group=G)

# ------------------------------------------------------------------ microSD (J15), slot at the front edge
G = 'microSD'
P('J15', 'Connector:Micro_SD_Card', 'Connector_Card:microSD_HC_Wuerth_693072010801', 'microSD',
  {'1': 'SD_DAT2', '2': 'SD_CS', '3': 'SD_MOSI', '4': '+3V3', '5': 'SD_SCK', '6': 'GND', '7': 'SD_MISO',
   '8': 'SD_DAT1', 'SH': 'GND'}, (184.55, FRONT_Y - 8.2), 0, mpn='693072010801', mfr='Wurth Elektronik',
  desc='microSD push-push socket (SPI mode), card slot at the front edge', group=G)
for i, (ref, net, d) in enumerate((('R3', 'SD_CS', 'SD CS pull-up'), ('R4', 'SD_MISO', 'SD MISO/DAT0 pull-up'),
                                   ('R5', 'SD_DAT1', 'SD DAT1 pull-up'), ('R6', 'SD_DAT2', 'SD DAT2 pull-up'))):
    R(ref, '10k', net, '+3V3', (179 + i * 3.0, FRONT_Y - 22.5), group=G, desc=d)
C('C10', '100nF', '+3V3', 'GND', (191, FRONT_Y - 22.5), group=G)
C('C11', '10uF', '+3V3', 'GND', (194, FRONT_Y - 22.5), group=G)

# ------------------------------------------------------------------ 74AHCT595 + DB15 (U5, J10)
G = 'Step/Dir'
P('U5', '74xx:74AHCT595', 'Package_SO:SOIC-16_3.9x9.9mm_P1.27mm', '74AHCT595',
  {'14': 'I2S_DATA', '11': 'I2S_BCK', '12': 'I2S_WS', '10': '+5V', '13': 'I2S_OE_N', '16': '+5V', '8': 'GND',
   '9': None, '15': 'Z_STEP', '1': 'Z_DIR', '2': 'Y_STEP', '3': 'Y_DIR', '4': 'X_STEP', '5': 'X_DIR',
   '6': 'A_STEP', '7': 'A_DIR'}, (101, FRONT_Y - 22), 0, mpn='74AHCT595D,118', mfr='Nexperia',
  desc='8-bit shift register, TTL inputs, 5 V (I2SO step/dir)', group=G)
R('R7', '10k', 'I2S_OE_N', '+3V3', (107, FRONT_Y - 25), group=G, desc='/OE pull-up (outputs off until STM32 PB9 drives low)')
C('C12', '100nF', '+5V', 'GND', (107, FRONT_Y - 19.5), group=G)
P('J10', 'Connector:DE15_Socket_HighDensity_MountingHoles',
  'Connector_Dsub:DSUB-15-HD_Socket_Horizontal_P2.29x1.90mm_EdgePinOffset3.03mm_Housed_MountingHolesOffset4.94mm',
  'DB15 STEP/DIR',
  {'1': 'Z_STEP', '2': 'Z_DIR', '3': 'Y_STEP', '4': 'Y_DIR', '5': 'GND', '6': 'GND', '7': 'X_DIR', '8': 'GND',
   '9': 'GND', '10': 'GND', '11': 'ESTOP_5V_OUT', '12': 'GND', '13': 'X_STEP', '14': 'A_DIR', '15': 'A_STEP',
   'SH': 'GND'}, (105.25, FRONT_Y - 6.83), 0, mpn='HD15 female R/A PCB, 3.03 mm pin offset (verify vs footprint)',
  mfr='generic', desc='DE-15 (3-row DB15) female, right angle, board edge', group=G)

# ------------------------------------------------------------------ stacked USB-A harness jacks + protection
STACK_Y = FRONT_Y - 15.11      # stacked USB-A origin so the flange sits on the front edge
TVS_Y = FRONT_Y - 19.8
R_Y = FRONT_Y - 24.0
C_Y = FRONT_Y - 28.0
STACK_X = [36.4, 54.4, 72.4, 122.5, 140.5]   # pin-1 x of J1..J5
HARNESS = []                                 # (ref, cx, port A (title, labels), port B (title, labels))

rn = [8]
cn = [13]
un = [6]


def nxt(lst, prefix):
    r = '%s%d' % (prefix, lst[0]); lst[0] += 1
    return r


def stack(ref, x0, a, b, group):
    """a/b = (title, [net1..net4], [labels]) for port A (pins 1-4) and port B (pins 5-8)."""
    pins = {'SH': 'GND'}
    for i in range(4):
        pins[str(1 + i)] = a[1][i]
        pins[str(5 + i)] = b[1][i]
    P(ref, 'MillBoard:USB_A_Stacked_Harness', USBA2, '%s / %s' % (a[0], b[0]), pins, (x0, STACK_Y), 0,
      mpn='61400826021', mfr='Wurth Elektronik',
      desc='Dual stacked USB-A R/A THT used as field-harness connectors (A: %s, B: %s)' % (a[0], b[0]), group=group)
    HARNESS.append((ref, x0 + 3.5, (a[0], a[2]), (b[0], b[2])))


def protect(x0, chans, rval, cval, group, sm712=False):
    """chans: list of (raw_net, mcu_net) for up to 4 lines -> one TPD4E1U06 + R/C per line."""
    cx = x0 + 3.5
    io = {}
    for k, (raw, mcu) in enumerate(chans):
        io[k + 1] = raw
        col = cx + (-5.25, -1.75, 1.75, 5.25)[k]
        R(nxt(rn, 'R'), rval, raw, mcu, (col, R_Y), rot=90, group=group, desc='Series protection resistor')
        C(nxt(cn, 'C'), cval, mcu, 'GND', (col, C_Y), rot=90, group=group, desc='Input filter capacitor (MCU side)')
    tx = cx - 3.0 if sm712 else cx
    P(nxt(un, 'U'), 'MillBoard:TPD4E1U06', SOT236, 'TPD4E1U06',
      {'1': io.get(1), '3': io.get(2), '4': io.get(3), '6': io.get(4), '2': 'GND', '5': 'GND'},
      (tx, TVS_Y), 0, mpn='TPD4E1U06DBVR', mfr='Texas Instruments', desc='4-ch ESD/TVS array at connector',
      group=group)


G = 'Limits'
stack('J1', STACK_X[0], ('X LIMITS', ['+3V3_FIELD', 'LIM_X_N', 'LIM_X_P', 'GND'], ['3V3', 'LIM-', 'LIM+', 'GND']),
      ('Y LIMITS', ['+3V3_FIELD', 'LIM_Y_N', 'LIM_Y_P', 'GND'], ['3V3', 'LIM-', 'LIM+', 'GND']), G)
protect(STACK_X[0], [('LIM_X_N', 'LIM_X_N_MCU'), ('LIM_X_P', 'LIM_X_P_MCU'),
                     ('LIM_Y_N', 'LIM_Y_N_MCU'), ('LIM_Y_P', 'LIM_Y_P_MCU')], '4.7k', '100nF', G)
G = 'Z limits + E-Stop'
stack('J2', STACK_X[1], ('Z LIMITS', ['+3V3_FIELD', 'LIM_Z_N', 'LIM_Z_P', 'GND'], ['3V3', 'LIM-', 'LIM+', 'GND']),
      ('E-STOP', ['+3V3_FIELD', '+5V', 'ESTOP_5V_OUT', 'GND'], ['3V3', '5V IN', '5V OUT', 'GND']), G)
protect(STACK_X[1], [('LIM_Z_N', 'LIM_Z_N_MCU'), ('LIM_Z_P', 'LIM_Z_P_MCU'), ('ESTOP_5V_OUT', 'ESTOP_MCU')],
        '4.7k', '100nF', G)
G = 'Probe + AUX'
stack('J3', STACK_X[2], ('PROBE', ['+5V', 'GND', 'PROBE_D1', 'HOLDER_D2'], ['5V', 'GND', 'D1', 'D2']),
      ('AUX', ['+3V3_FIELD', 'AUX1', 'AUX2', 'GND'], ['3V3', 'IO1', 'IO2', 'GND']), G)
protect(STACK_X[2], [('PROBE_D1', 'PROBE_D1_MCU'), ('HOLDER_D2', 'HOLDER_D2_MCU'),
                     ('AUX1', 'AUX1_MCU'), ('AUX2', 'AUX2_MCU')], '4.7k', '100nF', G)
G = 'MPG X/Y'
stack('J4', STACK_X[3], ('MPG X', ['+3V3_FIELD', 'MPG_X_A_IN', 'MPG_X_B_IN', 'GND'], ['3V3', 'A', 'B', 'GND']),
      ('MPG Y', ['+3V3_FIELD', 'MPG_Y_A_IN', 'MPG_Y_B_IN', 'GND'], ['3V3', 'A', 'B', 'GND']), G)
protect(STACK_X[3], [('MPG_X_A_IN', 'MPG_X_A'), ('MPG_X_B_IN', 'MPG_X_B'),
                     ('MPG_Y_A_IN', 'MPG_Y_A'), ('MPG_Y_B_IN', 'MPG_Y_B')], '220', '1nF', G)
G = 'MPG Z + RS-485'
stack('J5', STACK_X[4], ('MPG Z', ['+3V3_FIELD', 'MPG_Z_A_IN', 'MPG_Z_B_IN', 'GND'], ['3V3', 'A', 'B', 'GND']),
      ('VFD RS-485', ['+3V3_FIELD', 'RS485_A', 'RS485_B', 'GND'], ['3V3', 'A', 'B', 'GND']), G)
protect(STACK_X[4], [('MPG_Z_A_IN', 'MPG_Z_A'), ('MPG_Z_B_IN', 'MPG_Z_B')], '220', '1nF', G, sm712=True)
cx = STACK_X[4] + 3.5
P('D2', 'Diode:SM712_SOT23', 'Package_TO_SOT_SMD:SOT-23', 'SM712', {'1': 'RS485_A', '2': 'RS485_B', '3': 'GND'},
  (cx + 3.5, TVS_Y), 0, mpn='SM712-02HTG', mfr='Bourns', desc='RS-485 TVS (-7/+12 V)', group=G)
P(nxt(un, 'U'), 'Interface_UART:MAX3485', 'Package_SO:SOIC-8_3.9x4.9mm_P1.27mm', 'MAX3485',
  {'1': 'RS485_RO', '2': 'RS485_DE', '3': 'RS485_DE', '4': 'RS485_DI', '5': 'GND', '6': 'RS485_A',
   '7': 'RS485_B', '8': '+3V3'}, (126, FRONT_Y - 41), 0, mpn='MAX3485ESA+', mfr='Analog Devices',
  desc='3.3 V RS-485 transceiver, SOIC-8 (MAX485 pin-compatible)', group=G)
for ref_, val, n1, n2, xy, rot, dnp, d in (
        (nxt(rn, 'R'), '120', 'RS485_A', 'RS485_B', (cx + 1.75, R_Y), 90, True, 'RS-485 120R termination (DNP = unterminated)'),
        (nxt(rn, 'R'), '680', '+3V3', 'RS485_A', (cx + 5.25, R_Y), 90, True, 'RS-485 fail-safe bias A (DNP)'),
        (nxt(rn, 'R'), '680', 'RS485_B', 'GND', (cx + 5.25, C_Y), 90, True, 'RS-485 fail-safe bias B (DNP)'),
        (nxt(rn, 'R'), '10k', 'RS485_DE', 'GND', (121, FRONT_Y - 46), 90, False, 'DE/RE pull-down (driver off at boot)')):
    R(ref_, val, n1, n2, xy, rot=rot, dnp=dnp, group=G, desc=d)
C(nxt(cn, 'C'), '100nF', '+3V3', 'GND', (131, FRONT_Y - 46), rot=90, group=G)

# ------------------------------------------------------------------ mounting holes
for i, (x, y) in enumerate(((5, 5), (BOARD_W - 5, 5), (5, BOARD_H - 5), (BOARD_W - 3.8, BOARD_H - 5))):
    P('H%d' % (i + 1), 'Mechanical:MountingHole', 'MountingHole:MountingHole_3.2mm_M3', 'M3', {}, (x, y), 0,
      mpn='M3 mounting hole', mfr='-', desc='M3 mounting hole (NPTH)', group='Mechanical')


def nets():
    s = set()
    for p in PARTS:
        for n in p['pins'].values():
            if n:
                s.add(n)
    return sorted(s)


POWER_NETS = {'+5V': 0.8, 'VIN_5V': 1.0, '5V_FUSED': 1.0, '+3V3': 0.6, '+3V3_FIELD': 0.6, '3V3_BOX': 0.6,
              'VIN_12V': 0.6, '+12V': 0.6, 'GND': 0.8}

if __name__ == '__main__':
    import collections
    print(len(PARTS), 'parts', len(nets()), 'nets')
    cnt = collections.Counter()
    for p in PARTS:
        for n in p['pins'].values():
            if n:
                cnt[n] += 1
    for n in nets():
        if cnt[n] < 2:
            print('single-pin net', n)
