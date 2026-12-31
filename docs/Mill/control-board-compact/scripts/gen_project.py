"""Write .kicad_pro (design rules, net classes) and project lib tables."""
import json, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import design
from libs import PROJ

NAME = 'mill-control-board-compact'
POWER = sorted(n for n in design.POWER_NETS if n != 'GND')

pro = {
    "meta": {"filename": NAME + ".kicad_pro", "version": 3},
    "board": {
        "design_settings": {
            "defaults": {"board_outline_line_width": 0.1, "copper_line_width": 0.2, "copper_text_size_h": 1.5,
                         "copper_text_size_v": 1.5, "copper_text_thickness": 0.3, "silk_line_width": 0.15,
                         "silk_text_size_h": 1.0, "silk_text_size_v": 1.0, "silk_text_thickness": 0.15},
            "rules": {"min_clearance": 0.2, "min_connection": 0.0, "min_copper_edge_clearance": 0.3,
                      "min_hole_clearance": 0.25, "min_hole_to_hole": 0.25, "min_microvia_diameter": 0.2,
                      "min_microvia_drill": 0.1, "min_resolved_spokes": 1, "min_silk_clearance": 0.0,
                      "min_text_height": 0.8, "min_text_thickness": 0.08, "min_through_hole_diameter": 0.3,
                      "min_track_width": 0.15, "min_via_annular_width": 0.13, "min_via_diameter": 0.6,
                      "solder_mask_to_copper_clearance": 0.0, "use_height_for_length_calcs": True},
            "track_widths": [0.0, 0.25, 0.4, 0.6, 0.8, 1.0],
            "via_dimensions": [{"diameter": 0.0, "drill": 0.0}, {"diameter": 0.6, "drill": 0.3},
                               {"diameter": 0.8, "drill": 0.4}],
            "rule_severities": {"silk_overlap": "warning", "silk_over_copper": "warning",
                                "silk_edge_clearance": "warning", "text_height": "warning",
                                "lib_footprint_issues": "warning", "lib_footprint_mismatch": "warning",
                                "courtyards_overlap": "error", "footprint_type_mismatch": "ignore",
                                "missing_courtyard": "ignore"},
        },
    },
    "net_settings": {
        "classes": [
            {"name": "Default", "clearance": 0.2, "track_width": 0.25, "via_diameter": 0.6, "via_drill": 0.3,
             "diff_pair_gap": 0.25, "diff_pair_width": 0.2, "microvia_diameter": 0.3, "microvia_drill": 0.1,
             "wire_width": 6, "bus_width": 12, "line_style": 0, "pcb_color": "rgba(0, 0, 0, 0.000)",
             "schematic_color": "rgba(0, 0, 0, 0.000)", "priority": 2147483647},
            {"name": "Power", "clearance": 0.2, "track_width": 0.8, "via_diameter": 0.8, "via_drill": 0.4,
             "diff_pair_gap": 0.25, "diff_pair_width": 0.2, "microvia_diameter": 0.3, "microvia_drill": 0.1,
             "wire_width": 6, "bus_width": 12, "line_style": 0, "pcb_color": "rgba(0, 0, 0, 0.000)",
             "schematic_color": "rgba(0, 0, 0, 0.000)", "priority": 0},
            {"name": "GND", "clearance": 0.2, "track_width": 0.6, "via_diameter": 0.8, "via_drill": 0.4,
             "diff_pair_gap": 0.25, "diff_pair_width": 0.2, "microvia_diameter": 0.3, "microvia_drill": 0.1,
             "wire_width": 6, "bus_width": 12, "line_style": 0, "pcb_color": "rgba(0, 0, 0, 0.000)",
             "schematic_color": "rgba(0, 0, 0, 0.000)", "priority": 1},
        ],
        "netclass_patterns": [{"netclass": "Power", "pattern": n} for n in POWER] +
                             [{"netclass": "GND", "pattern": "GND"}],
        "meta": {"version": 4},
    },
    "schematic": {"meta": {"version": 1}},
    "sheets": [["", "Root"]],
}
json.dump(pro, open(os.path.join(PROJ, NAME + '.kicad_pro'), 'w'), indent=2)

# lib tables: project library + every stock library used (so kicad-cli works without a global table)
syms, fps = {'MillBoard'}, {'MillBoard'}
for p in design.PARTS:
    syms.add(p['lib_id'].split(':')[0])
    fps.add(p['fp'].split(':')[0])
syms.add('power')
with open(os.path.join(PROJ, 'sym-lib-table'), 'w') as f:
    f.write('(sym_lib_table\n  (version 7)\n')
    for s in sorted(syms):
        uri = '${KIPRJMOD}/lib/MillBoard.kicad_sym' if s == 'MillBoard' else '${KICAD10_SYMBOL_DIR}/%s.kicad_sym' % s
        f.write('  (lib (name "%s")(type "KiCad")(uri "%s")(options "")(descr ""))\n' % (s, uri))
    f.write(')\n')
with open(os.path.join(PROJ, 'fp-lib-table'), 'w') as f:
    f.write('(fp_lib_table\n  (version 7)\n')
    for s in sorted(fps):
        uri = '${KIPRJMOD}/lib/MillBoard.pretty' if s == 'MillBoard' else '${KICAD10_FOOTPRINT_DIR}/%s.pretty' % s
        f.write('  (lib (name "%s")(type "KiCad")(uri "%s")(options "")(descr ""))\n' % (s, uri))
    f.write(')\n')
print('project files written')
