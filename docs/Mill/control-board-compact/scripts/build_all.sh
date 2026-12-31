#!/bin/zsh
# Full regeneration pipeline for the Mill Control Board.
# Requires: KiCad 10 (kicad-cli + bundled python), Java 21+, Freerouting jar.
set -e
cd "$(dirname "$0")/.."
KP=/Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/Current/bin/python3
FR=${FREEROUTING_JAR:-$HOME/.cache/gemcad/freerouting/freerouting-2.6.0.jar}
N=mill-control-board-compact

$KP scripts/gen_lib.py
$KP scripts/gen_project.py
$KP scripts/gen_sch.py
kicad-cli sch erc --severity-all -o reports/erc.rpt $N.kicad_sch
$KP scripts/gen_pcb.py 2>&1 | grep -v "assert\|^$"
mkdir -p route
cp $N.dsn route/
(cd route && java -Djava.awt.headless=true -jar $FR -de $N.dsn -do $N.ses -mp ${PASSES:-40} > freerouting.log 2>&1)
grep -E "Auto-routing stage completed|incomplete" route/freerouting.log | tail -2
$KP scripts/finish_pcb.py 2>&1 | grep -v "assert\|^$"
kicad-cli pcb drc --severity-all --schematic-parity --refill-zones -o reports/drc.rpt $N.kicad_pcb
kicad-cli pcb drc --format json --severity-all --schematic-parity --refill-zones -o reports/drc.json $N.kicad_pcb > /dev/null

# fabrication outputs
rm -rf fab/gerbers && mkdir -p fab/gerbers
kicad-cli pcb export gerbers -o fab/gerbers/ --layers F.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts $N.kicad_pcb
kicad-cli pcb export drill -o fab/gerbers/ --format excellon --generate-map --map-format gerberx2 $N.kicad_pcb
rm -f fab/$N-gerbers.zip && (cd fab/gerbers && zip -q ../$N-gerbers.zip *)
kicad-cli sch export bom -o fab/$N-bom.csv \
  --fields 'Reference,Value,Footprint,MPN,Manufacturer,Description,${QUANTITY},${DNP}' \
  --labels 'Refs,Value,Footprint,MPN,Manufacturer,Description,Qty,DNP' \
  --group-by 'Value,Footprint,MPN,${DNP}' --ref-range-delimiter '' $N.kicad_sch
kicad-cli sch export pdf -o fab/$N-schematic.pdf $N.kicad_sch
kicad-cli pcb export pos -o fab/$N-pos.csv --format csv --units mm $N.kicad_pcb
mkdir -p renders
kicad-cli pcb render --side top --quality high --width 3200 --height 1900 -o renders/$N-top.png $N.kicad_pcb
kicad-cli pcb render --side bottom --quality high --width 3200 --height 1900 -o renders/$N-bottom.png $N.kicad_pcb
kicad-cli pcb render --side top --quality high --width 3200 --height 1900 --rotate '-40,0,20' --perspective -o renders/$N-iso.png $N.kicad_pcb
echo done
