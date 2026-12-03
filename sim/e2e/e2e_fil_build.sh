#!/bin/bash
# Firmware-in-the-loop with ONE set of interface constants: build a SCRATCH copy of fw/ whose params.h takes ARM_MAX and
# GRIP_GAP_MAX from sim/e2e/limits.yaml (the values the bridge, mission and sim get from e2e.launch.py). The real fw/
# tree is not touched: this proves the change request closes the FIL loop before anyone edits params.h.
#   e2e_fil_build.sh <fw src dir> <scratch dir> <limits.yaml>   -> <scratch dir>/.pio/build/native/program
set -euo pipefail
SRC=$1; DST=$2; LIM=$3
mkdir -p "$DST"
rsync -a --exclude .pio "$SRC"/ "$DST"/
arm=$(python3 -c "import yaml;print(yaml.safe_load(open('$LIM'))['arm_max'])")
gap=$(python3 -c "import yaml;print(yaml.safe_load(open('$LIM'))['grip_gap_max'])")
P="$DST/lib/core/src/params.h"
sed -i -E "s/^(constexpr float ARM_MAX = )[0-9.]+f;/\1${arm}f;/" "$P"
sed -i -E "s/^(constexpr float GRIP_GAP_MAX = )[0-9.]+f;/\1${gap}f;/" "$P"
grep -n "ARM_MAX =\|GRIP_GAP_MAX =\|LIFT_VMAX_CAP =" "$P"
cd "$DST" && nice -n 10 pio run -e native -s
ls -la "$DST/.pio/build/native/program"
