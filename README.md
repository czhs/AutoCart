# AutoCart

Indoor mobile manipulator for Build18: drives to a shelf, picks items with an SO-ARM100, and carries them in a basket.

## Status: not frozen, read before building

| Area | State |
|---|---|
| Electronics (rev C8) and firmware | Wiring check 0 failures, 77/77 native tests at the last run. Not yet built on hardware. |
| Base, drive | Design stable. `base.step` predates the latest cleanup. |
| Mast, TR8x8 lift | Scripts are current. **`mast.step` and the mast report are stale** (last full export 2026-11-22). Cut the screw to 780 mm. |
| Arm platform and basket | **Open decision, do not print yet.** Today's arm cannot pick from the basket floor or a 25-50 mm shelf. Options below. |
| Camera head | Open: fixed head or pan servo (`cad/out/simplify/`). |
| Software | **The SO-100 cannot complete an order yet**: shelf docking is unwritten (Nav2 parks about 70 mm wide; the arm needs about +/-7 mm). |

Open arm-platform options (mostly box-model results):
- `cad/out/floor_reach/SUMMARY.md` - 180 mm drop hanger
- `cad/out/bimanual/CONCEPT.md` - twin-rail lift, basket rides with the arm
- `cad/out/basket_feet/REPORT.md` - raised basket
- `cad/out/simplify/SUMMARY.md` - low fixed arm

Motor constants are estimates until the bench tests in `plan/build_plan.md`. Some documents still mention the dropped elbow arm, TR8x2 screw or lift brake. Newest wins: the last blocks of `cad/src/spec.py`, then rev C8 at the top of `elec/electrical_design.md`.

## Where things are

| Folder | Contents |
|---|---|
| `cad/out/*.step` | CAD assemblies. `arm_so100.step` is the current arm; `AutoCart_default.step` and `arm.step` are the old elbow robot, for reference only |
| `cad/out/stl/` | Print files. `arm__*` is the dropped elbow arm; check the open decisions before printing arm, stage, head or basket parts |
| `cad/out/web_so100/` | GLB parts of the SO-100 robot |
| `cad/src/` | CadQuery sources; `spec.py` is the master spec and decision log |
| `elec/` | Start with `BUILD_GUIDE.md`; wiring table, pin map, wiring checker |
| `fw/` | ESP32 firmware (PlatformIO) |
| `sw/` | ROS 2 Humble workspace; `CONTRACT.md` defines interfaces, `constants.yaml` the shared numbers |
| `sim/` | MuJoCo models, harness and reports |
| `plan/` | `build_plan.md`, `MECH_BUILD_GUIDE.md` |
| [`AutoCart Parts List.xlsx`](AutoCart%20Parts%20List.xlsx) | Frozen Build18 order, team purchases, and parts to confirm you own |
| `sheet/` | Parts list data; rebuild the spreadsheet with `python3 sheet/build_team_sheet.py` |

## Common commands

```bash
python3 elec/erc/erc.py
cd fw && pio test -e native
cd fw && pio run -e esp32 -t upload
python3 sw/tools/gen_constants.py --check
```

Run CAD scripts from `cad/` (`python3 src/mast.py`). Some need vendor STEP files that are not redistributed here: download them from Pololu and Adafruit into `cad/vendor/` using the names in `cad/vendor/DOWNLOADS.md`.

## Working together

Use a branch per module and open a pull request. Keep names, emails, order details and credentials out of this repo: it is public. People appear by role only.

## Third-party material

SO-ARM100 files: Apache-2.0, licence files included next to them. Assemblies contain geometry derived from Pololu and Adafruit vendor models; check the makers' terms before reusing those parts. No licence has been chosen for AutoCart's own files yet.
