# cad/vendor downloads log

Every file fetched from the internet into `cad/vendor/` must be logged here (url, size, license note), per the
DOWNLOAD APPROVAL rule in `cad/src/spec.py`.

## 2026-11-22 realistic-models stream (parts_lib.py / render_real.py)

**No files were downloaded in this stream.** The download step was held: downloading needs the user's own explicit go-ahead
in chat per file, and the only user message relayed to this run did not give it (a team note inside spec.py and the
workflow's task text do not count as that go-ahead). Every part below was instead modelled in CadQuery from datasheet or
catalogue dimensions (`cad/src/parts_lib.py`), and the pre-existing vendor STEPs already in this folder were reused.

Candidate public sources to fetch once approved (STEP preferred, no login). None checked, so availability and licenses are unconfirmed:
| part | candidate source |
|---|---|
| ESP32-DevKitC V4 | Espressif KiCad/3D libraries |
| TMC2209 StepStick | BIGTREETECH GitHub (BIGTREETECH-TMC2209-V1.2 hardware folder) |
| XT60, ATC fuse holder, ISO relay + socket, 22 mm e-stop | KiCad packages3D or manufacturer pages |
| DSS-M15S / SER0044, MG90S, C270, 38 mm M12 board cam | GrabCAD community models (login required - skip) or vendor pages |
| RPLIDAR C1 | Slamtec download page (blocked before); mirrors on GitHub (e.g. ROS description packages) |
| 2 in caster, GT2 pulley/idler, coupler, KFL08, 608, V-wheel | OpenBuilds part library |

## Pre-existing files (fetched by earlier streams, before this log existed; sizes from `ls -l`)
Source URL and license were NOT recorded by those streams and were not verified here; the names suggest Adafruit's CAD
parts library and Pololu product pages. Fill in url + license before any redistribution.
| file | size (bytes) | url / license |
|---|---|---|
| adafruit_3190_drv8871.step | 870028 | unrecorded |
| adafruit_324_nema17.step | 1175898 | unrecorded |
| adafruit_4754_bno085.step | 1585999 | unrecorded |
| adafruit_3538_amg8833.step | 75023 | unrecorded (part removed from design) |
| adafruit_5396_vl53l4cd.step | 821663 | unrecorded (part removed from design) |
| pololu_ball_caster_1in.step | 2021879 | unrecorded |
| pololu_hub_6mm_m3.step | 1488627 | unrecorded |
| pololu-wheel-90x10mm-white.step | 2705078 | unrecorded |
| 37d-gearmotor-100-131-150-encoder.step | 3621349 | unrecorded |
| 37d-gearmotor-50-70-encoder.step | 3621312 | unrecorded |
