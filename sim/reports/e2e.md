# AutoCart digital twin: end-to-end results (revision 2, rev3 twin, 2026-11-22)

**Headline: 6/6 software scenarios pass on the emulator with the rev3 twin in the nominal world; firmware-in-the-loop
is still PARTIAL.**

- **Monte Carlo:** the full 3-item order passes 23 of 30 runs (77 %, 95 % CI 59-88 %). That is **below the 90 %
  demo-ready target**. Every failure is an item lost from the basket after a good pick. Across all scenarios, 154 of
  155 picks succeeded, with no failure in navigation, perception or grasping.
- **Firmware-in-the-loop:** the order now runs end to end through the real firmware: homing, CONFIG, ARM, Nav2
  driving through the firmware's wheel loop, LOOK, LIFT, REACH and GRIP. Every grasp VERIFY still reports "empty",
  because the firmware's SIL interface carries no gripper feedback.

This is a software-integration result. It is **not** hardware sign-off: see "Not validated by this twin" below.

## What changed since revision 1 (guide review)

| Area | Revision 1 | Revision 2 (this report) |
|---|---|---|
| Robot | rev2 inline robot: prismatic arm, two symmetric sliders, lift = stiff servo that cannot drift | **rev3** (`sim/e2e/e2e_rev3.py`): TR8x2 lift (thrust cap 170 N, no gravity compensation), 500 mm spine (CAD box), arm belt cap 8 N, **one fixed + one driven jaw** (CAD arm REV4, gap 0..0.107), **elbow stand-in** (130 mm forearm, 180 deg, hanging 60 mm under the carriage) |
| E-stop | lift held by a kp 60000 position servo | relay cuts lift / arm / gripper / elbow actuators (elec rev C2). The lift is then held only by the screw self-lock model: friction = k_lock x load, k_lock = mu sec15deg / tan(lead angle), mu sampled 0.10..0.20 (k_lock 1.14..2.28) |
| Interface constants | three gripper gaps (0.110 / 0.107 / 0.074), two ARM_MAX | **one file** `sim/e2e/limits.yaml` -> sim, emulator, generated bridge yaml, mission params; FIL builds a scratch firmware from the same file (`e2e_fil_build.sh`) |
| Reliability | 15/15 = 3 repeats of 5 deterministic scripts | Monte Carlo (`e2e_run.py --seed`, `mc_batch.py`, `mc_summary.py`): item, tag, start pose, wheel, friction, lidar, camera perturbations; 0.5 kg item on the high shelf in every full order |
| Person safety | ideal ground-truth distance only | ideal, **lag** (250 ms latency + 50 mm noise) and **off** (no detector: lidar only) |
| Elbow | not tested | phase-driven stand-in in every run + `elbow_sweep.py` (swing clearance on the CAD model at every lift / arm / angle) |

## Results, nominal world (run nom9; videos in `sim/videos/`, data in `sim/reports/e2e_data/nominal/`)

Real-time factor 1.00 in every run (7 stacks in parallel). Sim seconds = wall seconds.

| # | Scenario | Result | Order time (sim s) | What happened |
|---|---|---|---|---|
| 0 | **Map the store** (slam_toolbox mapping, teleop route, save map) | **PASS** | 137 s drive | Pose graph + pgm/yaml saved; map vs true pose at the dock 10 mm / 0.001 rad. The MC and scenario runs localize on `map1` (same world, same lidar; the map does not depend on the arm). |
| 1 | **Full 3-item order across both shelf heights** (A low soup can, A high juice can, B low tea box) | **PASS** | **200.9** | 3/3 picked and in the basket (elbow flips each item over the basket). Per item 52.9 / 68.1 / 46.9 s. Grip lateral error vs the open-gap aim: -0.4 mm mean, 1.1 mm max. Home error 0.116 m / 0.069 rad. |
| 2 | **Person steps in front** (1.1 m ahead at 0.30 m/s on the way to shelf B), ideal detector | **PASS** | 155.6 | SLOW 0.43 s after the person entered 1.5 m (0.297 -> 0.12 m/s); HOLD, stopped 0.42 s after 0.6 m; closest 0.584 m; resumed at 0.30 m/s and picked the B-high snack box. |
| 2b | Person, **detector with 250 ms latency + noise** | **PASS** | 152.2 | SLOW after 0.85 s (twice the ideal); Nav2 steered so the person never came inside 0.6 m (closest 0.608 m). |
| 2c | Person, **no detector (lidar only)** | **FAIL (finding)** | 158.1 | Lidar `obstacle_near` (0.6 m, all-round) gave SLOW only 1.17 s after the person entered 1.5 m, and nothing ever HOLDs: the robot passed the person at **0.29 m/s at 0.537 m**. No contact only because Nav2 steered around. |
| 3 | **E-stop mid-pick** (pressed in REACH at the high shelf, lift 0.94, held 8 s) | **PASS** | 205.5 | Wheels, servos, steppers and elbow limp for the whole press, base speed 0. Lift drift 0.0 mm (k_lock 1.71, i.e. mu 0.15 assumed); arm moved 1.6 mm on its detent. PAUSED (estop); one Resume re-armed and re-homed the arm (4.2 s); the mission then **lowered to travel height to re-LOOK** (fix 12), lifted again and picked the item. |
| 4 | **Missed grasp + retry** (item knocked 0.15 m aside as the gripper closes, put back) | **PASS** | 85.4 | VERIFY "grip check failed" on attempt 1/2, reopen, back off, re-align, attempt 2 verified; item in the basket. |
| 5 | **Item not found** (tag 5 does not exist, then the B-high snack box) | **PASS** | 145.2 | First item skipped `tag_not_found` after 3 pans (38.9 s); snack box picked; `completed`, 1 picked / 1 skipped. |
| 6 | **Firmware-in-the-loop** (native firmware built with limits.yaml, full order) | **PARTIAL** | 230.8 (completed) | HELLO arm_max 0.339, CONFIG 19 keys accepted, ARM, arm-then-lift homing, gripper calibration OK (was: every gripper move timed out). Nav2 drove through the firmware's wheel PI loop; LOOK, LIFT (firmware cap 15 mm/s: 33.8 s for the high shelf), REACH, GRIP all ran. **VERIFY = "empty" for all 3 items**: the SIL SensPkt has no measured gap / object, so the firmware's ideal servo closes to 0 through the item. Needs the fw change request below. |

### Reliability (Monte Carlo, run mc2, `sim/reports/e2e_data/mc/`)

Every run draws its own world and robot errors (`e2e_run.py --seed`; draw saved as `pert.json` next to each result):
item lateral +-20 mm / depth +-15 mm / box yaw +-15 deg, shelf tag +-5 mm / +-3 deg (the targets yaml stays nominal),
start pose +-50 mm / +-5 deg, wheel radius and track +-2 %, wheel mu 0.7-1.2, finger pad mu 0.6-1.2, item mu 0.3-0.6,
screw mu 0.10-0.20, lidar dropout 0-5 %, camera gain 0.7-1.3 / blur 0-1.5 px / noise 2-8 of 255. Every full order
carries a **0.5 kg** juice can on the high shelf (LOAD_REQ). 7 stacks in parallel (5 for the reruns), nice 10.

**The machine was shared**: another user's compile jobs pushed the load to 40-66 on 32 cores and some runs fell to
0.4-0.6 x real time. Such runs are reported but counted separately ("RTF >= 0.9" column); 3 e-stop runs failed
`tag_not_found` only at RTF 0.52-0.56 (the r5 failure mode of revision 1: the LOOK times out while the camera and
detector starve), so the e-stop set was rerun (mc3). Python nodes spend much of their CPU on the sim's 500 Hz
`/clock` (the mission node used ~60 % of a core): a sim-only cost.

| scenario | runs | pass | rate (95 % CI) | runs at RTF >= 0.9: pass / n | failed checks | item outcomes | order s median [min-max] | grip lateral error mm: mean / sd / max abs (p95) | loc err max m |
|---|---|---|---|---|---|---|---|---|---|
| full_order (mc2) | 30 | 23 | **77 %** (59-88 %) | 15 / 19 | all_in_basket 7 | **picked 90 / 90** | 201 [198-208] | 0.1 / 10.5 / 19.6 (17.4) | 0.261 (one transient; typical 0.04) |
| estop (mc3 rerun) | 15 | 15 | 100 % (80-100 %) | 6 / 6 | - | picked 15 / 15 | 204 [201-212] | -0.5 / 10.6 / 23.0 | 0.044 |
| missed_grasp (mc2) | 15 | 14 | 93 % (70-99 %) | 14 / 15 | retried, picked, in_basket (1 run) | picked 14, skipped/misaligned 1 | 85 [80-88] | -1.3 / 7.5 / 15.6 (knock excluded) | 0.045 |
| not_found (mc2) | 10 | 10 | 100 % (72-100 %) | 10 / 10 | - | ghost skipped 10, picked 10 | 145 [144-148] | -2.6 / 8.1 / 16.0 | 0.046 |
| person, ideal detector (mc2) | 15 | 15 | 100 % (80-100 %) | 15 / 15 | - | picked 15 | 154 [151-158] | 0.1 / 9.9 / 18.9 | 0.045 |
| person, detector lag + noise (mc2) | 5 | 5 | 100 % (57-100 %) | 5 / 5 | - | picked 5 | 152 [150-153] | -4.4 / 6.6 / 13.7 | 0.048 |
| person, no detector / lidar only (mc2) | 5 | **0** | 0 % (0-43 %) | 0 / 5 | slowed 5, stopped 5 | picked 5 | 168 [154-170] | -3.3 / 5.7 / 11.0 | 0.046 |
| e-stop, first set (mc2, superseded) | 15 | 10 | 67 % | 0 / 1 | not pressed 5 (harness trigger), tag_not_found 3 (all at RTF 0.5) | | | | |

**Picking is robust in the twin; the basket is not.** 154 of 155 picks succeeded across all scenarios (the one miss:
a missed-grasp retry where the legacy gripper-ToF lateral re-align moved the base the wrong way, `misaligned`). The
lateral error of the item at the moment the jaws close has sd 10 mm and max 23 mm, inside the +-28 mm capture of a
0.107 m gap aimed at its centre. **All 7 full-order failures are items lost from the basket after a good pick**
(`e2e_data/mc/mc2/basket_loss.txt`): 4 x the third item (tea box) landed on the pile of the first two at the single
drop point and toppled over the 90 mm basket wall; 1 x the 0.5 kg can bounced out when dropped onto the soup can;
2 x the 0.5 kg can was knocked off the pile by the elbow swinging out at drop_lift for the next item.

**A/B test of the swing rule** (mc4, `limits_swing_high.yaml`: the elbow swings out only with the lift >= 0.42 m,
seeds 0-14, 14 runs, but all at RTF 0.44-0.9 because of the external load, so indicative only): swing knock-outs
2 -> 0, but the pile still loses items: 3 topples at DROP, 1 item fell off the pile while driving, 1 item stayed on
the robot above the basket: 9 / 14 pass (seeds 0-14 in mc2: 12 / 15). **The fix is the drop, not the swing:**
spread the drop points along the basket (arm 0 / 0.06 / 0.12 m at 180 deg -> 3 spots 60 mm apart) and give the
basket taller walls (>= 120 mm) or dividers. Both are cheap; the twin should then be rerun to show >= 90 %.

Revision 1's reliability claim (15/15) does not carry over: the rev3 geometry needed five geometry / interface
changes before it picked at all (findings 1-5), and the remaining gap to 90 % is basket handling.

### Timings (nominal run, sim s) = the demo time budget

| Phase | Typical | Note |
|---|---|---|
| Stack ready (launch -> Nav2 active + map pose + mission) | 11-12 s wall | |
| NAVIGATE dock -> shelf A (2 legs, ~1.9 m) | 25-28 s | 0.30 m/s cruise; with a person in the way 45-52 s |
| LOOK (pan, tag median, base nudge) | 5-7 s | |
| LIFT / LOWER to and from the high board (0.35 <-> 0.94, elbow lift values) | **30 s each at 20 mm/s** (33.8 s at the firmware's 15 mm/s cap) | 60 of the 68 s high-shelf pick |
| LIFT / LOWER at the low board | 5-7 s | |
| REACH + ALIGN + GRIP + VERIFY + RETRACT + DROP | 7-8 s | elbow flips during LIFT and LOWER (<= 0.7 s, hidden) |
| E-stop recovery at the high shelf (release -> picking again) | 4.2 s re-arm + ~60 s lower / re-LOOK / re-lift | fix 12: the spine blocks the camera at shelf height |
| Item not found | 38.9 s | |

## The rev3 twin: what it found (new findings)

1. **TCP convention drift (mission `insert`).** rev2 sim/mission: TCP = fingertips, `insert +0.02` drives the TCP
   20 mm *past* the item centre. CAD arm REV4: TCP = palm face, the 95 mm fingers reach 80 mm *beyond* it. With
   `insert +0.02` the palm hit the item and pushed it 25 mm deeper (first rev3 run: VERIFY width_mismatch every time).
   The item centre must be >= 0.002 + depth/2 + 5 mm beyond the TCP (0.032 for a 50 mm can, 0.042 for a 70 mm box):
   `insert = -0.035` in the twin. The CAD site `grasp_centre` (0.020) only fits items <= 26 mm deep.
2. **Fixed jaw.** The item must be aimed at the centre of the OPEN gap (fixed face + 0.107/2 = +0.0285 from the TCP):
   +-28 mm capture each side. Aimed at the TCP (as the symmetric mission does), a 50 mm item touches the fixed jaw with
   0 mm clearance. The twin shifts `geometry.tcp_x` by +0.0285 and puts the ALIGN sensor on the gap centre line.
   **Grip detection:** the rev2 emulator rule "contact = any finger touches the item" stopped the close as soon as the
   driven jaw touched the item, 15-30 mm before it reached the fixed jaw (VERIFY width_mismatch 0.071-0.081). With a
   fixed jaw, "holding" means the servo stalls with the item squeezed against the fixed jaw; the twin now requires
   both jaws in contact. The firmware's stall rule (GRIP_STILL over 300 ms, short of target) is the right one.
3. **Reach budget vs Nav2 park error.** Nav2 (inflation 0.55 m, xy_goal_tolerance 0.10) parks the base **75-80 mm
   wider** than the commanded pose, every time (y -0.50 for -0.58). Without the elbow the rev3 grasp then needs reach
   0.346-0.365 > 0.339 (out_of_reach). Commanding a closer park pose makes the goal footprint lethal (Nav2 aborts).
   **With the 130 mm forearm the planned reach drops to 0.13-0.16 m**: the elbow is what makes rev3 reach work.
4. **The 500 mm spine hides the LOW shelf tag from the head camera.** The spine (64 mm wide in CAD, x -0.126..-0.062)
   runs right under the camera; whenever a low tag is within ~+-0.06 m of the arm line its tip sits in the line of
   sight at any lift height (checked by rendering). Worse than "not seen": a partly hidden tag still decoded once
   with a corrupted quad (**32 mm / 90 mm pose error**) and sent the fingers into the board edge. Venue rule used in
   the twin: hang each LOW tag 0.22 m ahead (driving direction) of the bay centre, HIGH tags 0.05 m (the portrait C270
   has only 34.7 deg horizontal FoV, so a high tag at +0.22 fell out of view). Better hardware fix: offset the head
   camera >= 80 mm sideways from the arm line.
5. **Elbow timing.** With the forearm the pre-grasp reach is ~0.03 m, so REACH ends ~0.5 s after it starts. Flipping
   the elbow out at REACH meant ALIGN read the gripper ToF with the forearm still swinging (a fake 29 mm lateral error
   drove the base 89 mm the wrong way, item lost). The stand-in flips during LIFT. The real mission must **wait for the
   elbow** (the MG90S has no feedback: a fixed 0.7 s wait or an end-stop switch).
6. **Basket handling is the weak spot** (Monte Carlo): the mission always drops at arm 0, so items pile at one spot
   in a basket with 90 mm walls. 4 of 30 orders lost the third item off the pile at DROP, 1 lost the 0.5 kg can on a
   bounce, 2 lost it to the next elbow swing out at drop_lift (TCP 0.29 m) hitting the pile. Needs: spread drop
   points along the basket (arm 0..0.12 m at 180 deg = TCP y -0.13..-0.25 over the 240 mm basket), taller basket walls
   (>= 120 mm) or dividers, and the elbow swing only with the gripper above the pile (lift >= ~0.42; A/B run removes
   the swing knock-outs but not the pile topples).
7. **Recovery re-LOOK at shelf height always failed** (spine in the view): fixed in the mission (fix 12), at a cost of
   ~60 s per e-stop at the high shelf.
8. **Gripper calibration placeholders differ** between bridge.yaml (1000-2000 us, 500-2500 mV) and the firmware
   defaults the SIL plant is built on (900-2200 us, 500-1300 mV): the plant opened to 0.0905 of 0.107 m and every
   gripper move timed out in FIL even after the gap constants were unified.
9. **Lidar-only person safety has no HOLD** (scenario 2c): a person straight ahead is only `obstacle_near` (SLOW at
   0.6 m, all round). See change requests.

### Elbow swing / drop check (`sim/e2e/elbow_sweep.py`, `e2e_data/elbow/elbow_sweep.json`)

CAD robot (`sim/model/autocart.xml`) + an elbow on the carriage tip (assumed: vertical axis at today's TCP, 130 mm
2020 forearm, CAD gripper on its tip, gap open). 5180 poses per variant: lift 0.290..0.985 (hard range) x arm
0/.05/.1/.2/.339 x elbow 0..180 deg step 5; oriented-box separating-axis test against every other robot collision
geom (mj_geomDistance in MuJoCo 3.3.7 was wrong for box pairs: 0.0 for separated boxes with native CCD, nonsense
depths with libccd).

| Forearm drop under the carriage | Poses with < 5 mm clearance | Tightest |
|---|---|---|
| 0 (gripper in the carriage plane) | 2520 / 5180 | palm into the arm **carrier** at 95..180 deg, every lift |
| 30 mm | 2520 | palm into the carrier |
| **50 mm** | **0** | carrier 10 mm (lift 0.965, 180 deg) |
| **60 mm (used in the twin)** | **0** | bin 17 mm at the lift hard stop 0.29 (27 mm at lift_min 0.30), carrier 20 mm |
| 70 mm | 0 | bin 7 mm |
| 80-90 mm | 172-311 | palm into the storage bin at low lift |

* The forearm + gripper must hang **50-70 mm** below the carriage (60 recommended); then the whole 0..180 deg swing
  is clear at every lift height and arm extension (empty basket).
* At 0 deg with the arm retracted the fingertips are 0.47 m from the base centre: **65 mm past the shelf face at the
  arm decision's 0.405 m standoff**. Do not flip out before the base is parked (Nav2 parks ~0.50 m, 30 mm clear) and
  never move the lift past a board with the elbow out unless parked.
* Drop at 180 deg: arm 0..0.12 m puts the TCP at y -0.13..-0.25 over the basket (y -0.045..-0.285), 30 mm above the
  rim at lift_min. The front 85 mm strip of the basket is not reachable with the axis at today's TCP.

### E-stop and lift self-lock

TR8x2: lead angle atan(2 / (pi x 7)) = 5.2 deg; self-locking needs mu > tan(5.2) cos(15) = 0.088. Brass on steel:
dry 0.15-0.25, greased 0.10-0.15. The margin is **14 % at mu 0.10** (greased) and 70 % at 0.15. The twin holds in
every run because k_lock >= 1.14 in the sampled range; a vibration (tap on the mast) is not modelled, and a greased,
worn nut can creep. This is exactly the bench test below; the twin's "0.0 mm" is a model result, not evidence.

### Lift time (guide item 1) - analysis, no change made

* Screw whirl: an 8 mm screw (root ~6.2 mm), ~750 mm long: ~480 rpm fixed-free, ~1300 rpm with the top end in a
  bearing. 20 mm/s = 600 rpm, so **the 608 in the top block is mandatory** (spec already has it; make it radially
  located, axially floating). Load torque at 26 N (lift + 0.5 kg): 26 x 0.002 / (2 pi x 0.3) = 0.028 N m, far under
  the stepper's pull-out torque at 600 rpm on 12 V even at a pessimistic 0.1 N m (SF > 3): 20 mm/s is plausible;
  firmware test T2 decides. Do not plan above 25 mm/s. Keep TR8x2 (a TR8x4's 10 deg lead angle is not self-locking
  at mu 0.10-0.15).
* Per high item: 2 x 0.59 m of lift = 60 s at 20 mm/s, 79 s at the firmware's current 15 mm/s cap (+19 s / item).
* With the elbow the drop must still happen low (basket rim 0.20 m; an item released from 0.88 m falls 0.6 m).
  Realistic savings, mission change requests: (a) pre-lift to travel_lift_max 0.60 during the last approach leg for a
  high item (-12.5 s); (b) release over the basket at TCP ~0.45 instead of 0.29 once drop points are spread and the
  basket has a soft floor (-8 s each way); (c) order items low-to-high per shelf. Expected ~20 s per high item, less
  than the guide's 25-30 s estimate.

## Not validated by this twin

| Item | Why |
|---|---|
| Lift self-lock / drift on e-stop, crash into the hard stops | friction model with an assumed mu (bench test below) |
| Grip force, pad friction, items tipping or sliding | pad mu sampled 0.6-1.2, contact stiffness and condim chosen; servo stall modelled as a stiff position actuator capped at 18 N |
| Camera realism | MC adds gain +-30 %, blur 0-1.5 px, noise; no lens distortion, rolling shutter, glare, motion blur, real tag print |
| Person detection | ideal / lag+noise / off stand-ins; no YOLO |
| Elbow | phase-driven stand-in: the URDF, bridge, firmware and mission have no elbow joint; the mission learns the elbow-out geometry through parameters |
| Wrist camera | not modelled; the sw stack still aligns with the (removed) gripper ToF |
| Firmware grasp verification | FIL SensPkt has no gripper feedback |
| Terrain, tipping, the real casters | `sim/reports/dynamics.md` covers those; this twin uses the simplified base |

**Hardware tests the twin cannot replace (day 1-2):**
1. Lift hold: 2 kg on the carriage, cut power at full height, mark, wait 10 min, tap the mast; repeat greased.
2. Crash the carriage into both hard stops at 20 mm/s: the stepper must stall without jamming the nut; leave >= 5 mm
   of unthreaded relief travel at both ends.
3. Grasp: real can and box, +-15 mm lateral error, 150 g and 500 g, at 25-35 mm above the board; if cans tip, add a
   20 mm front lip or shelf liner (mu >= 0.6) to the demo shelves.
4. Elbow: flip under load 50 times; check the stops and that a bump does not strip the MG90S.

## How it was run

`sim/e2e/` (all wrap the existing code; the sim_bridge package is unmodified apart from the logged fixes):

| File | What it does |
|---|---|
| `limits.yaml` | the ONE set of interface constants (lift range / speed, arm_max, gripper gap, fixed-jaw face, grasp depth, aim, elbow) |
| `e2e_rev3.py` | rev3 robot MJCF (swapped into `model.build_mjcf` output), e-stop power model with the screw self-lock, elbow stand-in |
| `e2e_world.py` | single source for the `store_e2e` world and the generated `targets_e2e.yaml` / `shelves_e2e.yaml`; Monte Carlo perturbations (tags, items, mass, friction); tag placement rule for rev3 |
| `e2e_sim.py` | runs the unmodified `autocart_sim_bridge` runtime with the world + rev3 robot; test instruments `/e2e/*`; person detector modes; camera / lidar degradation; both-jaw grip contact |
| `e2e.launch.py` | the demo.launch stack + mission; generates `bridge_e2e.yaml` and the mission overrides from `limits.yaml`; writes `interface_constants.json` per run |
| `e2e_run.py` | driver: one job per run, `--seed` Monte Carlo draw, `--person ideal|lag|off`, grasp-error metric at the moment the jaws start to close, RTF capture |
| `mc_batch.py` / `mc_summary.py` / `mc_basket_loss.py` | parallel batch runner (<= 8 stacks, own domain / port each, refuses to start over another batch), the summary tables (RTF-valid runs separated), and where / when each lost item left the basket |
| `limits_swing_high.yaml` | A/B variant: the elbow swings out only with the lift >= 0.42 m |
| `e2e_fil_build.sh` | scratch firmware build with params.h from `limits.yaml` (the fw tree is not touched) |
| `elbow_sweep.py` | elbow swing / drop geometry on the CAD model |

```bash
# gpu-4090: source env.sh (conda autocart + ws/install); every stack in its own ROS_DOMAIN_ID, nice 10
python3 e2e/mc_batch.py --out out/nom9 --map out/map1/map/store --workers 7 --jobs full_order:nom estop:nom \
    missed_grasp:nom not_found:nom person:nom person@off:nom person@lag:nom          # nominal + videos
python3 e2e/mc_batch.py --out out/mc2 --map out/map1/map/store --workers 7 --jobs full_order:0-29 estop:0-14 \
    missed_grasp:0-14 person:0-14 not_found:0-9 person@off:0-4 person@lag:0-4        # Monte Carlo
python3 e2e/mc_summary.py out/mc2 --json mc_summary.json
bash e2e/e2e_fil_build.sh fw fw_limits e2e/limits.yaml
ROS_DOMAIN_ID=150 python3 e2e/e2e_run.py full_order --mode fil_udp \
    --firmware-cmd fw_limits/.pio/build/native/program --out out/fil2/full_order --map out/map1/map/store
python3 e2e/elbow_sweep.py --model model/autocart.xml --drops 0.0,0.03,0.05,0.06,0.07,0.08,0.09
```

Revision-1 data (rev2 inline robot) is kept in `e2e_data/rev2_inline/`.

## Fixes made to `sw/ws/src` (each marked `E2E fix 2026-11-22` in the code)

Fixes 1-8 are from revision 1 and are unchanged (clock rounding, ray cutoff, camera = xacro, stereo default, TF
listener thread in tag_targets, ToF self-hit, gripper hold model, HOME mask of un-homed axes). New in this revision:

| # | Package / file | Bug | Effect before | Fix |
|---|---|---|---|---|
| 9 | `autocart_bringup/launch/slam.launch.py` | localization mode ignores `map_start_at_dock` | localized only because the robot happened to start at the map origin | `map_start_pose` passed explicitly (launch arg `start_pose`, default the dock 0,0,0) |
| 10 | `autocart_perception/tag_targets_node.py` | fix 5 had no fallback: a late `/joint_states` (laptop under load) silently dropped every frame of a LOOK | tag_not_found under CPU load | fall back to the latest TF **only when `pan_still()` has just confirmed the head is still** (the pan is the only joint camera -> base), throttled warning. 14/14 tests pass |
| 11 | `autocart_hw_bridge/bridge_node.py` (+ `bridge.yaml` `hello_limit_tol`) | interface drift was only discovered when a move timed out | FIL aborted mid-order | **ARM refused** while HELLO arm_max differs from the bridge's arm_max by > 2 mm, with a message naming both values (`hello_limit_tol: 0` disables). Bridge tests: 19 pass; `bridge_fw_sil_launch` now FAILS against the current fw (HELLO 0.304) **by design** and passes against the limits.yaml firmware build |
| 12 | `autocart_mission/state_machine.py` `_restart_point` | after an interruption at shelf height the mission re-LOOKed with the arm in front of the camera | every e-stop at the high shelf ended `tag_not_found` (rev3 spine) | lower to travel_lift before the re-LOOK. Mission tests 92/92 pass |

## change_requests

- **fw `params.h` (owner fw):** `ARM_MAX 0.304 -> 0.339`, `GRIP_GAP_MAX 0.110 -> 0.107` (CAD hard range), or better
  generate params.h from one limits file (spec.py -> limits.yaml). The bridge now refuses ARM on an arm_max
  mismatch; `bridge_fw_sil_launch` is red until this lands (green with the patched build).
- **fw SIL (`SensPkt`)**: add the measured gripper gap / object width (`grip_object`) and `vsw_mV`, so FIL can verify
  a grasp and test the e-stop. This is the only blocker left for a FIL full order.
- **bridge.yaml / fw CFG_SPEC (one owner):** the gripper calibration placeholders differ (bridge 1000-2000 us,
  500-2500 mV; fw 900-2200 us, 500-1300 mV). Use one set of defaults; the real values come from the day-2 two-point
  calibration. Also send CONFIG 20-23 (pan calibration) or document them as optional (unchanged from rev 1).
- **bridge -> mission:** expose the HELLO limits as read-only parameters (`arm_max`, `lift_min`, `lift_max`,
  `vmax.lift`); the mission still logs "hardware: none reported" (unchanged from rev 1).
- **URDF (`autocart_description`):** gripper_joint 0.074 -> 0.107, one fixed + one revolute/prismatic jaw at the CAD
  positions, TCP = palm face with the fingers extending +x; add the elbow joint + 130 mm forearm (60 mm drop).
- **mission (owner mission), rev3 geometry:** (a) `insert` / TCP convention: item centre >= 0.002 + d/2 + 5 mm beyond
  the TCP (twin: `insert -0.035`); (b) lateral aim on the OPEN-gap centre (fixed face + gap_max/2), not the TCP, and
  per item width; (c) an ELBOW joint: out after the base is parked and the lift is clear of the basket pile, WAIT for
  it before ALIGN, back to 180 deg only after RETRACT; (d) spread drop points along the basket (arm 0..0.12 m at
  180 deg) and swing the elbow only with the gripper above the pile (lift >= ~0.45); (e) lift sequencing for time:
  pre-lift to 0.60 on the last approach leg for a high item, release at TCP ~0.45 once (d) is in; (f) on
  `tag_not_found` after 3 pans, creep +-0.3 m along the shelf and re-look before skipping (guide).
- **mission / bringup safety:** a lidar HOLD that does not depend on the parked YOLO detector. A +-60 deg cone at 0.6 m
  HOLD would fire on the shelf itself when parked or driving the 0.42 m aisle, so use a footprint-shaped corridor in
  front of the robot (|y| <= 0.25 m, x <= 1.5 m SLOW / 0.6 m HOLD) - or Nav2 Humble's `collision_monitor` with a stop
  and a slowdown polygon, which is off-the-shelf. Scenario 2c is the regression test (it fails today).
- **perception:** reject partially hidden tags (quad side-ratio / decision-margin gate): a corrupted quad decoded with a
  32 mm / 90 mm pose error in this twin.
- **launch-time guard (bringup):** on the real robot nothing may subscribe to `/e2e/*`; `/people/nearest_distance`
  must have a real publisher or be marked absent (`require_person_detector` stays false).
- **head / CAD (owner head + arm):** the head camera sits right over the 64 mm spine; offset it >= 80 mm sideways or
  keep the tag placement rule (low tags 0.22 m ahead of the bay centre, high tags 0.05 m) as a hard demo-shelf rule.
- **basket (owner base):** walls >= 120 mm (today 90 mm) or 2 dividers; with spread drop points this is the fix for
  every Monte Carlo full-order failure.
- **arm / gripper CAD (owner arm):** 30-45 deg lead-in chamfers on both finger tips, 2-3 mm silicone or neoprene pads
  >= 20 x 25 mm on both jaws, keep the open gap >= item + 2 x 28 mm (0.107 for 50 mm items); forearm + gripper 50-70 mm
  under the carriage (elbow sweep); elbow hard stops at 0 / 180 deg.
- **demo shelves:** skirts to 0.25 m (lidar at 185 mm sees the face), tag placement rule above, optional 20 mm front
  lip / shelf liner if cans tip on day 1.
- **Nav2 (owner navigation):** the base parks 75-80 mm wide of the goal (inflation + 0.10 tolerance); keep the elbow's
  reach margin in mind before tightening, or add a final tag-servo approach for the park depth.

## guidance_resolution

| # | Guide item (priority) | What I did / why not |
|---|---|---|
| 1 | Lift time: fix by sequencing, not a faster screw (high) | **Kept TR8x2.** Added the whirl / torque / self-lock numbers (section "Lift time"): 20 mm/s is safe only with the top bearing (in the spec), 0.028 N m load torque, TR8x4 not self-locking at mu 0.10-0.15. Twin runs at the spec 20 mm/s from limits.yaml; FIL shows the firmware's 15 mm/s cap costs +19 s per high item. The sequencing itself is mission feature work (not a bug), so it is a change request with expected savings (~20 s per high item; the elbow still needs a low release). |
| 2 | Rebuild the twin on the current design (high) | **Done** (`e2e_rev3.py`): TR8x2 lift with an e-stop self-lock model, 500 mm spine, arm belt cap, one fixed + one driven jaw at the CAD positions (gap 0.107), elbow stand-in (130 mm, 60 mm drop). Kept fixes 3 / 6 / 7 (camera = xacro; ToF rays ignore the body they sit in; grip hold model, now "squeezed by both jaws"). Base, mast and head stay = xacro rather than the CAD MJCF because the CAD head is 11.5 mm higher than the URDF that perception uses (the camera must match the TF). New checks: elbow swing clearance at every lift (`elbow_sweep.py`, 0 hits at 50-70 mm drop), drop over the basket (every run), asymmetric-jaw pick (aim on the open-gap centre). Found 9 integration issues (section "What it found"). |
| 3 | Turn 15/15 into a real reliability number (high) | **Done**: `--seed` draws item lateral +-20 mm / depth +-15 mm / box yaw +-15 deg, tag +-5 mm / +-3 deg, start pose +-50 mm / +-5 deg, wheel radius and track +-2 %, wheel / pad / item friction, screw mu, lidar dropout 0-5 %, camera gain +-30 % / blur 0-1.5 px / noise; the 0.5 kg item is in every full order. Encoder quantisation is the real 8384 cpr; slip comes from the friction range (no separate slip model). Runs: full order 30 (+15 A/B), e-stop 15 (+15 superseded), missed grasp 15, person 15 + lag 5 + lidar-only 5, not found 10: fewer than 30 for the secondary scenarios because the shared machine was loaded (load 40-66, see the RTF column); the 95 % intervals are reported. Target 90 %: **not met (77 %)**; all misses are basket handling. |
| 4 | Grasp robustness is mechanical (high) | The twin cannot prove it, but it now measures it: lateral item error at the moment the jaws close (table), gap 0.107 for 50-70 mm items = +-28 mm capture when aimed at the open-gap centre, pad mu sampled 0.6-1.2, the 0.5 kg item, grasp 30 mm above the board. Chamfers / pads / lip: change request to the arm and the demo-shelf rules; bench test list in "Not validated". |
| 5 | Unify interface constants (high) | **Done for the twin**: `limits.yaml` -> sim, emulator, generated bridge yaml, mission params, scratch firmware build (`e2e_fil_build.sh`), recorded per run in `interface_constants.json`. **Bridge now refuses ARM on a HELLO arm_max mismatch** (fix 11). FIL rerun: the gap constants alone were not enough - the gripper calibration placeholders also differ (finding 8); with both unified FIL runs the full order, blocked only at VERIFY by the SIL interface (no gripper feedback) - "rerun until a full order passes" needs that fw change. Generating params.h / bridge.yaml / URDF from spec.py is a change request (other owners). |
| 6 | Localization robustness (medium) | `map_start_pose` passed in localization mode (fix 9); start pose +-50 mm / +-5 deg in every MC run (max localization error in the table). tag_targets latest-TF fallback when the head is still (fix 10) covers the late-TF case. Core pinning / YOLO budget is a laptop setting (noted). Creep +-0.3 m on tag_not_found: change request. AMCL fallback not needed: no localization jump in the MC once a harness bug (wheel axle) was fixed. |
| 7 | Person safety must not depend on YOLO (medium) | **Ran it**: detector off (lidar only) and lag (250 ms + noise) cases, nominal + MC. Lidar only: no HOLD at all, passes a person at 0.29 m/s at 0.54 m. Did not implement the +-60 deg cone in the mission: it would HOLD on the shelf itself in the 0.42 m aisle; change request for a footprint corridor or Nav2 `collision_monitor`. |
| 8 | E-stop and lift hold need a hardware test (medium) | Twin e-stop now cuts every actuator (elec rev C2) and holds the lift only by the screw friction model; self-lock margin computed (14 % at mu 0.10). Bench procedure (hold 10 min + tap, crash both stops at 20 mm/s, 5 mm relief travel) in "Not validated". |
| 9 | Home / dock accuracy (low) | No change: the dock is not used for charging or relocalization (home error 0.12 m / 0.07 rad, same as rev 1). |
| 10 | Reporting (low) | Headline relabelled ("6 software scenarios on the emulator; FIL PARTIAL"), "Not validated by this twin" table added, MC with confidence intervals, rev 1 data kept apart. |
| C1 | Critique: fix 5 has no fallback to the latest TF | Fix 10. |
| C2 | Critique: tag orientation assumed | MC tags are yawed +-3 deg and shifted +-5 mm; their effect is in the grip lateral error distribution. Measuring orientation is a perception change request (it would also catch the corrupted quads, finding 4). |
| C3 | Critique: test instruments must not leak to the robot | Change request (bringup launch-time guard). |
| K | "Keep" list | Kept the harness architecture, all 8 rev 1 fixes, the scenario set (now + 2 person variants) as the regression suite, the phase table, grasp-low, localization logging, the skirt rule. Executed in the twin: ARM_MAX 0.339 and one gripper gap (limits.yaml), map_start_pose (fix 9). Arm-first homing and CONFIG 20-23 remain change requests (fw / bridge owners). |

