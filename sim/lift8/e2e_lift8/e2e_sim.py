"""E2E wrapper around the UNMODIFIED autocart_sim_bridge runtime (same nodes sim / lidar / head_camera, same pty,
same ESP32 emulator or FIL child). It only adds test instruments that the hardware does not have:

  * world `store_e2e` (sim/e2e/e2e_world.py: tagged shelves, items, a person) injected into model.build_mjcf;
  * /e2e/set_body (std_msgs/String JSON {"body": name, "pos": [x,y,z]}): teleport the person (mocap) or an item;
  * /people/nearest_distance (std_msgs/Float32, 10 Hz): stand-in for the parked YOLO person detector
    (planar distance base centre -> person surface, published only while the person is within 4 m).
    E2E_PERSON=ideal (ground truth) | lag (250 ms latency + 50 mm sigma noise) | off (no detector: lidar only);
  * E2E_ROBOT=rev3 (default): the rev3 robot of e2e_rev3.py (TR8x2 lift with e-stop self-lock model, 500 mm spine,
    fixed + driven jaw) with the interface constants of limits.yaml (E2E_LIMITS); rev2 = the old inline robot;
  * E2E_PERT=<json> (Monte Carlo, written by e2e_run.py --seed): world (tag / item placement, item mass and friction),
    robot (wheel radius / track error, wheel and pad friction), screw friction, lidar dropout, camera gain/blur/noise;
  * /e2e/truth (String JSON, 10 Hz): base pose, joint q, wheel/servo power, e-stop, item positions (for metrics);
  * /e2e/record (String: mp4 path to start, '' to stop): chase-camera video + head-camera inset + overlay,
    one frame per 0.1 s of sim time, written at 20 fps (2x real time).
"""
import collections
import json
import math
import os
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


class FilUdp:
    """Firmware-in-the-loop over the native firmware's OWN SIL interface (fw/src/native/sil_main.cpp):

        program --port <pty the bridge opens> --plant-udp <udp port>

    The firmware logic (fw/lib/core, the same code as the ESP32 build) owns the pty and talks PROTO 1.1 to the
    unmodified bridge. Its built-in SimHal integrates the steppers, servos, switches and VSW; this plant takes over the
    wheels (DC-motor duty model in MuJoCo), IMU attitude, cliff range and gripper ToF (SensPkt), and moves the MuJoCo
    lift / arm / gripper / pan to the physical positions the firmware reports (ActPkt, 200 Hz).
    Gaps of that interface (change request to fw): no VSW (e-stop) and no gripper contact/feedback in SensPkt, so the
    firmware's gripper feedback is its ideal servo model (it never sees an item between the fingers)."""
    import struct as _s
    ACT = _s.Struct('<IIBBBBffffff')
    SENS = _s.Struct('<I5fHBB64H')

    def __init__(self, world, program, port, udp_port, log, logfile):
        import socket
        self.w, self.program, self.port, self.udp_port, self.log = world, program, port, udp_port, log
        self.logfile = logfile
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('127.0.0.1', 0))
        self.sock.setblocking(False)
        self.proc = None
        self.act = None
        self.n_act = 0
        self.next_send = 0.0
        self.respawns = 0
        self.spawn(1)

    def spawn(self, reason=1):
        self.kill()
        lf = open(self.logfile, 'a')
        self.proc = subprocess.Popen([self.program, '--port', self.port, '--plant-udp', str(self.udp_port)],
                                     stdout=lf, stderr=subprocess.STDOUT)
        self.act = None
        self.log('FIL-UDP: started %s --port %s --plant-udp %d (pid %d)' % (self.program, self.port, self.udp_port,
                                                                          self.proc.pid))

    def kill(self):
        p, self.proc = self.proc, None
        if p is not None and p.poll() is None:
            p.terminate()
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.kill()

    def from_bridge(self, frames):
        pass                                     # the firmware owns the bridge's pty itself

    def check_alive(self):
        if self.proc is not None and self.proc.poll() is not None:
            self.respawns += 1
            self.log('FIL-UDP: firmware exited (%s) -> respawn' % self.proc.returncode)
            self.spawn(4)

    def poll(self):
        while True:
            try:
                data = self.sock.recv(256)
            except (BlockingIOError, OSError):
                return
            if len(data) == self.ACT.size:
                a = self.ACT.unpack(data)
                if a[0] == 0x31414341:
                    self.act = a
                    self.n_act += 1

    def apply(self):
        w = self.w
        a = self.act
        w.wheel_mode = 'duty'
        if a is None:
            w.wheel_on = False
            return
        _, _, mode, en_l, en_r, _, duty_l, duty_r, lift, arm, grip, pan = a
        powered = not w.estop
        w.wheel_on = bool(en_l or en_r) and powered
        w.wheel_cmd = [duty_l if en_l else 0.0, duty_r if en_r else 0.0]
        w.servo_on = powered
        if powered:
            t = w.ctrl_target
            t['lift'] = min(1.01, max(0.28, lift))
            t['arm'] = min(0.34, max(-0.01, arm))
            t['grip'] = min(w.gap_max, max(0.0, grip))
            t['pan'] = pan

    def send_sensors(self):
        w = self.w
        if w.d.time < self.next_send:
            return
        self.next_send = w.d.time + 0.004
        yaw, pitch, roll = w.ypr_deg()
        cl = w.cache['cliff_mm']
        pkt = self.SENS.pack(0x31534341, w.q('left_wheel_joint'), w.q('right_wheel_joint'), yaw, pitch, roll,
                             0 if cl is None else max(0, min(0xFFFE, cl)), 0 if cl is None else 1, 1,
                             *[int(v) for v in w.cache['tof']])
        try:
            self.sock.sendto(pkt, ('127.0.0.1', self.udp_port))
        except OSError:
            pass

    def send_tof(self):
        pass                                     # ToF rides in every SensPkt

    def send_thermal(self):
        pass


def main():
    from autocart_sim_bridge.gl_setup import setup_headless_gl
    gl = setup_headless_gl(True)
    import mujoco
    import numpy as np
    import rclpy
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from std_msgs.msg import Float32, String

    import yaml
    import e2e_world
    import e2e_rev3
    import e2e_so100
    from autocart_sim_bridge import model as M
    from autocart_sim_bridge import world as W
    from autocart_sim_bridge import camera as C
    orig = M.build_mjcf
    lim = yaml.safe_load(open(os.environ.get('E2E_LIMITS', os.path.join(HERE, 'limits.yaml'))))
    if lim.get('lift_vmax_cap'):     # lift8: the emulator's firmware cap follows the screw (TR8x8: 0.050)
        from autocart_hw_bridge.constants_gen import C as _HC
        _HC['lift']['vmax_cap'] = float(lim['lift_vmax_cap'])
        if lim.get('lift_steps_per_m'):
            _HC['lift']['steps_per_m'] = float(lim['lift_steps_per_m'])
    pert = {}
    if os.environ.get('E2E_PERT'):
        pert = json.load(open(os.environ['E2E_PERT']))
    robot = os.environ.get('E2E_ROBOT', 'rev3')
    person_mode = os.environ.get('E2E_PERSON', 'ideal')        # ideal | off | lag
    rng = np.random.default_rng(int(pert.get('seed', 0)) + 7)

    def build(world='store_mock', *a, **k):
        if world != 'store_e2e':
            return orig(world, *a, **k)
        xml = orig('empty', *a, **k)
        xml = xml.replace('<geom name="floor" type="plane" size="0 0 0.05" material="floor"/>',
                          '<geom name="floor" type="plane" size="0 0 0.05" material="floor"/>\n    '
                          + e2e_world.world_fragment(pert.get('world')), 1)
        if robot in ('rev3', 'so100'):
            x0, y0, yaw0 = (list(a) + [0.0, 0.0, 0.0])[:3]
            fovy = a[6] if len(a) > 6 else k.get('cam_fovy', 34.7)
            if robot == 'so100':
                xml = e2e_so100.patch_mjcf(xml, x0, y0, yaw0, lim, pert.get('robot'), fovy)
            else:
                xml = e2e_rev3.patch_mjcf(xml, x0, y0, yaw0, lim, pert.get('robot'), fovy)
        return xml
    W.build_mjcf = build

    # camera realism (Monte Carlo): exposure gain, Gaussian blur, sensor noise on every published frame
    cam_p = pert.get('camera')
    if cam_p:
        import cv2
        orig_u8 = C._u8

        def u8(a):
            img = a.astype(np.float32) * float(cam_p.get('gain', 1.0))
            if cam_p.get('blur_px', 0) > 0.05:
                img = cv2.GaussianBlur(img, (0, 0), float(cam_p['blur_px']))
            if cam_p.get('noise', 0) > 0:
                img += rng.normal(0.0, float(cam_p['noise']), img.shape).astype(np.float32)
            return orig_u8(np.clip(img, 0, 255).astype(np.uint8))
        C._u8 = u8
    from autocart_sim_bridge.runtime import AutocartSim

    rclpy.init()
    sim = AutocartSim(gl_info=gl)
    w = sim.world
    m, d = w.m, w.d
    node = sim.sim
    log = node.get_logger()
    power = None
    elbow_ref = [None]
    so_bus = [None]
    status = {'state': '', 'phase': '', 'item': '', 'safety': ''}
    if robot == 'rev3':
        # one interface constant for the sim, the emulator and (via e2e.launch.py) the bridge and the mission
        w.gap_max = float(lim['grip_gap_max'])
        if sim.emu is not None:
            sim.emu.gap_max = float(lim['grip_gap_max'])
        power = e2e_rev3.Rev3Power(w, float(pert.get('mu_screw', 0.15)), log=lambda s: log.info(s))
        orig_step = w.step
        gl_ = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'left_finger')
        gr_ = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, 'right_finger')

        def grip_contact():
            """Fixed + driven jaw: the SER0044 only stalls (= the firmware's 'contact') once the item is squeezed
            between BOTH jaws. The rev2 rule (any finger touches anything) stopped the close as soon as the driven jaw
            touched the item, before it had pushed it onto the fixed jaw."""
            left, right = set(), set()
            for i in range(d.ncon):
                c = d.contact[i]
                for g, other in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                    b = m.geom_bodyid[other]
                    if b in w.robot_bodies:
                        continue
                    if g == gl_:
                        left.add(b)
                    elif g == gr_:
                        right.add(b)
            return bool(left & right)
        w.grip_contact = grip_contact
        elbow = None
        if lim.get('elbow') and os.environ.get('E2E_STANDIN_ELBOW', '0') == '1':
            elbow = e2e_rev3.Elbow(w, float(lim['elbow'].get('vmax', 3.0)), float(lim['elbow'].get('min_lift', 0.0)))
        if lim.get('elbow'):
            w.arm_body = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'gripper_link')
            mujoco.mj_forward(m, d)

        def step():
            power.update()
            if elbow is not None:
                elbow.set_phase(status.get('phase') or '')
                elbow.update(m.opt.timestep)
            orig_step()
        w.step = step
        elbow_ref[0] = elbow
        log.info('e2e: rev3 robot (TR8x2 lift self-lock k=%.2f, 500 mm spine, fixed+driven jaw, gap_max %.3f), '
                 'pert seed %s, person detector %s' % (power.k, w.gap_max, pert.get('seed'), person_mode))
    if robot == 'so100':
        w.gap_max = float(lim['grip_gap_max'])
        if sim.emu is not None:
            sim.emu.gap_max = float(lim['grip_gap_max'])
        power = e2e_rev3.Rev3Power(w, float(pert.get('mu_screw', 0.15)), log=lambda s: log.info(s))
        bus = e2e_so100.StsPtyBus(w, os.environ['E2E_SO100_PORT'], log=lambda s: log.info(s))
        so_bus[0] = bus
        w.grip_contact = lambda: False                      # no elbow-module gripper fitted
        hw_read = sim.hw.read

        def read():
            s_ = hw_read()
            s_.elbow_stowed = bool(bus.seated)              # ladder-B bit 3 = SO100_STOWED (CONFIG 26 = so100)
            return s_
        sim.hw.read = read
        orig_step2 = w.step

        def step2():
            power.update()
            bus.physics(m.opt.timestep)
            orig_step2()
        w.step = step2
        log.info('e2e: SO-100 module on the rev3 twin (STS bus %s), pert seed %s, person detector %s'
                 % (bus.path, pert.get('seed'), person_mode))
    drop = float(pert.get('lidar_dropout', 0.0))
    if drop > 0:
        orig_scan = w.lidar_scan

        def scan():
            r = orig_scan()
            r[rng.random(r.shape) < drop] = np.inf
            return r
        w.lidar_scan = scan
    fil_prog = os.environ.get('E2E_FIL_PROGRAM', '')
    if fil_prog:
        sim.emu = None
        sim.hal = FilUdp(w, fil_prog, os.environ['E2E_FIL_PORT'], int(os.environ.get('E2E_FIL_UDP', '47100')),
                         lambda s: log.info(s), os.environ.get('E2E_FIL_LOG', '/tmp/e2e_fil.log'))
    pub_person = node.create_publisher(Float32, '/people/nearest_distance', 10)
    pub_truth = node.create_publisher(String, '/e2e/truth', 10)
    person_bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'person')
    items = {}
    for b in range(m.nbody):
        n = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b) or ''
        if n.startswith('item'):
            items[n] = b
    label = {'text': ''}

    def on_set(msg):
        try:
            req = json.loads(msg.data)
        except ValueError:
            return
        if 'label' in req:
            label['text'] = req['label']
        if 'shift_robot' in req:        # docking stand-in: move the base AND everything in its basket together
            try:
                with sim.lock:
                    ddx, ddy = (float(v) for v in req['shift_robot'][:2])
                    ab = m.jnt_qposadr[m.body_jntadr[w.base_body]]
                    bx, by = d.qpos[ab], d.qpos[ab + 1]
                    q = d.qpos[ab + 3:ab + 7]
                    yaw_ = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
                    moved = []
                    for n_, b_ in items.items():
                        j_ = m.body_jntadr[b_]
                        a_ = m.jnt_qposadr[j_]
                        ex, ey = d.qpos[a_] - bx, d.qpos[a_ + 1] - by
                        lx = math.cos(yaw_) * ex + math.sin(yaw_) * ey
                        ly = -math.sin(yaw_) * ex + math.cos(yaw_) * ey
                        if -0.215 < lx < -0.020 and -0.34 < ly < -0.07 and d.qpos[a_ + 2] < 0.32:
                            d.qpos[a_] += ddx
                            d.qpos[a_ + 1] += ddy
                            moved.append(n_)
                    d.qpos[ab] += ddx
                    d.qpos[ab + 1] += ddy
                    d.qvel[m.jnt_dofadr[m.body_jntadr[w.base_body]]:m.jnt_dofadr[m.body_jntadr[w.base_body]] + 6] = 0
                    mujoco.mj_forward(m, d)
                log.info('/e2e/set_body shift_robot %+.4f %+.4f (basket items moved with it: %s)' % (ddx, ddy, moved))
            except Exception as e:  # noqa: BLE001
                log.error('/e2e/set_body shift_robot: %r' % e)
            return
        name = req.get('body')
        if not name:
            return
        bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
        if bid < 0:
            log.error('/e2e/set_body: no body %s' % name)
            return
        pos = (list(req['pos']) + [0.0, 0.0, 0.0])[:3]
        try:
            _set(bid, pos, req)
        except Exception as e:  # noqa: BLE001  a bad test request must never kill the twin
            log.error('/e2e/set_body %s: %r' % (name, e))
            return
        log.info('/e2e/set_body %s -> %s' % (name, pos))

    def _set(bid, pos, req):
        with sim.lock:
            if m.body_mocapid[bid] >= 0:
                d.mocap_pos[m.body_mocapid[bid]] = pos
            else:
                j = m.body_jntadr[bid]
                a, v = m.jnt_qposadr[j], m.jnt_dofadr[j]
                d.qpos[a:a + 3] = pos
                d.qpos[a + 3:a + 7] = req.get('quat', [1, 0, 0, 0])
                d.qvel[v:v + 6] = 0
            mujoco.mj_forward(m, d)

    def on_status(msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        idx = s.get('item_index', -1)
        its = s.get('items') or []
        it = its[idx] if isinstance(idx, int) and 0 <= idx < len(its) else {}
        name = (it.get('name') or it.get('tag_id') or '') if isinstance(it, dict) else ''
        status.update(state=s.get('state', ''), phase=s.get('phase') or '',
                      item=('item %d %s' % (idx + 1, name)) if name != '' else '',
                      safety='%s %s' % (s.get('safety', ''), ','.join(s.get('safety_reasons') or [])))

    node.create_subscription(String, '/e2e/set_body', on_set, 10)
    node.create_subscription(String, '/mission/status', on_status, 10)

    def truth():
        with sim.lock:
            x, y, z, yaw = w.base_pose()
            vx, wz = w.base_twist()
            px, py = d.xpos[person_bid][:2] if person_bid >= 0 else (99.0, 99.0)
            out = dict(t=round(d.time, 3), x=x, y=y, z=z, yaw=yaw, vx=vx, wz=wz,
                       lift=w.q('lift_joint'), arm=w.q('arm_joint'), pan=w.q('head_pan_joint'), gap=w.gap(),
                       lift_target=w.ctrl_target['lift'], wheel_on=bool(w.wheel_on and not w.estop),
                       servo_on=bool(w.servo_on and not w.estop), estop=bool(w.estop),
                       wheel_cmd=list(map(float, w.wheel_cmd)),
                       person=[float(px), float(py)],
                       tcp=[round(float(v), 4) for v in d.site_xpos[w.site['gripper_tcp']]],
                       elbow=None if elbow_ref[0] is None else round(elbow_ref[0].angle(), 3),
                       so100=None if so_bus[0] is None else [round(float(d.qpos[sv.qadr]), 3) for sv in so_bus[0].servos.values()],
                       so100_tau=None if so_bus[0] is None else [round(float(sv.tau), 3) for sv in so_bus[0].servos.values()],
                       so100_seated=None if so_bus[0] is None else bool(so_bus[0].seated),
                       items={n: [round(float(v), 4) for v in d.xpos[b]] for n, b in items.items()})
        dist = math.hypot(out['person'][0] - x, out['person'][1] - y) - 0.18
        out['person_dist'] = dist
        return out

    lagq = collections.deque()

    def slow_loop():
        while rclpy.ok() and sim._running:
            try:
                tr = truth()
                if person_mode == 'ideal' and tr['person_dist'] < 4.0:
                    pub_person.publish(Float32(data=float(max(0.0, tr['person_dist']))))
                elif person_mode == 'lag':
                    # a realistic detector stand-in: 250 ms latency, +-100 mm (1 sigma 50 mm) noise, 10 Hz
                    lagq.append((tr['t'], tr['person_dist']))
                    while lagq and lagq[0][0] < tr['t'] - 0.25:
                        _, dist = lagq.popleft()
                        if dist < 4.0:
                            pub_person.publish(Float32(data=float(max(0.0, dist + rng.normal(0.0, 0.05)))))
                pub_truth.publish(String(data=json.dumps(tr)))
            except Exception as e:  # noqa: BLE001
                if not rclpy.ok():
                    return
                log.error('truth loop: %r' % e)
            t0 = w.d.time
            while rclpy.ok() and sim._running and w.d.time < t0 + 0.1:
                time.sleep(0.01)

    rec = {'proc': None, 'path': None}
    rec_lock = threading.Lock()

    def on_record(msg):
        with rec_lock:
            if rec['proc'] is not None:
                p = rec['proc']
                rec['proc'] = None
                p.stdin.close()
                p.wait(timeout=60)
                log.info('/e2e/record: closed %s' % rec['path'])
            if msg.data:
                os.makedirs(os.path.dirname(msg.data), exist_ok=True)
                rec['path'] = msg.data
                rec['proc'] = subprocess.Popen(
                    ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', '960x540',
                     '-r', '20', '-i', '-', '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '26',
                     '-pix_fmt', 'yuv420p', msg.data], stdin=subprocess.PIPE)
                log.info('/e2e/record: started %s' % msg.data)

    node.create_subscription(String, '/e2e/record', on_record, 10)

    def video_loop():
        import cv2
        r = mujoco.Renderer(m, 540, 960)
        rh = mujoco.Renderer(m, 480, 640)
        rd = mujoco.MjData(m)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.distance, cam.elevation = 2.9, -28.0
        opt = mujoco.MjvOption()
        next_t = 0.0
        while rclpy.ok() and sim._running:
            if rec['proc'] is None:
                time.sleep(0.05)
                next_t = w.d.time
                continue
            with sim.lock:
                t = d.time
                if t >= next_t:
                    rd.qpos[:] = d.qpos
                    rd.mocap_pos[:] = d.mocap_pos
                    rd.time = t
            if t < next_t:
                time.sleep(0.003)
                continue
            next_t += 0.1
            if t > next_t + 0.5:
                next_t = t + 0.1
            mujoco.mj_forward(m, rd)
            a = m.jnt_qposadr[m.body_jntadr[w.base_body]]
            bx, by = rd.qpos[a], rd.qpos[a + 1]
            q = rd.qpos[a + 3:a + 7]
            yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
            # aisle side (+y of the robot), slightly behind, looking across the robot at the shelf (arm side, -y)
            cam.lookat[:] = (bx + 0.25 * math.sin(yaw), by - 0.25 * math.cos(yaw), 0.55)
            cam.azimuth = math.degrees(yaw) - 62.0
            r.update_scene(rd, camera=cam, scene_option=opt)
            img = r.render().copy()
            rh.update_scene(rd, camera='head_cam_left')
            hc = rh.render()
            hc = cv2.rotate(hc, cv2.ROTATE_90_CLOCKWISE)          # portrait C270 shown upright
            hc = cv2.resize(hc, (180, 240))
            img[8:248, 960 - 188:960 - 8] = hc
            lines = ['t %.1f s  %s' % (t, label['text']),
                     '%s %s %s' % (status['state'], status['phase'], status['item']),
                     'safety %s%s' % (status['safety'], '  E-STOP' if w.estop else '')]
            for i, s in enumerate(lines):
                cv2.putText(img, s, (12, 30 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 0), 4, cv2.LINE_AA)
                cv2.putText(img, s, (12, 30 + 28 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (255, 255, 255), 1,
                            cv2.LINE_AA)
            cv2.putText(img, 'head cam', (960 - 188, 262), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
            with rec_lock:
                p = rec['proc']
                if p is not None:
                    try:
                        p.stdin.write(np.ascontiguousarray(img).tobytes())
                    except (BrokenPipeError, OSError):
                        rec['proc'] = None

    ex = MultiThreadedExecutor(num_threads=4)
    for n in sim.nodes():
        ex.add_node(n)
    sim.start()
    threading.Thread(target=slow_loop, daemon=True).start()
    threading.Thread(target=video_loop, daemon=True).start()
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        with rec_lock:
            if rec['proc'] is not None:
                rec['proc'].stdin.close()
                rec['proc'].wait(timeout=60)
        sim.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
