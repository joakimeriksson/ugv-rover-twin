#!/usr/bin/env python3
"""The rover's world: physics for the emulated ESP32, a tap on its UART wire, and the 3D page.

    esp32sim --board waveshare-ros-driver,sim=SIM  -> duties in; wheel speeds, IMU, battery out
    esp32sim --uart-tcp ESP  <->  this  <->  the Orin (sbc-emu --rover-uart ORIN), optional
                                   |
                                   +-> http://HTTP/ : the 3D view (SSE /events, POST /cmd)

Physics (wall-clock, 200 Hz), the ground truth:
- Drive: forces (MASS, F_MAX, SCRUB below; assumptions). Each side's motors push with a linear
  torque-speed curve (dead band 23/255, 1.3 m/s at full duty); the body's mass sets how fast it
  speeds up, and it yaws only once the sides' torque difference beats the tyres' sideways scrub,
  so the wheel PIDs' brief small differences do not steer it. The wheels' surface speeds go back
  to the board, whose encoders report them.
- Skid steering: turning, the tyres slip: the wheels turn as if the track were TRACK * SLIP wide
  (SLIP = 1.6, an assumption), so the firmware's odometry, which uses TRACK, over-counts turns as
  the real one does.
- Collisions: the body is a 0.16 m circle; walls and boxes stop it while its wheels keep turning.
- IMU: the true heading, turn rate and acceleration; battery: 11.8 V less a rough motor load.
- Lidar: a 360-ray 2D scan at 10 Hz from the lidar's mount, what a D500 would see. The page shows
  it, and --lidar serves it as the D500's own byte stream (LD19 protocol, 230400 baud on the real
  rover's /dev/ttyACM0): sbc-emu's --usb-serial connects there, and Waveshare's ldlidar driver
  reads it unmodified.

UART bytes pass through unchanged. The page can send JSON commands, as a second host would.
Standard library only.
"""
import argparse, json, math, os, queue, random, socket, struct, threading, time
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

TRACK = 0.172                    # ugv_config.h: the firmware's odometry geometry
SLIP = 1.6                       # skid-steer turn scrub (assumption)
DEAD, FULL, TAU = 23 / 255, 1.3, 0.05
# The drivetrain as forces (assumptions; Waveshare publishes no mass or motor data). Each side's two
# motors push with F = F_MAX * (u - wheel/FULL): full duty reaches the product page's 1.3 m/s, and
# the body's mass gives the straight motion a time constant MASS*FULL/(2*F_MAX) = 0.15 s. To turn,
# the four tyres must slide sideways: the body yaws only once the sides' torque difference exceeds
# SCRUB (Coulomb), so brief small differences between the wheel PIDs do not steer it.
MASS, F_MAX = 2.0, 2.0 * 1.3 / (2 * 0.15)       # kg, N per side
YAW_I = MASS * (0.20 ** 2 + 0.17 ** 2) / 12      # kg m^2, a 0.20 m x 0.17 m box
# N m to make the tyres slide sideways. Yawing drags the front and rear tyres sideways: about
# mu * (2/3 of the weight on them) * their distance from the centre (0.0855 m), so mu ~ 0.25 (rubber
# sliding on a smooth floor) gives 0.25 N m. Measured against replays of the firmware's own drive
# traces: its wheel PIDs see each speed as 0 or 0.38 m/s (one encoder pulse per ~1 ms loop) and thrash;
# at 0.10 that thrashing steered the rover 8-13 deg per 5 s of "straight" driving, at 0.25 under 2 deg,
# while spinning in place still works (duty 0.3: 66 deg/2 s open loop, more under the PIDs).
SCRUB = 0.25
RADIUS = 0.16                    # body footprint for collisions
LIDAR_X, LIDAR_RANGE, RAYS = 0.04, 12.0, 360
# The rover's own pan-tilt mast stands in the lidar's plane behind it (URDF: pt_base_link at
# x = -0.019, the lidar at x = +0.040), so the lidar sees it close behind; Waveshare's driver masks
# that sector (ld19.launch.py angle_crop 225..315). Modelled as a post of radius MAST_R (assumption).
MAST_DX, MAST_R = -0.019 - 0.040, 0.025

def mast_hit(a_rel):
    """Distance along a lidar ray at angle a_rel (robot frame) to the mast, or None."""
    dx, dy = math.cos(a_rel), math.sin(a_rel)
    b = MAST_DX * dx                       # ray origin at 0, circle centre at (MAST_DX, 0)
    c = MAST_DX * MAST_DX - MAST_R * MAST_R
    disc = b * b - c
    if disc < 0: return None
    t = b - math.sqrt(disc)
    return t if t > 0 else None
MAST_RAYS = {i: d for i in range(RAYS) if (d := mast_hit(2 * math.pi * i / RAYS)) is not None}
HZ = 200

# The world: a 8 m x 6 m room with a few boxes (cx, cy, half-x, half-y, height, colour).
ROOM = (-2.0, -3.0, 6.0, 3.0)    # x0, y0, x1, y1
BOXES = [(2.0, 1.0, 0.15, 0.15, 0.3, "#f2a541"), (2.0, -1.2, 0.15, 0.15, 0.3, "#4ea1d3"),
         (-1.0, 1.8, 0.15, 0.15, 0.3, "#59c27b"), (3.6, 0.0, 0.15, 0.15, 0.3, "#c75dd6"),
         (4.5, -2.0, 0.6, 0.3, 0.45, "#8c96a3"), (0.5, 2.4, 1.2, 0.1, 0.6, "#8c96a3")]

def segments():
    x0, y0, x1, y1 = ROOM
    segs = [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
    for cx, cy, hx, hy, *_ in BOXES:
        c = [(cx - hx, cy - hy), (cx + hx, cy - hy), (cx + hx, cy + hy), (cx - hx, cy + hy)]
        segs += [(c[i], c[(i + 1) % 4]) for i in range(4)]
    return segs
SEGS = segments()

def collides(x, y):
    x0, y0, x1, y1 = ROOM
    if x - RADIUS < x0 or x + RADIUS > x1 or y - RADIUS < y0 or y + RADIUS > y1: return True
    for cx, cy, hx, hy, *_ in BOXES:
        dx, dy = max(abs(x - cx) - hx, 0.0), max(abs(y - cy) - hy, 0.0)
        if dx * dx + dy * dy < RADIUS * RADIUS: return True
    return False

def ray(ox, oy, a):
    dx, dy, best = math.cos(a), math.sin(a), LIDAR_RANGE
    for (ax, ay), (bx, by) in SEGS:
        ex, ey = bx - ax, by - ay
        den = dx * ey - dy * ex
        if abs(den) < 1e-12: continue
        t = ((ax - ox) * ey - (ay - oy) * ex) / den
        u = ((ax - ox) * dy - (ay - oy) * dx) / den
        if 0 < t < best and 0 <= u <= 1: best = t
    return best

# The D500 (LDROBOT LD19 protocol): 47-byte packets of 12 points, angles in 0.01 degrees turning
# clockwise, a CRC-8 (polynomial 0x4D) at the end. The URDF mounts the lidar turned +90 degrees
# (base_lidar_link_joint) and the ROS driver flips its clockwise angles (laser_scan_dir: True), so
# the device's angle a looks along the robot's 90 - a degrees.
LD_CRC = []
for _i in range(256):
    _c = _i
    for _ in range(8): _c = ((_c << 1) ^ 0x4D) & 0xFF if _c & 0x80 else (_c << 1) & 0xFF
    LD_CRC.append(_c)

def ld_crc(b):
    c = 0
    for x in b: c = LD_CRC[c ^ x]
    return c

LIDAR_NOISE = 0.010   # m, Gaussian range noise (an assumption, of the LD19's error class). Without
                      # it equal neighbouring ranges make rf2o's beam weights infinite (NaN odometry).

def ld19_packets(scan, t_ms, noise=LIDAR_NOISE):
    """One revolution (360 rays, robot frame, counter-clockwise from ahead) as 30 LD19 packets."""
    out = bytearray()
    for k in range(30):
        p = bytearray(struct.pack("<BBHH", 0x54, 0x2C, 3600, k * 1200))
        for j in range(12):
            d = scan[(90 - (12 * k + j)) % RAYS]
            if d < LIDAR_RANGE: d = max(0.03, d + random.gauss(0.0, noise)) if noise else d
            p += struct.pack("<HB", int(d * 1000), 200) if d < LIDAR_RANGE else struct.pack("<HB", 0, 0)
        p += struct.pack("<HH", (12 * k + 11) * 100, (t_ms + k * 100 // 30) % 30000)
        p.append(ld_crc(p))
        out += p
    return bytes(out)

# The pan-tilt camera (URDF: pt_base_link .. pt_camera_link; pointed by the gimbal's servos), what Waveshare's
# app streams: a column raycaster over the same room, boxes and a checkered floor, rendered small
# and served as a stream of PPM images (/camera.ppm) that ffmpeg (sbc-emu's --camera-source) reads.
CAM_X, CAM_Z, CAM_HFOV = 0.039, 0.231, math.radians(120)
WALL_H = 0.4                                          # as the page draws them
CAM_W, CAM_H = 320, 240
SEG_LOOK = [(0.40, (0x3b, 0x44, 0x50))] * 4 + [(b[4], tuple(int(b[5][i:i + 2], 16) for i in (1, 3, 5))) for b in BOXES for _ in range(4)]

def render_camera(x, y, th, pan=0.0, tilt=0.0, light=0.0, headlights=0.0):
    """One RGB frame (CAM_W x CAM_H) from the camera; pan, tilt in radians (left, up positive);
    light 0..1: the LED beside the camera (IO5), lighting what is in front of it, falling off with distance;
    headlights 0..1: the chassis's two front lights (IO4), along the rover's heading whatever the gimbal does."""
    W, H = CAM_W, CAM_H
    f = (W / 2) / math.tan(CAM_HFOV / 2)
    ox, oy = x + CAM_X * math.cos(th), y + CAM_X * math.sin(th)
    yaw, hz = th + pan, H / 2 + f * math.tan(tilt)
    buf = bytearray(W * H * 3)
    sky = bytes((0x14, 0x18, 0x1e))
    top = max(0, min(H, int(hz) + 1))
    # per floor row: the forward distance it shows
    rowd = [CAM_Z * f / (r + 0.5 - hz) if r + 0.5 > hz else 0.0 for r in range(H)]
    # the LED's beam: brightest along the camera's axis (a cone of about 35 degrees), falling off
    # with the square of the distance past about a metre (a small LED, an assumption)
    vrel = [math.atan2(r + 0.5 - H / 2, f) for r in range(H)]
    def beam(h_ang, v_ang, dist, world):
        g = 1.0 + light * 3.0 * math.exp(-(h_ang * h_ang + v_ang * v_ang) / 0.38) / (1.0 + (dist / 0.9) ** 2)
        if headlights:
            off = math.atan2(math.sin(world - th), math.cos(world - th))      # off the rover's heading
            g += headlights * 2.2 * math.exp(-off * off / 0.45) / (1.0 + (dist / 1.1) ** 2)
        return g
    for c in range(W):
        rel = math.atan2(W / 2 - c - 0.5, f)
        a = yaw + rel
        dx, dy, cr = math.cos(a), math.sin(a), math.cos(rel)
        for r in range(top):
            i = (r * W + c) * 3; buf[i:i + 3] = sky
        for r in range(top, H):
            g = rowd[r] / cr
            px, py = ox + g * dx, oy + g * dy
            v = 0x5a if (int(math.floor(px * 2)) + int(math.floor(py * 2))) & 1 else 0x46
            fog = 1.0 / (1.0 + 0.12 * g)
            v = int(v * fog + 0x14 * (1 - fog))
            i = (r * W + c) * 3
            if light or headlights:
                # the lamps are warm yellow: their added light is stronger in red than in blue
                k = beam(rel, vrel[r], g, a) - 1.0
                buf[i] = min(255, int(v * (1 + k))); buf[i + 1] = min(255, int(v * (1 + 0.88 * k))); buf[i + 2] = min(255, int((v + 4) * (1 + 0.55 * k)))
            else:
                buf[i] = v; buf[i + 1] = v; buf[i + 2] = v + 4 if v < 251 else v
        hits = []
        for k, ((ax, ay), (bx, by)) in enumerate(SEGS):
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-12: continue
            t = ((ax - ox) * ey - (ay - oy) * ex) / den
            u = ((ax - ox) * dy - (ay - oy) * dx) / den
            if t > 0.02 and 0 <= u <= 1:
                n = abs(ey * dx - ex * dy) / math.hypot(ex, ey)   # facing the ray: brighter
                hits.append((t, k, n))
        for t, k, n in sorted(hits, reverse=True):
            h, (cr0, cg0, cb0) = SEG_LOOK[k]
            d = t * cr
            r0 = max(0, int(hz - f * (h - CAM_Z) / d)); r1 = min(H, int(hz + f * CAM_Z / d) + 1)
            if r0 >= r1: continue
            fog = 1.0 / (1.0 + 0.12 * t); lit = (0.55 + 0.45 * n) * fog
            k = beam(rel, 0.0, t, a) - 1.0 if light or headlights else 0.0      # warm lamp light, as on the floor
            col = bytes((min(255, int(cr0 * lit * (1 + k) + 0x14 * (1 - fog))), min(255, int(cg0 * lit * (1 + 0.88 * k) + 0x18 * (1 - fog))), min(255, int(cb0 * lit * (1 + 0.55 * k) + 0x1e * (1 - fog)))))
            for r in range(r0, r1):
                i = (r * W + c) * 3; buf[i:i + 3] = col
    return bytes(buf)

# The camera picture is OUT_W x OUT_H. The 3D page's camera mode (index.html?camera=1, opened headless by
# run-viewer.sh) renders the very scene the page shows from the pan-tilt camera and POSTs each frame here
# (/camera_frame, raw RGB). While none is fresh, the raycaster above stands in, doubled to the same size.
OUT_W, OUT_H = 2 * CAM_W, 2 * CAM_H
FRAME_FRESH = 1.0                                     # s a page frame stays the picture

def double(rgb, w, h):
    out = []
    for y in range(h):
        row = rgb[y * w * 3:(y + 1) * w * 3]
        wide = b"".join(row[i:i + 3] * 2 for i in range(0, len(row), 3))
        out += (wide, wide)
    return b"".join(out)

def camera_ppm(r):
    with r.lock:
        x, y, th = r.x, r.y, r.th
        pan, tilt = -math.radians(r.pt[0]), math.radians(r.pt[1])   # render_camera: pan + left
        light, headlights = r.led[1], r.led[0]
        frame = r.cam_frame if time.monotonic() - r.cam_frame_t < FRAME_FRESH else None
    if frame is None: frame = double(render_camera(x, y, th, pan, tilt, light, headlights), CAM_W, CAM_H)
    return b"P6\n%d %d\n255\n" % (OUT_W, OUT_H) + frame

def lidar_loop(r, host, port):
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port)); srv.listen(1)
    while True:
        c, _ = srv.accept()
        print("[sim] lidar reader connected", flush=True)
        c.settimeout(1.0)
        try:
            last = None
            while True:
                time.sleep(0.02)
                scan = r.scan
                if scan is last or len(scan) != RAYS: continue
                last = scan
                c.sendall(ld19_packets(scan, int(time.monotonic() * 1000)))
        except OSError: pass
        c.close()
        print("[sim] lidar reader disconnected", flush=True)

class Events:
    """An NDJSON stream of what the simulation sees, for scripts/agent-run.py's run
    directory: the Orin's command lines (node 1), the ESP32's UART lines (node 2) and the
    physics' pose (node 3, 10 Hz).  `t` is time.monotonic() in nanoseconds, the clock the
    orchestrator stamps the consoles with; it rebases every stream to the run's start."""
    ORIN, ESP32, WORLD, PAGE = 1, 2, 3, 4

    def __init__(self, path):
        self.f = open(path, "w") if path else None
        self.lock = threading.Lock()

    def emit(self, node, kind, **fields):
        if self.f is None: return
        rec = {"t": time.monotonic_ns(), "node": node, "type": kind}
        rec.update(fields)
        line = json.dumps(rec, separators=(",", ":")) + "\n"
        with self.lock:
            self.f.write(line); self.f.flush()


class World:
    def __init__(self, events=None):
        self.events = events or Events(None)
        self.lock = threading.Lock()
        self.esp = None; self.orin_q = None; self.orin = False; self.board = False
        self.dropped_lines = 0                    # ESP32 lines the Orin did not read in time
        self.pt = [0.0, 0.0]                      # gimbal pan, tilt (degrees, firmware convention)
        self.led = [0.0, 0.0]                     # LED lights IO4, IO5 (0..1)
        self.clients = []
        self.cam_frame, self.cam_frame_t = None, 0.0      # the latest picture from the 3D page's camera mode
        self.last_cmd = {"src": "-", "line": ""}
        self.pack = 11.8                          # the pack's open-circuit volts (POST /battery)
        self.reset()

    def reset(self):
        self.x = self.y = self.th = 0.0          # truth
        self.vx = self.vy = 0.0; self.ax = self.ay = 0.0; self.w = 0.0; self.v = 0.0
        self.wheel = [0.0, 0.0]; self.duty = [0.0, 0.0]; self.bumped = False
        self.ox = self.oy = self.oth = 0.0       # the firmware's odometry, integrated
        self.last_od = None; self.fb = {}
        self.scan = []; self.amps = 0.25

    def publish(self, msg):
        data = json.dumps(msg, separators=(",", ":"))
        with self.lock:
            for q in list(self.clients):
                try: q.put_nowait(data)
                except queue.Full: pass

    def send_esp(self, line, src):
        with self.lock: esp = self.esp
        if esp is None: return False
        try: esp.sendall(line)
        except OSError: return False
        self.last_cmd = {"src": src, "line": line.decode(errors="replace").strip()[:120]}
        for one in line.decode(errors="replace").splitlines():
            if one.strip():
                self.events.emit(Events.ORIN if src == "orin" else Events.PAGE, "log", line=one.strip()[:400])
        return True

    # --- physics ---
    def step(self, dt):
        u = [0.0 if abs(d) <= DEAD else math.copysign((abs(d) - DEAD) / (1 - DEAD), d) for d in self.duty]
        if self.bumped:
            # pushing against something: the body is held, the wheels spin up freely (slipping)
            k = 1 - math.exp(-dt / TAU)
            for i in range(2): self.wheel[i] += (u[i] * FULL - self.wheel[i]) * k
            self.v, self.w = 0.0, 0.0
        else:
            f = [F_MAX * (u[i] - self.wheel[i] / FULL) for i in range(2)]
            self.v += (f[0] + f[1]) / MASS * dt
            torque = (f[1] - f[0]) * TRACK / 2
            if self.w == 0.0 and abs(torque) <= SCRUB: pass          # the tyres stick: no yaw
            else:
                fric = SCRUB * (math.copysign(1, self.w) if self.w else math.copysign(1, torque))
                w = self.w + (torque - fric) / YAW_I * dt
                self.w = 0.0 if self.w and w * self.w < 0 else w        # friction stops it, never reverses it
            # the wheels turn with the body; turning, the tyres slip (SLIP) and the encoders over-count it
            half = self.w * TRACK * SLIP / 2
            self.wheel = [self.v - half, self.v + half]
            if all(x == 0 for x in u) and abs(self.v) < 1e-3 and abs(self.w) < 1e-3: self.v = self.w = 0.0; self.wheel = [0.0, 0.0]
        if self.bumped:
            # held while the wheels still push the body into the obstacle: probe the motion they ask
            # for.  (Testing the held position instead cleared the flag on every other step, so the
            # 10 Hz pose samples, every 20th step, never showed a bump.)
            vi, th, w = (self.wheel[0] + self.wheel[1]) / 2, self.th, 0.0
            probe = math.copysign(max(abs(vi) * dt, 1e-3), vi)
            self.bumped = abs(vi) > 1e-3 and collides(self.x + probe * math.cos(th), self.y + probe * math.sin(th))
            nx, ny = self.x, self.y
        else:
            w = self.w
            th = self.th + w * dt
            nx, ny = self.x + self.v * math.cos(th) * dt, self.y + self.v * math.sin(th) * dt
            self.bumped = collides(nx, ny)
            if self.bumped: nx, ny = self.x, self.y       # blocked: the wheels spin, the body stays
        vx, vy = (nx - self.x) / dt, (ny - self.y) / dt
        a = 1 - math.exp(-dt / 0.02)                    # smooth the finite difference a little
        self.ax += ((vx - self.vx) / dt - self.ax) * a; self.ay += ((vy - self.vy) / dt - self.ay) * a
        self.x, self.y, self.th, self.vx, self.vy, self.w = nx, ny, th, vx, vy, w
        # four motors, two per side: a rough load curve, more when pushing against something
        load = sum(abs(d) for d in self.duty) * (1.6 if self.bumped else 1.0)
        self.amps = 0.25 + 0.9 * load

    def board_line(self):
        h = self.th / 2
        return json.dumps({"speed": [round(self.wheel[0], 5), round(self.wheel[1], 5)],
                           "q": [math.cos(h), 0, 0, math.sin(h)], "w": [0, 0, self.w],
                           "a": [self.ax, self.ay, 0], "bat": [round(self.pack - 0.08 * self.amps, 3), round(self.amps, 3)]},
                          separators=(",", ":")) + "\n"

    def odometry(self, fb):
        try: odl, odr = float(fb["odl"]) / 100.0, float(fb["odr"]) / 100.0
        except (KeyError, TypeError, ValueError): return
        if self.last_od is not None:
            dl, dr = odl - self.last_od[0], odr - self.last_od[1]
            if abs(dl) < 1.0 and abs(dr) < 1.0:
                d, dth = (dl + dr) / 2, (dr - dl) / TRACK
                self.ox += d * math.cos(self.oth + dth / 2); self.oy += d * math.sin(self.oth + dth / 2); self.oth += dth
        self.last_od = (odl, odr); self.fb = fb

def physics_loop(r):
    period, t, n = 1 / HZ, time.monotonic(), 0
    while True:
        t += period
        time.sleep(max(0.0, t - time.monotonic()))
        with r.lock: r.step(period)
        n += 1
        if n % (HZ // 10) == 0:                         # 10 Hz: the pose, for the run directory
            r.events.emit(Events.WORLD, "pose", x=round(r.x, 4), y=round(r.y, 4), th=round(r.th, 4),
                          v=round(r.v, 4), w=round(r.w, 4), wheel=[round(r.wheel[0], 4), round(r.wheel[1], 4)],
                          duty=[round(r.duty[0], 3), round(r.duty[1], 3)], bumped=r.bumped,
                          ox=round(r.ox, 4), oy=round(r.oy, 4), oth=round(r.oth, 4))
        if n % (HZ // 10) == 0:                         # 10 Hz: lidar scan
            ox, oy = r.x + LIDAR_X * math.cos(r.th), r.y + LIDAR_X * math.sin(r.th)
            r.scan = [round(MAST_RAYS[i] if i in MAST_RAYS else ray(ox, oy, r.th + 2 * math.pi * i / RAYS), 3) for i in range(RAYS)]
        if n % (HZ // 25) == 0:                         # 25 Hz: the page
            r.publish({"x": r.x, "y": r.y, "th": r.th, "ox": r.ox, "oy": r.oy, "oth": r.oth,
                       "wheel": r.wheel, "duty": r.duty, "bumped": r.bumped, "amps": r.amps,
                       "fb": r.fb, "cmd": r.last_cmd, "orin": r.orin, "board": r.board, "dropped": r.dropped_lines, "pt": r.pt, "led": r.led,
                       "scan": r.scan if n % (HZ // 10) == 0 else None})

def board_loop(r, host, port):
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port)); srv.listen(1)
    print(f"[sim] waiting for the board on {host}:{port}", flush=True)
    while True:
        c, _ = srv.accept(); c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print("[sim] board connected", flush=True)
        r.board = True
        stop = threading.Event()
        def tx():
            while not stop.is_set():
                try: c.sendall(r.board_line().encode())
                except OSError: return
                time.sleep(0.005)
        threading.Thread(target=tx, daemon=True).start()
        buf = b""
        while True:
            try: data = c.recv(4096)
            except OSError: data = b""
            if not data: break
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                try: m = json.loads(line)
                except ValueError: continue
                d = m.get("duty") if isinstance(m, dict) else None
                if isinstance(d, list) and len(d) == 2 and all(isinstance(v, (int, float)) for v in d):
                    r.duty = [max(-1.0, min(1.0, float(v))) for v in d]
                # the gimbal servos' present angles, degrees in the firmware's convention (T:133 X/Y:
                # pan + right, tilt + up; the URDF's joint angles, as Waveshare's ugv_driver sends them)
                pt = m.get("pt") if isinstance(m, dict) else None
                if isinstance(pt, list) and len(pt) == 2 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in pt):
                    r.pt = [float(pt[0]), float(pt[1])]
                # the LED lights' brightness 0..1: IO4 by the depth camera, IO5 by the USB camera (T:132)
                led = m.get("led") if isinstance(m, dict) else None
                if isinstance(led, list) and len(led) == 2 and all(isinstance(v, (int, float)) and math.isfinite(v) for v in led):
                    r.led = [max(0.0, min(1.0, float(v))) for v in led]
        stop.set(); c.close(); r.board = False; r.duty = [0.0, 0.0]
        print("[sim] board disconnected", flush=True)

def esp_loop(r, host, port):
    while True:
        try: s = socket.create_connection((host, port))
        except OSError: time.sleep(0.5); continue
        print(f"[sim] ESP32 UART0 at {host}:{port}", flush=True)
        with r.lock: r.esp = s
        buf = b""
        while True:
            try: data = s.recv(4096)
            except OSError: data = b""
            if not data: break
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                # to the Orin by whole lines: a host that stops reading loses whole messages, never
                # half of one (on the robot the UART's DMA keeps up; a cut line can still parse as
                # JSON with keys missing, which Waveshare's ugv_bringup does not survive)
                with r.lock: oq = r.orin_q
                if oq is not None:
                    try: oq.put_nowait(line + b"\n")
                    except queue.Full: r.dropped_lines += 1
                text = line.decode(errors="replace").strip()
                if text: r.events.emit(Events.ESP32, "log", line=text[:400])
                if text.startswith("{"):
                    try: msg = json.loads(text)
                    except ValueError: msg = None
                    if isinstance(msg, dict) and msg.get("T") == 1001: r.odometry(msg); continue
                if text: r.publish({"log": text[:200]})
            if len(buf) > 65536: buf = b""
        with r.lock: r.esp = None
        print("[sim] ESP32 link closed; reconnecting", flush=True)
        time.sleep(0.5)

def orin_loop(r, host, port):
    srv = socket.socket(); srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port)); srv.listen(1)
    print(f"[sim] waiting for the Orin on {host}:{port}", flush=True)
    while True:
        c, _ = srv.accept()
        print("[sim] Orin connected", flush=True)
        q = queue.Queue(maxsize=4096)                 # lines
        def writer():
            while True:
                data = q.get()
                if data is None: return
                try: c.sendall(data)
                except OSError: return
        threading.Thread(target=writer, daemon=True).start()
        with r.lock: r.orin, r.orin_q = True, q
        while True:
            try: data = c.recv(4096)
            except OSError: data = b""
            if not data: break
            r.send_esp(data, "orin")
        with r.lock: r.orin, r.orin_q = False, None
        try: q.put_nowait(None)
        except queue.Full: pass
        c.close()
        print("[sim] Orin disconnected", flush=True)

def make_handler(r, root):
    world = json.dumps({"world": {"room": ROOM, "boxes": BOXES, "lidar_x": LIDAR_X}})
    class H(SimpleHTTPRequestHandler):
        def __init__(self, *a, **k): super().__init__(*a, directory=root, **k)
        def log_message(self, *a): pass
        def end_headers(self):
            self.send_header("Cache-Control", "no-store"); super().end_headers()
        def do_GET(self):
            if self.path == "/camera.ppm":                  # the camera, ~15 frames/s until the reader goes
                self.send_response(200)
                self.send_header("Content-Type", "image/x-portable-pixmap"); self.end_headers()
                try:
                    while True:
                        t0 = time.monotonic()
                        self.wfile.write(camera_ppm(r)); self.wfile.flush()
                        time.sleep(max(0.0, 1 / 15 - (time.monotonic() - t0)))
                except OSError: pass
                return
            if self.path != "/events": return super().do_GET()
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream"); self.end_headers()
            q = queue.Queue(maxsize=256)
            with r.lock: r.clients.append(q)
            try:
                self.wfile.write(f"data: {world}\n\n".encode()); self.wfile.flush()
                while True:
                    try: data = q.get(timeout=5)
                    except queue.Empty: data = None
                    self.wfile.write(b": ping\n\n" if data is None else f"data: {data}\n\n".encode())
                    self.wfile.flush()
            except OSError: pass
            finally:
                with r.lock: r.clients.remove(q)
        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            if self.path == "/camera_frame":
                if n != OUT_W * OUT_H * 3: self.send_error(400); return
                data = self.rfile.read(n)
                with r.lock: r.cam_frame, r.cam_frame_t = data, time.monotonic()
                self.send_response(204); self.end_headers(); return
            if self.path == "/reset":
                with r.lock: r.reset()
                self.send_response(204); self.end_headers(); return
            if self.path in ("/place", "/battery"):       # scripts/agent-run.py's world.place / world.battery
                try: body = json.loads(self.rfile.read(n) or b"{}")
                except ValueError: self.send_error(400); return
                with r.lock:
                    if self.path == "/place":
                        r.reset()
                        r.x, r.y, r.th = (float(body.get(k, 0.0)) for k in ("x", "y", "th"))
                        r.ox, r.oy, r.oth = r.x, r.y, r.th
                    else:
                        r.pack = float(body["volts"])
                self.send_response(204); self.end_headers(); return
            if self.path != "/cmd" or not 0 < n <= 512: self.send_error(400); return
            try: msg = json.loads(self.rfile.read(n))
            except ValueError: self.send_error(400); return
            if not isinstance(msg, dict) or "T" not in msg: self.send_error(400); return
            ok = r.send_esp((json.dumps(msg, separators=(",", ":")) + "\n").encode(), "page")
            self.send_response(204 if ok else 503); self.end_headers()
    return H

def hostport(s):
    h, p = s.rsplit(":", 1); return h, int(p)

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--esp", default="127.0.0.1:5501", help="esp32sim --uart-tcp address")
    ap.add_argument("--orin", default="127.0.0.1:5500", help="where the Orin's --rover-uart connects")
    ap.add_argument("--board", default="127.0.0.1:5600", help="where esp32sim's board sim= link connects")
    ap.add_argument("--lidar", default="127.0.0.1:5700", help="the D500's byte stream, for sbc-emu's --usb-serial")
    ap.add_argument("--http", default="127.0.0.1:8000")
    ap.add_argument("--events", help="write what the simulation sees as NDJSON (scripts/agent-run.py)")
    a = ap.parse_args()
    r = World(Events(a.events))
    for fn, addr in ((esp_loop, a.esp), (orin_loop, a.orin), (board_loop, a.board), (lidar_loop, a.lidar)):
        threading.Thread(target=fn, args=(r, *hostport(addr)), daemon=True).start()
    threading.Thread(target=physics_loop, args=(r,), daemon=True).start()
    h, p = hostport(a.http)
    srv = ThreadingHTTPServer((h, p), make_handler(r, os.path.dirname(os.path.abspath(__file__))))
    srv.daemon_threads = True
    print(f"[sim] open http://{h}:{p}/", flush=True)
    srv.serve_forever()

if __name__ == "__main__":
    main()
