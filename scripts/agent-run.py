#!/usr/bin/env python3
# /// script
# requires-python = ">=3.9"
# dependencies = ["pyyaml>=6"]
# ///
"""agent-run.py — run a rover scenario and leave an agent-sim run directory.

    uv run scripts/agent-run.py scenarios/02-drive-straight.yaml --run-dir out/02
    uv run scripts/agent-run.py --script scripts/link-check.txt --run-dir out/link   (an sbc-emu script)

A scenario is an agent-sim/0.3 scenario file (https://github.com/joakimeriksson/agent-sim-protocol,
SPEC.md): `expect` entries reached in order, each with optional `then` actions; `invariants`
checked on every event; timed `actions`; trailing `metric` entries.  scenarios/README.md lists
the rover's ten and the extensions they use, marked (ext) below.

The run is what run-viewer.sh runs: the ESP32 (esp32sim, Waveshare's factory firmware) with its
motors, IMU and battery in viewer/sim.py's physics, and, when the scenario mentions node 1 or
`orin.shell`, the Orin (sbc-emu) on the UART wire.  The three processes run free on sockets, so
`t` is wall-clock nanoseconds since launch from one clock (time.monotonic) in every process.
Events are merged through an 80 ms reorder buffer, then evaluated and written in `t` order.

Nodes: 1 the Orin (its console, stream `console`; the lines it writes to the ESP32, stream
`uart`), 2 the ESP32 (console, and its UART lines, stream `uart`), 3 the world (`pose`, 10 Hz),
4 the 3D page / `esp32.json` (the lines it sends to the ESP32).

Conditions: log_contains, log_matches (text/regex, node, stream (ext), count), event_match
(ext: {type, node, where, for_ms}; for_ms holds it: true on every event of that type and node
for that long), all_of, metric (path and `between` are ext), and in invariants
no_event (with `where`, ext).  `where` maps a field path to a value or {op: value}; ops are
== != < <= > >= between; `json.X` addresses a log line parsed as JSON.

Actions: orin.shell {line}, esp32.json {msg}, world.reset, world.place {x, y, th},
world.battery {volts}.  A `then` action may carry not_before_ms (a floor on run time).

Scenario keys of roversim's own: include (G11), repeat (G4: rep-1..N and aggregate.json with
per_run), expected_verdict (a hint for a vector's meta.json).

Exit codes are the spec's: 0 pass, 1 assertion failed (or a metric unavailable), 2 bad
scenario, 4 a simulator died, 6 wall-clock timeout.
Inputs as run-viewer.sh: SBC_EMU, ESP32SIM, ESP32_ROM, ESP32_FW (factory | source).
"""
import argparse, copy, hashlib, heapq, itertools, json, os, queue, re, subprocess, sys, threading, time
import urllib.error, urllib.request

try:
    import yaml
except ImportError:
    yaml = None

HERE = os.path.dirname(os.path.abspath(__file__))
ROVER = os.path.dirname(HERE)
PROTOCOL = "agent-sim/0.3"
ORIN, ESP32, WORLD, PAGE = 1, 2, 3, 4          # viewer/sim.py's Events
NODES = {ORIN: {"name": "orin", "simulator": "sbc-emu", "board": "jetson-orin-nano-4gb"},
         ESP32: {"name": "esp32", "simulator": "esp32sim", "board": "waveshare-ros-driver"},
         WORLD: {"name": "world", "simulator": "viewer/sim.py", "board": "physics"},
         PAGE: {"name": "page", "simulator": "viewer/sim.py", "board": "http /cmd"}}
REORDER_NS = 80_000_000          # late enough for the 5 ms tail, early enough for `then` as a controller
EVENT_CONDS = {"log_contains", "log_matches", "event_match", "all_of"}
OPS = {"==", "!=", "<", "<=", ">", ">=", "between"}
SCENARIO_KEYS = {"title", "description", "simulator", "timeout", "expect", "invariants", "actions", "repeat",
                 "include", "expected_verdict", "config", "protocol", "version", "seed", "firmware"}
ACTIONS = {
    "orin.shell": {"node": ORIN, "args": {"line": "string"}, "does": "types a line into the Orin's console (and Enter)"},
    "esp32.json": {"node": ESP32, "args": {"msg": "object"}, "does": "sends a JSON command to the ESP32's UART, as the 3D page does (node 4's path)"},
    "world.reset": {"node": WORLD, "args": {}, "does": "the rover back to the origin, at rest"},
    "world.place": {"node": WORLD, "args": {"x": "number", "y": "number", "th": "number"}, "does": "puts the rover at a pose, at rest"},
    "world.battery": {"node": WORLD, "args": {"volts": "number"}, "does": "sets the pack's open-circuit voltage the ESP32's INA219 reads"},
}


class ConfigError(Exception):
    pass


class Fail(Exception):
    """The run ends: verdict, termination reason, exit code, message."""
    def __init__(self, verdict, reason, code, msg):
        super().__init__(msg)
        self.verdict, self.reason, self.code, self.msg = verdict, reason, code, msg


# ---------------------------------------------------------------- scenario files

def load_file(path):
    text = open(path).read()
    if yaml is not None:
        return yaml.safe_load(text)
    try:
        return json.loads(text)
    except ValueError:
        raise ConfigError(f"{path}: reading YAML needs PyYAML; run with `uv run scripts/agent-run.py …`")


def merge(base, over):
    out = copy.deepcopy(base)
    for k, v in over.items():
        out[k] = merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else copy.deepcopy(v)
    return out


def load_scenario(path, seen=()):
    sc = load_file(path)
    if not isinstance(sc, dict):
        raise ConfigError(f"{path}: a scenario is a mapping")
    if "include" in sc:                                          # G11 (ext)
        inc = os.path.join(os.path.dirname(os.path.abspath(path)), sc["include"])
        if inc in seen:
            raise ConfigError(f"{path}: include loop through {inc}")
        base = load_scenario(inc, seen + (inc,))
        base.pop("title", None)
        sc = merge(base, {k: v for k, v in sc.items() if k != "include"})
        sc["included"] = os.path.relpath(inc, ROVER)
    return sc


def script_scenario(script):
    """An sbc-emu script as a scenario: its wait-serial markers, in order, on the Orin's console;
    a final `RESULT=` marker must read RESULT=OK."""
    marks = [m.group(1) for line in open(script) if (m := re.match(r"\s*wait-serial\s+(.+?)\s*$", line))]
    expect = [{"log_contains": {"node": ORIN, "text": "RESULT=OK" if m == "RESULT=" else m}} for m in marks]
    return {"title": f"sbc-emu script {os.path.basename(script)}", "simulator": "roversim",
            "config": {"script": os.path.relpath(script, ROVER)}, "expect": expect,
            "invariants": [{"no_event": {"type": "log", "node": ORIN, "text": "Kernel panic"}}]}


def from_replay(sc):
    """A scenario.replay.yaml run again: its recorded actions at their recorded times."""
    acts = sc.get("actions") or []
    if acts and all("action_seq" in a for a in acts):
        sc = dict(sc)
        sc["actions"] = [{"at_ms": a["t"] / 1e6, "name": a["name"], "args": a.get("args", {}),
                          **({"node": a["node"]} if "node" in a else {})} for a in acts]
    return sc


def cond_key(entry, where):
    keys = [k for k in entry if k not in ("then",)]
    if len(keys) != 1:
        raise ConfigError(f"{where}: one condition per entry, found {keys}")
    return keys[0]


def check_where(w, where):
    if not isinstance(w, dict):
        raise ConfigError(f"{where}: `where` is a mapping of field paths")
    for path, spec in w.items():
        if isinstance(spec, dict) and spec and not set(spec) <= OPS:
            raise ConfigError(f"{where}: unknown ops {sorted(set(spec) - OPS)} on {path}")
        if isinstance(spec, dict) and "between" in spec and not (isinstance(spec["between"], list) and len(spec["between"]) == 2):
            raise ConfigError(f"{where}: between takes [lo, hi]")


def check_event_cond(key, a, where):
    if key == "all_of":
        if not isinstance(a, list) or len(a) < 2:
            raise ConfigError(f"{where}: all_of takes a list of two or more")
        for i, m in enumerate(a):
            k = cond_key(m, f"{where}.all_of[{i}]")
            if k not in EVENT_CONDS - {"all_of"}:
                raise ConfigError(f"{where}.all_of[{i}]: {k} cannot be a member (R11)")
            check_event_cond(k, m[k], f"{where}.all_of[{i}]")
        return
    if not isinstance(a, dict):
        raise ConfigError(f"{where}: {key} takes a mapping")
    if key == "log_contains" and "text" not in a:
        raise ConfigError(f"{where}: log_contains needs text")
    if key == "log_matches":
        try:
            re.compile(a["regex"])
        except (KeyError, re.error) as e:
            raise ConfigError(f"{where}: log_matches regex: {e}")
    if key == "event_match":
        check_where(a.get("where", {}), where)


def validate(sc, metric_names):
    unknown = set(sc) - SCENARIO_KEYS - {"included"}
    if unknown:
        raise ConfigError(f"unknown scenario keys {sorted(unknown)}")
    expect = sc.get("expect") or []
    if not expect:
        raise ConfigError("a scenario needs `expect`")
    seen_metric = False
    for i, e in enumerate(expect):
        k = cond_key(e, f"expect[{i}]")
        if k == "metric":
            seen_metric = True
            m = e[k]
            if m.get("name") not in metric_names:
                raise ConfigError(f"expect[{i}]: unknown metric {m.get('name')!r}; roversim has {sorted(metric_names)}")
            if m.get("op") not in OPS:
                raise ConfigError(f"expect[{i}]: metric op {m.get('op')!r}")
            continue
        if seen_metric:
            raise ConfigError(f"expect[{i}]: metric entries are trailing")
        if k not in EVENT_CONDS:
            raise ConfigError(f"expect[{i}]: roversim has no condition {k!r}")
        check_event_cond(k, e[k], f"expect[{i}]")
        for j, act in enumerate(e.get("then") or []):
            check_action(act, f"expect[{i}].then[{j}]")
    for i, inv in enumerate(sc.get("invariants") or []):
        k = cond_key(inv, f"invariants[{i}]")
        if k != "no_event":
            raise ConfigError(f"invariants[{i}]: roversim's invariants are no_event")
        if "regex" in inv[k]:
            re.compile(inv[k]["regex"])
        check_where(inv[k].get("where", {}), f"invariants[{i}]")
    for i, act in enumerate(sc.get("actions") or []):
        check_action(act, f"actions[{i}]")


def check_action(act, where):
    if act.get("name") not in ACTIONS:
        raise ConfigError(f"{where}: unknown action {act.get('name')!r}; roversim has {sorted(ACTIONS)}")


def uses_orin(sc):
    blob = json.dumps({k: sc.get(k) for k in ("expect", "invariants", "actions")})
    return '"orin.shell"' in blob or re.search(r'"node": 1[,}]', json.dumps(
        {k: sc.get(k) for k in ("expect",)})) is not None or bool((sc.get("config") or {}).get("script"))


# ---------------------------------------------------------------- matching

def field(ev, path):
    if path.startswith("json."):
        if ev.get("type") != "log":
            return None
        if "_json" not in ev:
            try:
                ev["_json"] = json.loads(ev["line"]) if ev["line"].startswith("{") else None
            except ValueError:
                ev["_json"] = None
        cur, path = ev["_json"], path[5:]
    else:
        cur = ev
    for part in path.split("."):
        if isinstance(cur, dict):
            cur = cur.get(part)
        elif isinstance(cur, list) and part.isdigit() and int(part) < len(cur):
            cur = cur[int(part)]
        else:
            return None
    return cur


def compare(v, op, ref):
    if v is None or isinstance(v, (dict, list)) and op not in ("==", "!="):
        return False
    try:
        if op == "==": return v == ref
        if op == "!=": return v != ref
        if op == "<": return v < ref
        if op == "<=": return v <= ref
        if op == ">": return v > ref
        if op == ">=": return v >= ref
        if op == "between": return ref[0] <= v <= ref[1]
    except TypeError:
        return False
    return False


def test(v, spec):
    if isinstance(spec, dict) and spec and set(spec) <= OPS:
        return all(compare(v, op, ref) for op, ref in spec.items())
    return v == spec


def where_ok(ev, w):
    return all(test(field(ev, p), s) for p, s in (w or {}).items())


def log_ok(ev, a, regex=None):
    if ev["type"] != "log":
        return False
    if "node" in a and ev["node"] != a["node"]:
        return False
    if "stream" in a and ev.get("stream") != a["stream"]:
        return False
    line = ev["line"]
    if "text" in a and a["text"] not in line:
        return False
    if regex is not None and not regex.search(line):
        return False
    if "not_text" in a and a["not_text"] in line:
        return False
    return True


class Matcher:
    """One event condition over one window; feed() returns True on the event that completes it."""
    def __init__(self, key, a):
        self.key, self.a = key, a
        self.regex = re.compile(a["regex"]) if key == "log_matches" else None
        self.need = int(a.get("count", 1)) if isinstance(a, dict) else 1
        self.n = 0
        self.members = [Matcher(cond_key(m, "all_of"), m[cond_key(m, "all_of")]) for m in a] if key == "all_of" else None
        self.done = False

    def within_ms(self):
        if self.members:
            ws = [m.within_ms() for m in self.members if m.within_ms() is not None]
            return min(ws) if ws else None
        return self.a.get("within_ms")

    def feed(self, ev):
        if self.done:
            return False
        if self.members:
            for m in self.members:
                m.feed(ev)
            self.done = all(m.done for m in self.members)
            return self.done
        a = self.a
        if self.key in ("log_contains", "log_matches"):
            hit = log_ok(ev, a, self.regex)
        else:
            same = ("type" not in a or ev["type"] == a["type"]) and ("node" not in a or ev["node"] == a["node"])
            if not same:
                return False
            hit = where_ok(ev, a.get("where"))
            if "for_ms" in a:                 # (ext) held: true on every such event for for_ms
                if not hit:
                    self.held = None
                    return False
                if getattr(self, "held", None) is None:
                    self.held = ev["t"]
                hit = ev["t"] - self.held >= int(a["for_ms"] * 1e6)
        if hit:
            self.n += 1
            self.done = self.n >= self.need
        return self.done


def no_event_hit(ev, a, regex):
    if "type" in a and ev["type"] != a["type"]:
        return False
    if ev["type"] == "log" and ({"text", "regex", "not_text", "node", "stream"} & set(a)):
        if not log_ok(ev, a, regex):
            return False
    elif "node" in a and ev["node"] != a["node"]:
        return False
    return where_ok(ev, a.get("where"))


# ---------------------------------------------------------------- metrics

def num(v):
    try: return float(v)
    except (TypeError, ValueError): return None


def compute_metrics(events):
    cmds, fbs, poses = [], [], []
    for ev in events:
        if ev["type"] == "log" and ev["node"] in (ORIN, PAGE) and ev["line"].startswith("{"):
            try: m = json.loads(ev["line"])
            except ValueError: continue
            if isinstance(m, dict) and m.get("T") == 1: cmds.append((ev["t"], num(m.get("L")) or 0.0, num(m.get("R")) or 0.0))
        elif ev["type"] == "log" and ev["node"] == ESP32 and ev["line"].startswith("{"):
            try: m = json.loads(ev["line"])
            except ValueError: continue
            if isinstance(m, dict) and m.get("T") == 1001: fbs.append((ev["t"], m))
        elif ev["type"] == "pose":
            poses.append(ev)
    metrics = {}
    first_drive = next((t for t, l, r in cmds if l or r), None)
    first_motion = next((p["t"] for p in poses if first_drive is not None and p["t"] >= first_drive and abs(p["v"]) > 0.01), None)
    first_fb_motion = next((t for t, m in fbs if first_drive is not None and t >= first_drive and (num(m.get("L")) or num(m.get("R")))), None)
    metrics["command_to_motion_latency"] = {
        "unit": "ns",
        "definition": "from the first drive command on the wire (a T:1 line with a non-zero wheel speed, node 1 or 4) to the first pose sample (node 3, 10 Hz) with |v| > 0.01 m/s; null if the rover never moved",
        "value": (first_motion - first_drive) if (first_drive is not None and first_motion is not None) else None,
    }
    metrics["command_to_feedback_latency"] = {
        "unit": "ns",
        "definition": "from the first drive command on the wire to the first base feedback (a T:1001 line from node 2) reporting a non-zero wheel speed; null if none",
        "value": (first_fb_motion - first_drive) if (first_drive is not None and first_fb_motion is not None) else None,
    }
    moving = next((i for i, p in enumerate(poses) if first_drive is not None and p["t"] >= first_drive and any(p["duty"])), None)
    stop = None
    for i in range(moving if moving is not None else len(poses), len(poses)):
        if any(poses[i]["duty"]):
            continue
        rest = [p for p in poses[i:] if p["t"] - poses[i]["t"] <= 1_000_000_000]
        if rest[-1]["t"] - poses[i]["t"] >= 900_000_000 and not any(any(p["duty"]) for p in rest):
            stop = poses[i]["t"]; break
    metrics["heartbeat_stop_after"] = {
        "unit": "ns",
        "definition": "from the first drive command on the wire to the first pose sample after the motors ran from which the duty stays zero on both sides for 1 s (a PID passing through zero is not a stop); null if they never ran or never stopped",
        "value": (stop - first_drive) if stop is not None else None,
    }
    fw_path = 0.0; last = None
    for _, m in fbs:
        odl, odr = num(m.get("odl")), num(m.get("odr"))
        if odl is None or odr is None: continue
        if last is not None and abs(odl - last[0]) < 100 and abs(odr - last[1]) < 100:
            fw_path += abs((odl - last[0]) + (odr - last[1])) / 2 / 100.0      # cm -> m, both wheels
        last = (odl, odr)
    truth_path = 0.0
    for p0, p1 in zip(poses, poses[1:]):
        d = ((p1["x"] - p0["x"]) ** 2 + (p1["y"] - p0["y"]) ** 2) ** 0.5
        truth_path += d if d < 0.5 else 0.0        # a jump is world.place, not travel
    final_err = ((poses[-1]["ox"] - poses[-1]["x"]) ** 2 + (poses[-1]["oy"] - poses[-1]["y"]) ** 2) ** 0.5 if poses else None
    metrics["odometry_agreement"] = {
        "unit": "m",
        "definition": "the firmware's odometry against the physics' truth: firmware_path = the distance the base feedback's encoder odometry (odl, odr in cm, averaged) accumulated; truth_path = the pose samples' path length (jumps over 0.5 m between samples, world.place, excluded); final_error = the distance between the firmware's integrated position (ox, oy, as viewer/sim.py integrates its odometry) and the true position at the last sample; ratio = firmware_path / truth_path (1 = agreement; above 1 the encoders over-count, as skid-steer turns make them)",
        "value": {"firmware_path": round(fw_path, 4), "truth_path": round(truth_path, 4),
                  "ratio": round(fw_path / truth_path, 4) if truth_path > 0.01 else None,
                  "final_error": round(final_err, 4) if final_err is not None else None},
    }
    gaps = [b - a_ for (a_, _), (b, _) in zip(fbs, fbs[1:])]
    metrics["base_feedback"] = {
        "unit": "count",
        "definition": "the ESP32's base feedback lines (T:1001) seen on the wire: count, their mean period and the longest gap between two, in ns",
        "value": {"count": len(fbs), "mean_period": int(sum(gaps) / len(gaps)) if gaps else None, "max_gap": max(gaps) if gaps else None},
    }
    p = poses[-1] if poses else None
    metrics["final_pose"] = {
        "unit": "m, rad",
        "definition": "the physics' last pose sample: x, y, th (truth) and the drift from the start, sqrt(x^2 + y^2)",
        "value": {"x": p["x"], "y": p["y"], "th": p["th"], "drift": round((p["x"] ** 2 + p["y"] ** 2) ** 0.5, 4)} if p else None,
    }
    return metrics


METRIC_NAMES = set(compute_metrics([]))


def metric_value(metrics, cond):
    v = metrics[cond["name"]]["value"]
    for part in (cond.get("path") or "").split(".") if cond.get("path") else []:
        v = v.get(part) if isinstance(v, dict) else None
    return v


# ---------------------------------------------------------------- the processes

def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def git_describe(path):
    try:
        return subprocess.run(["git", "-C", path, "describe", "--always", "--dirty"],
                              capture_output=True, text=True, timeout=10).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return ""


class Console:
    """A process's stdout, line by line, stamped on arrival, into the bus and a raw log."""
    def __init__(self, proc, node, raw_path, bus):
        self.raw = open(raw_path, "w")
        self.thread = threading.Thread(target=self._read, args=(proc, node, bus), daemon=True)
        self.thread.start()

    def _read(self, proc, node, bus):
        for raw in proc.stdout:
            t = time.monotonic_ns()
            line = raw.decode(errors="replace").rstrip("\r\n")
            self.raw.write(line + "\n"); self.raw.flush()
            if line.strip():
                bus.put({"t": t, "node": node, "type": "log", "stream": "console", "line": line[:400]})
        self.raw.close()


def tail_events(path, bus, stop):
    """viewer/sim.py's --events file, followed as it grows."""
    while not os.path.exists(path) and not stop.is_set():
        time.sleep(0.02)
    if stop.is_set():
        return
    with open(path) as f:
        buf = ""
        while True:
            chunk = f.readline()
            if not chunk:
                if stop.is_set():
                    return
                time.sleep(0.005)
                continue
            buf += chunk
            if not buf.endswith("\n"):
                continue
            try:
                ev = json.loads(buf)
            except ValueError:
                ev = None
            buf = ""
            if ev:
                if ev["type"] == "log":
                    ev["stream"] = "uart"
                bus.put(ev)


class Rover:
    def __init__(self, run_dir, ports, with_orin, script, wall_s):
        self.run_dir = run_dir
        self.with_orin, self.script = with_orin, script
        sbc_emu = os.environ.get("SBC_EMU", os.path.join(ROVER, "..", "sbc-emu-orin-all"))
        esp32sim = os.environ.get("ESP32SIM", os.path.join(ROVER, "..", "esp32sim-rover"))
        self.esp32_rom = os.environ.get("ESP32_ROM", os.path.expanduser("~/.espressif/tools/esp-rom-elfs/20241011/esp32_rev300_rom.elf"))
        factory = os.path.join(ROVER, "cache", "factory-fw", "flash.bin")
        src_fw = os.path.join(ROVER, "firmware", "build-src", ".pio", "build", "general_driver")
        use_factory = os.environ.get("ESP32_FW", "factory") == "factory" and os.path.exists(factory) and os.path.getsize(factory) > 0
        if use_factory:
            self.esp_image = ["--flash-image", factory]
            firmware = [{"path": os.path.relpath(factory, ROVER), "node": ESP32, "type": "esp32 flash image (Waveshare factory build)"}]
        else:
            self.esp_image = ["--bootloader", f"{src_fw}/bootloader.bin", "--ptable", f"{src_fw}/partitions.bin", "--app", f"{src_fw}/firmware.bin"]
            firmware = [{"path": os.path.relpath(f"{src_fw}/{n}", ROVER), "node": ESP32, "type": t}
                        for n, t in (("bootloader.bin", "esp32 bootloader"), ("partitions.bin", "esp32 partition table"), ("firmware.bin", "esp32 app (ugv_base_ros from source)"))]
        self.kernel = os.path.join(sbc_emu, "cache", "jetson-r3644", "Image")
        self.initrd = os.path.join(sbc_emu, "cache", "jetson-orin-nano", "initramfs.cpio.gz")
        if with_orin:
            firmware += [{"path": os.path.relpath(self.kernel, ROVER), "node": ORIN, "type": "Jetson Orin Nano kernel (L4T r36.4.4)"},
                         {"path": os.path.relpath(self.initrd, ROVER), "node": ORIN, "type": "Jetson Orin Nano initramfs"}]
        missing = [fw["path"] for fw in firmware if not os.path.exists(os.path.join(ROVER, fw["path"]))]
        for exe in ([os.path.join(esp32sim, "target/release/esp32sim")] + ([os.path.join(sbc_emu, "target/release/sbc-emu")] if with_orin else [])):
            if not os.path.exists(exe):
                missing.append(exe)
        if missing:
            raise ConfigError(f"missing: {', '.join(missing)}")
        for fw in firmware:
            fw["sha256"] = sha256(os.path.join(ROVER, fw["path"]))
        self.firmware = firmware
        self.sbc_emu, self.esp32sim = sbc_emu, esp32sim
        self.p_orin, self.p_esp, self.p_board, self.p_lidar, self.p_http = ports, ports + 1, ports + 100, ports + 200, ports + 2500
        self.wall_s = wall_s
        self.launch = {
            "simulator": "roversim", "nodes": [ORIN, ESP32, WORLD, PAGE] if with_orin else [ESP32, WORLD, PAGE],
            "esp32": {"emulator": "esp32sim", "board": "waveshare-ros-driver", "firmware": "factory" if use_factory else "source",
                      "uart_tcp": f"127.0.0.1:{self.p_esp}", "sim_link": f"127.0.0.1:{self.p_board}"},
            "world": {"physics": "viewer/sim.py", "http": f"127.0.0.1:{self.p_http}"},
            "versions": {"roversim": git_describe(ROVER), "esp32sim": git_describe(esp32sim)},
        }
        if with_orin:
            self.launch["orin"] = {"emulator": "sbc-emu", "board": "jetson-orin-nano-4gb", "rover_uart": f"127.0.0.1:{self.p_orin}"}
            self.launch["versions"]["sbc-emu"] = git_describe(sbc_emu)
            if script:
                self.launch["orin"]["script"] = os.path.relpath(script, ROVER)
        self.procs, self.cons = {}, []
        self.bus = queue.Queue()
        self.stop = threading.Event()

    def start(self):
        rd = self.run_dir
        events_path = os.path.join(rd, "sim.events.ndjson")
        if os.path.exists(events_path):
            os.remove(events_path)
        esp = subprocess.Popen([os.path.join(self.esp32sim, "target/release/esp32sim"), "--chip", "esp32",
                                "--board", f"waveshare-ros-driver,sim=127.0.0.1:{self.p_board}", "--boot", "rom", "--rom", self.esp32_rom,
                                *self.esp_image, "--uart-tcp", f"127.0.0.1:{self.p_esp}", "--no-dump"],
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, cwd=ROVER)
        self.procs["esp32sim"] = esp
        self.cons.append(Console(esp, ESP32, os.path.join(rd, "esp32.log"), self.bus))
        sim = subprocess.Popen([sys.executable, os.path.join(ROVER, "viewer", "sim.py"), "--esp", f"127.0.0.1:{self.p_esp}",
                                "--orin", f"127.0.0.1:{self.p_orin}", "--board", f"127.0.0.1:{self.p_board}", "--lidar", f"127.0.0.1:{self.p_lidar}",
                                "--http", f"127.0.0.1:{self.p_http}", "--events", events_path],
                               stdout=open(os.path.join(rd, "sim.log"), "w"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, cwd=ROVER)
        self.procs["sim.py"] = sim
        threading.Thread(target=tail_events, args=(events_path, self.bus, self.stop), daemon=True).start()
        if self.with_orin:
            time.sleep(1.5)       # the ESP32's UART listens and the physics is up before the Orin connects
            cmd = [os.path.join(self.sbc_emu, "target/release/sbc-emu"), "run", "--board", "jetson-orin-nano-4gb",
                   "--bpmp", "on", "--uart-driver", "tegra", "--rover-uart", f"127.0.0.1:{self.p_orin}",
                   "--kernel", self.kernel, "--initrd", self.initrd, "--timeout", str(self.wall_s + 60)]
            if self.script:
                cmd += ["--script", self.script]
            orin = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.PIPE, cwd=ROVER)
            self.procs["sbc-emu"] = orin
            self.cons.append(Console(orin, ORIN, os.path.join(rd, "orin.log"), self.bus))

    def died(self):
        return [name for name, p in self.procs.items() if p.poll() is not None]

    def shutdown(self):
        self.stop.set()
        for p in self.procs.values():
            if p.poll() is None:
                p.terminate()
        for p in self.procs.values():
            try: p.wait(timeout=5)
            except subprocess.TimeoutExpired: p.kill()
        for c in self.cons:
            c.thread.join(timeout=5)
        ev = os.path.join(self.run_dir, "sim.events.ndjson")
        if os.path.exists(ev):
            os.remove(ev)

    # --- actions ---
    def post(self, path, body):
        data = json.dumps(body).encode()
        deadline = time.monotonic() + 10
        while True:
            try:
                req = urllib.request.Request(f"http://127.0.0.1:{self.p_http}{path}", data=data, method="POST",
                                             headers={"Content-Type": "application/json"})
                urllib.request.urlopen(req, timeout=3).read()
                return
            except urllib.error.HTTPError as e:
                if e.code == 503 and time.monotonic() < deadline:      # the ESP32 link is not up yet
                    time.sleep(0.2); continue
                raise RuntimeError(f"POST {path}: HTTP {e.code}")
            except (urllib.error.URLError, ConnectionError, OSError):
                if time.monotonic() > deadline:
                    raise RuntimeError(f"POST {path}: sim.py does not answer")
                time.sleep(0.2)

    def act(self, name, args):
        if name == "orin.shell":
            orin = self.procs.get("sbc-emu")
            if orin is None:
                raise RuntimeError("orin.shell: the Orin is not part of this run")
            orin.stdin.write(args["line"].encode() + b"\r"); orin.stdin.flush()
        elif name == "esp32.json":
            self.post("/cmd", args["msg"])
        elif name == "world.reset":
            self.post("/reset", {})
        elif name == "world.place":
            self.post("/place", {k: args.get(k, 0.0) for k in ("x", "y", "th")})
        elif name == "world.battery":
            self.post("/battery", {"volts": args["volts"]})


# ---------------------------------------------------------------- one run

def run_once(sc, run_dir, ports):
    t_wall0 = time.time()
    to = sc.get("timeout") or {}
    sim_ns = int(to.get("simulation_ms", 300000)) * 1_000_000
    wall_ns = int(to.get("wall_ms", to.get("simulation_ms", 300000) * 2)) * 1_000_000
    script = (sc.get("config") or {}).get("script")
    script = os.path.join(ROVER, script) if script and not os.path.isabs(script) else script
    with_orin = uses_orin(sc)
    rover = Rover(run_dir, ports, with_orin, script, wall_ns // 1_000_000_000)
    with open(os.path.join(run_dir, "config.effective.yaml"), "w") as f:
        f.write("# the scenario as resolved (include merged) and the launch as it was\n")
        f.write(dump({"scenario": sc, "launch": rover.launch}))

    expect = sc["expect"]
    ev_entries = [e for e in expect if cond_key(e, "") != "metric"]
    metric_entries = [e for e in expect if cond_key(e, "") == "metric"]
    invariants = [(inv["no_event"], re.compile(inv["no_event"]["regex"]) if "regex" in inv["no_event"] else None)
                  for inv in sc.get("invariants") or []]
    conds = [{"kind": "expect", "condition": {k: v for k, v in e.items() if k != "then"}, "ok": False, "t": None, "seq": None}
             for e in ev_entries]
    inv_res = [{"kind": "invariant", "condition": inv, "ok": True, "t": None, "seq": None} for inv in sc.get("invariants") or []]

    events, fired = [], []
    heap, order = [], itertools.count()
    pending_actions = []                    # (abs_ns, n, action)
    last_t = {}
    clamped = 0
    out = open(os.path.join(run_dir, "events.ndjson"), "w")
    seq = itertools.count()

    t0 = time.monotonic_ns()
    for a in sc.get("actions") or []:
        heapq.heappush(pending_actions, (t0 + int(float(a.get("at_ms", 0)) * 1e6), next(order), a))

    def emit(ev):
        nonlocal clamped
        n = ev["node"]
        if ev["t"] < last_t.get(n, 0):
            ev["t"] = last_t[n]; clamped += 1
        last_t[n] = ev["t"]
        ev["seq"] = next(seq)
        events.append(ev)
        rec = {k: ev[k] for k in ("type", "t", "node", "seq")}
        rec.update({k: v for k, v in ev.items() if k not in rec and not k.startswith("_")})
        out.write(json.dumps(rec, separators=(",", ":")) + "\n")

    for n in rover.launch["nodes"]:
        emit({"t": 0, "node": n, "type": "mote_added", "name": NODES[n]["name"]})

    idx = 0
    matcher = Matcher(cond_key(ev_entries[0], ""), ev_entries[0][cond_key(ev_entries[0], "")]) if ev_entries else None
    window_t = 0
    outcome = None
    error = None
    try:
        rover.start()
        while outcome is None:
            now = time.monotonic_ns()
            # due actions
            while pending_actions and pending_actions[0][0] <= now:
                _, _, a = heapq.heappop(pending_actions)
                t = max(0, time.monotonic_ns() - t0)
                try:
                    rover.act(a["name"], a.get("args") or {})
                except (RuntimeError, OSError) as e:
                    raise Fail("inconclusive", "simulation_error", 4, f"action {a['name']}: {e}")
                node = a.get("node", ACTIONS[a["name"]]["node"])
                rec = {"action_seq": len(fired), "t": t, "name": a["name"], "args": a.get("args") or {}, "node": node, "applied": True}
                fired.append(rec)
                heapq.heappush(heap, (t0 + t, next(order), {"t": t0 + t, "node": node, "type": "action", "name": a["name"], "args": rec["args"]}))
            # arrivals into the reorder buffer
            try:
                while True:
                    ev = rover.bus.get(timeout=0.01)
                    heapq.heappush(heap, (ev["t"], next(order), ev))
            except queue.Empty:
                pass
            horizon = time.monotonic_ns() - REORDER_NS
            while heap and heap[0][0] <= horizon and outcome is None:
                _, _, ev = heapq.heappop(heap)
                ev["t"] = max(0, ev["t"] - t0)
                emit(ev)
                for (a, rx), res in zip(invariants, inv_res):
                    if no_event_hit(ev, a, rx):
                        res.update(ok=False, t=ev["t"], seq=ev["seq"])
                        raise Fail("fail", "assertion_failed", 1, f"invariant hit: {json.dumps(res['condition'])} at seq {ev['seq']}")
                if matcher and matcher.feed(ev):
                    conds[idx].update(ok=True, t=ev["t"], seq=ev["seq"])
                    for a in ev_entries[idx].get("then") or []:
                        at = t0 + max(ev["t"], int(float(a.get("not_before_ms", 0)) * 1e6))
                        heapq.heappush(pending_actions, (at, next(order), a))
                    window_t = ev["t"]
                    idx += 1
                    if idx == len(ev_entries):
                        outcome = "done"
                        break
                    k = cond_key(ev_entries[idx], "")
                    matcher = Matcher(k, ev_entries[idx][k])
            if outcome:
                break
            t_now = max(0, horizon - t0)
            w = matcher.within_ms()
            if w is not None and t_now - window_t > int(w * 1e6):
                raise Fail("fail", "assertion_failed", 1, f"expect[{idx}] not reached within {w} ms of the previous entry")
            if t_now > sim_ns:
                raise Fail("fail", "assertion_failed", 1, f"expect[{idx}] still pending when simulation_ms ran out")
            if time.monotonic_ns() - t0 > wall_ns:
                raise Fail("inconclusive", "timeout_wall", 6, f"wall_ms ran out with expect[{idx}] pending")
            dead = rover.died()
            if dead and not heap and rover.bus.empty():
                raise Fail("inconclusive", "simulation_error", 4, f"{', '.join(dead)} exited with expect[{idx}] pending")
    except Fail as f:
        outcome = f
    finally:
        rover.shutdown()
        # what is still buffered is evidence too
        while not rover.bus.empty():
            ev = rover.bus.get()
            heapq.heappush(heap, (ev["t"], next(order), ev))
        while heap:
            _, _, ev = heapq.heappop(heap)
            ev["t"] = max(0, ev["t"] - t0)
            emit(ev)
        out.close()
    for _, _, a in pending_actions:
        fired.append({"action_seq": len(fired), "t": None, "name": a["name"], "args": a.get("args") or {},
                      "node": a.get("node", ACTIONS[a["name"]]["node"]), "applied": False})

    metrics = compute_metrics(events)
    verdict, reason, code = "pass", "completed", 0
    if isinstance(outcome, Fail):
        verdict, reason, code, error = outcome.verdict, outcome.reason, outcome.code, outcome.msg
    mconds = []
    for e in metric_entries:
        m = e["metric"]
        v = metric_value(metrics, m) if outcome == "done" else None
        ok = outcome == "done" and v is not None and compare(v, m["op"], m["value"])
        mconds.append({"kind": "expect", "condition": e, "ok": ok, "observed": v, "expected": {m["op"]: m["value"]}, "t": None, "seq": None})
        if outcome == "done" and verdict == "pass":
            if v is None:
                verdict, code, error = "inconclusive", 1, f"metric {m['name']}{'.' + m['path'] if m.get('path') else ''} unavailable"
            elif not ok:
                verdict, reason, code, error = "fail", "assertion_failed", 1, f"metric {m['name']}{'.' + m['path'] if m.get('path') else ''} = {v}, wanted {m['op']} {m['value']}"
    end_ns = events[-1]["t"] if events else 0
    wall_ms = (time.time() - t_wall0) * 1000

    version = rover.launch["versions"]["roversim"] or "unknown"
    replay = {"protocol": PROTOCOL, "simulator": "roversim", "version": version, "seed": None,
              "firmware": rover.firmware, "config": rover.launch,
              "title": sc.get("title"), "timeout": sc.get("timeout"),
              "expect": [{k: v for k, v in e.items() if k != "then"} for e in expect],
              "invariants": sc.get("invariants") or [], "actions": fired}
    with open(os.path.join(run_dir, "scenario.replay.yaml"), "w") as f:
        f.write("# what to run again: uv run scripts/agent-run.py THIS-FILE --run-dir DIR\n")
        f.write(dump(replay))
    caps = capabilities(version, metrics)
    with open(os.path.join(run_dir, "capabilities.json"), "w") as f:
        json.dump(caps, f, indent=2); f.write("\n")
    result = {"protocol": PROTOCOL, "simulator": "roversim", "version": version, "run_dir": run_dir,
              "verdict": verdict, "termination_reason": reason, "exit_code": code}
    if error:
        result["error"] = error
    result |= {"seed": None, "deterministic": False, "simulation_time_ns": end_ns, "wall_ms": round(wall_ms, 1),
               "nodes": len(rover.launch["nodes"]), "x-nodes": {str(n): NODES[n] for n in rover.launch["nodes"]},
               "firmware": rover.firmware, "conditions": conds + mconds + inv_res, "metrics": metrics,
               "artifacts": {"events": "events.ndjson", "replay": "scenario.replay.yaml", "config": "config.effective.yaml",
                             "capabilities": "capabilities.json", "esp32_console": "esp32.log", "physics_console": "sim.log",
                             **({"orin_console": "orin.log"} if with_orin else {})}}
    if clamped:
        result["x-stamps_clamped"] = clamped
    write_json_atomic(os.path.join(run_dir, "result.json"), result)
    reached = sum(c["ok"] for c in conds)
    print(f"{verdict} ({reason}, exit {code}): {reached}/{len(conds)} expect entries, {len(fired)} actions, "
          f"{len(events)} events, {wall_ms / 1000:.0f} s wall -> {run_dir}" + (f"\n  {error}" if error else ""))
    return result


def capabilities(version, metrics):
    return {
        "protocol": PROTOCOL, "simulator": "roversim", "version": version,
        "targets": ["waveshare-ugv-rover"],
        "operations": ["capabilities"],
        "actions": {k: {"args": v["args"], "description": v["does"], "x-node": v["node"]} for k, v in ACTIONS.items()},
        "observations": ["log", "pose", "action", "mote_added"],
        "conditions": ["log_contains", "log_matches", "no_event", "all_of", "metric", "x-event_match"],
        "metrics": {k: {"unit": v["unit"], "definition": v["definition"]} for k, v in metrics.items()},
        "determinism": {"deterministic": False, "seedable": False, "breaks_with": [], "x-clock": "wall",
                        "derivation": "none: esp32sim, sbc-emu and the physics run free on TCP sockets; t is wall-clock nanoseconds since launch from one clock (time.monotonic) in every process"},
        "x-nodes": {str(n): v for n, v in NODES.items()},
        "x-events": {"pose": {"x": "m", "y": "m", "th": "rad", "v": "m/s", "w": "rad/s", "wheel": "m/s [L, R]",
                              "duty": "[-1, 1] [L, R]", "bumped": "bool", "ox": "m (firmware odometry)",
                              "oy": "m (firmware odometry)", "oth": "rad (firmware odometry)"},
                     "log": {"stream": "console | uart"}},
        "limitations": {"stubs": [],
                        "unmodelled": ["the motors: Waveshare publishes no motor data, so the response is a model and the physics is skid-steer with tyre scrub and slip as assumptions"],
                        "notes": ["node 1 is the Orin, node 2 the ESP32, node 3 the physics, node 4 the 3D page or esp32.json",
                                  "console lines are stamped when the host read them, UART lines when the physics bridge saw them, all on one clock; events pass an 80 ms reorder buffer",
                                  "a run is not reproducible: two runs of one scenario differ in every stamp"]},
    }


def dump(obj):
    if yaml is not None:
        return yaml.safe_dump(obj, sort_keys=False, allow_unicode=True, width=120)
    return json.dumps(obj, indent=2) + "\n"


def write_json_atomic(path, obj):
    with open(path + ".tmp", "w") as f:
        json.dump(obj, f, indent=2); f.write("\n")
    os.replace(path + ".tmp", path)


def config_error_result(run_dir, msg):
    os.makedirs(run_dir, exist_ok=True)
    write_json_atomic(os.path.join(run_dir, "result.json"),
                      {"protocol": PROTOCOL, "simulator": "roversim", "version": git_describe(ROVER) or "unknown",
                       "run_dir": run_dir, "verdict": "inconclusive", "termination_reason": "configuration_error",
                       "exit_code": 2, "error": msg})
    print(f"inconclusive (configuration_error, exit 2): {msg}", file=sys.stderr)
    return 2


# ---------------------------------------------------------------- repeats

def leaves(v, prefix=""):
    if isinstance(v, dict):
        for k, x in v.items():
            yield from leaves(x, f"{prefix}.{k}" if prefix else k)
    elif isinstance(v, (int, float)) and not isinstance(v, bool):
        yield prefix, v


def aggregate(results, run_dir, wall_ms):
    names = sorted({n for r in results for n in r.get("metrics", {})})
    agg = {}
    for n in names:
        vals = [dict(leaves(r["metrics"][n]["value"])) if n in r.get("metrics", {}) else {} for r in results]
        keys = sorted({k for v in vals for k in v})
        out = {}
        for k in keys:
            per = [v.get(k) for v in vals]
            got = [x for x in per if x is not None]
            out[k or "value"] = {"mean": sum(got) / len(got) if got else None, "min": min(got) if got else None,
                                 "max": max(got) if got else None, "per_run": per}
        agg[n] = out
    verdict = "pass" if all(r["verdict"] == "pass" for r in results) else (
        "fail" if any(r["verdict"] == "fail" for r in results) else "inconclusive")
    code = next((r["exit_code"] for r in results if r["exit_code"] != 0), 0)
    doc = {"protocol": PROTOCOL, "simulator": "roversim", "version": results[0].get("version"), "aggregate": "x-repeat",
           "run_dir": run_dir, "verdict": verdict, "exit_code": code, "wall_ms": round(wall_ms, 1), "seeds": [],
           "x-per_run": [{"run": i + 1, "dir": f"rep-{i + 1}", "verdict": r["verdict"],
                          "termination_reason": r["termination_reason"], "exit_code": r["exit_code"]} for i, r in enumerate(results)],
           "metrics": agg}
    write_json_atomic(os.path.join(run_dir, "aggregate.json"), doc)
    print(f"aggregate: {verdict} over {len(results)} runs -> {run_dir}/aggregate.json")
    return code


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("scenario", nargs="?", help="a scenario file, or a scenario.replay.yaml from an earlier run")
    ap.add_argument("--scenario", dest="scenario_opt", help=argparse.SUPPRESS)
    ap.add_argument("--script", help="an sbc-emu script for the Orin instead of a scenario: its wait-serial markers become the expect list")
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--overwrite", action="store_true")
    ap.add_argument("--repeat", type=int, help="run N times (overrides the scenario's repeat)")
    ap.add_argument("--ports", type=int, default=5510, help="base port: orin, esp +1, board +100, lidar +200, http +2500")
    ap.add_argument("--check", action="store_true", help="validate the scenario and exit")
    a = ap.parse_args()
    path = a.scenario or a.scenario_opt
    run_dir = os.path.abspath(a.run_dir)
    if os.path.exists(os.path.join(run_dir, "result.json")) or os.path.exists(os.path.join(run_dir, "aggregate.json")):
        if not a.overwrite:
            print(f"{run_dir} already holds a finished run; use a fresh directory or --overwrite", file=sys.stderr)
            return 2
    try:
        if a.script:
            sc = script_scenario(a.script)
        elif path:
            sc = from_replay(load_scenario(path))
        else:
            raise ConfigError("give a scenario file or --script")
        validate(sc, METRIC_NAMES)
    except (ConfigError, OSError, re.error) as e:
        if a.check:
            print(f"{path or a.script}: {e}", file=sys.stderr); return 2
        return config_error_result(run_dir, str(e))
    if a.check:
        print(f"{path or a.script}: ok ({len(sc['expect'])} expect, {len(sc.get('invariants') or [])} invariants, "
              f"Orin {'yes' if uses_orin(sc) else 'no'})")
        return 0
    n = a.repeat or int(sc.get("repeat", 1))
    os.makedirs(run_dir, exist_ok=True)
    try:
        if n <= 1:
            return run_once(sc, run_dir, a.ports)["exit_code"]
        t = time.time()
        results = []
        for i in range(n):
            d = os.path.join(run_dir, f"rep-{i + 1}")
            os.makedirs(d, exist_ok=True)
            results.append(run_once(sc, d, a.ports))
        return aggregate(results, run_dir, (time.time() - t) * 1000)
    except ConfigError as e:
        return config_error_result(run_dir, str(e))


if __name__ == "__main__":
    sys.exit(main())
