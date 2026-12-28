# Rover scenarios for the Agent Simulation Protocol

Ten scenarios for the Waveshare UGV Rover twin, written in the protocol's scenario spelling
(agent-sim/0.3, `~/work/agent-sim-protocol/SPEC.md`): `expect`, `invariants`, `then`, `metric`.
They have two purposes:

1. **Tests of the twin** that replace the ad-hoc checks (`wait-serial` markers, grep loops,
   pose logging by hand) with verdicts and evidence.
2. **Pressure on the protocol.** roversim is the first composite, free-running producer:
   several processes on sockets, three computers' worth of nodes, physical quantities rather
   than GPIO pins. Each scenario says which protocol concepts it uses and where the spec is
   missing something. Those gaps are collected below as concrete proposals (G1–G11, G18) for the
   agents working on the spec.

Run one:

    uv run scripts/agent-run.py scenarios/04-heartbeat-stop.yaml --run-dir out/scen/04
    uv run scripts/agent-run.py --check scenarios/13-square.yaml --run-dir /tmp/x    # validate only

`uv` supplies PyYAML (the script declares it). A scenario that never mentions node 1 or
`orin.shell` runs without the Orin, in seconds; one that does boots the Orin from its initramfs
(about 15 s to `TEGRA234_BOOT_OK`). The run directory is the protocol's: `result.json`,
`events.ndjson`, `scenario.replay.yaml` (runnable again), `capabilities.json`,
`config.effective.yaml`, and the consoles.

Nothing here is a vector yet. A run directory becomes evidence in the spec repo when it is
copied there with a `meta.json` (AGENTS.md of the spec repo: vectors are recorded, never
hand-written, except negatives).

## The rover as nodes

| node | what | events it produces today |
| --- | --- | --- |
| 1 | the Orin (sbc-emu, Waveshare's Jetson image) | `log`: its console, and the lines it writes to the ESP32's UART |
| 2 | the ESP32 (esp32sim, Waveshare's factory firmware) | `log`: every line it writes to the UART (`{"T":1001,…}` feedback at 20 Hz) |
| 3 | the world (viewer/sim.py) | `pose` at 10 Hz: `x y th v w wheel duty bumped ox oy oth` |
| 4 | the 3D page | `log`: JSON commands it sends to the ESP32 |

## Actions roversim would advertise

Namespaced as the spec asks; each one is recorded in `scenario.replay.yaml` with its `t`.

| action | args | does | exists today? |
| --- | --- | --- | --- |
| `orin.shell` | `line` | types a line into the Orin's console | yes (the runner writes to sbc-emu's stdin) |
| `esp32.json` | `msg` (object) | sends a JSON command to the ESP32's UART (node 4's path, `POST /cmd`) | yes |
| `world.reset` | — | rover back to the origin, at rest | yes (`POST /reset`) |
| `world.place` | `x y th` | puts the rover at a pose, at rest | yes (`POST /place`) |
| `world.battery` | `volts` | sets the pack voltage the ESP32 reads | yes (`POST /battery`) |
| `orin.export` | `path`, `artifact` | copies a file out of the Orin into the run directory as an artifact | no: needs a way out of the guest (the console with base64 is enough) |

Two scenario-file keys are roversim's own and not protocol: `include` (10 reuses 02) and
`expected_verdict` (05, a hint for the vector's `meta.json`). If the spec wants scenario reuse,
`include` is the candidate (G11 below).

## The scenarios

| file | rover property | protocol concepts used | gaps hit |
| --- | --- | --- | --- |
| `01-boot-link.yaml` | both computers boot and talk over the UART | `log_contains` across nodes, `all_of`, `then` | G5, G8 |
| `02-drive-straight.yaml` | 2 m straight at 0.3 m/s, heading held, odometry agrees | `then` actions, `metric` | G1, G2, G3, G7 |
| `03-spin-in-place.yaml` | a 360° turn, IMU heading agrees with the truth | `then`, `metric` | G1, G3, G7 |
| `04-heartbeat-stop.yaml` | the firmware stops the motors 3 s after the last command | `within_ms` from an event, `not_before_ms` | G1, G4 |
| `05-wall-bump.yaml` | driving into a box is caught | an invariant that is **meant** to be hit: a fail vector | G2, G6 |
| `06-battery-sag.yaml` | a low pack shows in the firmware's feedback | a world action changes the physics mid-run | G1, G9 |
| `07-lidar-to-orin.yaml` | the D500 lidar's bytes reach the Orin's USB serial | `log_matches` with a capture, rate metric | G7 |
| `08-camera-to-orin.yaml` | the rendered camera reaches the Orin's `/dev/video0` | a binary artifact (a frame), rate metric | G10 |
| `09-ros-teleop.yaml` | ROS 2 `cmd_vel` on the Orin moves the rover | long boot before the first window, `wall_ms` | G1, G8 |
| `10-repeat-drive.yaml` | how much 02's numbers vary run to run | several runs without seeds, an aggregate | G4 |
| `11-ros-ctrl-heartbeat.yaml` | does the 3 s heartbeat also stop a rover driven by `T:13` (ROS)? | `then`, a held condition; expected to fail | G1, G18 |
| `12-estop.yaml` | `T:0` stops within 0.5 s; the stop does not latch | `then`, held condition | G1, G18 |
| `13-square.yaml` | a 1 m square, the scenario's `then` actions as the controller | `then` as a waypoint loop, `metric` | G1, G3, G18 |
| `14-blocked-wheels.yaml` | against a box the encoders keep counting | `world.place`, `metric` | G1, G3, G18 |

07 and 08 do not run yet: 07 needs a `rate` metric over the Orin's lidar reads (G7), 08 the
`orin.export` action (G10).

## Gaps in agent-sim/0.3, as proposals

Each is something a rover scenario needs and the closed condition set or the result shape
cannot express. Spelling follows the spec's vocabulary rules: one name per concept, no
synonyms. All are **(ext)** until a simulator implements them.

**G1. A condition on an event's fields: `event_match`.** Today the only state condition on a
value is `gpio_level`. The rover's state is a pose and a stream of JSON feedback lines, so
"the rover is past x = 2 m" or "the firmware reports odl > 50" cannot be written. Proposal:
```yaml
event_match: { type: pose, node: 3, where: { x: { ">=": 2.0 } } }
event_match: { type: log,  node: 2, where: { json.T: 1001, json.v: { "<": 10.5 } } }
```
`where` maps a field path to a value (equality) or `{op: value}` with the metric condition's
ops plus `between: [lo, hi]`. For `log` events, `json.` addresses the line parsed as a JSON
object; a line that is not JSON does not match. It is an event condition: the first matching
event in the window satisfies it. It generalizes `gpio_level` for simulators whose state
arrives as events, and it is what Cooja-NG would need for a sensor reading too.

**G2. `no_event` with `where`.** The same filter for invariants: "the rover never touched
anything" is `no_event: { type: pose, node: 3, where: { bumped: true } }`. Today `no_event`
filters only log text.

**G3. A metric condition on one field of a structured metric.** `metric: {name, op, value}`
compares a number, but `odometry_agreement` is `{firmware_path, truth_path, ratio,
final_error}` and the spec's own per-node metrics are objects keyed by node. Proposal: `path`
(dotted, as in G1), and `between` as an op:
```yaml
metric: { name: odometry_agreement, path: ratio, op: between, value: [0.95, 1.05] }
```

**G4. Repeats without seeds.** `aggregate.json` is defined over a seed list, but a
free-running composite is `seedable: false` and still varies run to run. That variance is
exactly what a user of a non-deterministic simulator needs measured. Proposal: `repeat: N` in
the scenario, run directories `rep-1 … rep-N`, the same `aggregate.json` with `per_run` in
place of `per_seed` and `seed: null` per entry. The rule "the aggregate never averages a failed
run away" carries over unchanged.

**G5. Node names and owners in a composite.** A consumer of roversim's events must know that
node 1 is the Orin in sbc-emu and node 3 is a physics model. Proposal: `capabilities.nodes`,
`{ "1": { "name": "orin", "simulator": "sbc-emu", "board": "jetson-orin-nano-4gb" }, … }`,
and the same map in `result.json`. Cooja-NG's motes could fill it from mote types.

**G6. Declared event types.** `pose` is roversim's own event type (the spec already notes this
as W-E3). A consumer, and the checker, need its fields. Proposal: `capabilities.events`, a map
from each non-standard event type to a JSON Schema, as `actions` already have.

**G7. Rates and periods as a standard metric kind.** Three scenarios want "how often does X
happen": base feedback at 20 Hz, lidar scans at 10 Hz, camera frames at 15 fps. Proposal: a
`rate` kind beside `sequence` and `latency`: a regex or `event_match` filter per node,
reporting `count`, `mean_period`, `p95_period`, `max_gap` in ns over the run or a window.
roversim's `base_feedback` metric is already that by hand.

**G8. The kind of clock.** roversim's `t` is wall-clock time since launch, so `simulation_ms`
and `wall_ms` coincide and a slow host makes the guest look slow. The spec assumes `t` is
simulated time. Proposal: `capabilities.determinism.clock: simulated | wall`; with `wall`,
`timeout.simulation_ms` is still the window bound, and a checker does not compare `t` across
runs. When lock-step lands (COSIM_PLAN.md) roversim switches to `simulated`, and these
scenarios should then pass unchanged, which is a good test of the lock-step work itself.

**G9. Actions addressed to a node of a composite.** `esp32.json` goes to node 2 through
node 4's path; `world.battery` changes node 3. The spec's action examples carry node
addressing only inside `args` (`link.set_loss` has `src`/`dst`). Proposal: an optional
top-level `node` on an action, the way every event has one, so the replay shows which node an
action targeted without reading the args schema.

**G10. Binary artifacts from inside the guest.** Scenario 08 wants the frame the Orin actually
captured, as evidence. Proposal: an artifact type `image` (PNG, PPM) with `node` and `t`, so a
reader knows which computer saw it and when.

**G18. Held conditions: `for_ms`.** "The motors stopped" is not one sample with zero duty: the
firmware's speed PID passes through exactly zero while driving, and scenario 04 first passed on
that. What is meant is "zero, and still zero a second later". The spec has `time` (an absolute
`t`), which cannot say "for 1 s from whenever it happened". Proposal: `for_ms` on `event_match`
(and on `gpio_level`): satisfied by the event at which the condition has been true, on every event
of that type and node, for `for_ms`. Implemented in the runner as (ext).

**G11. Scenario reuse.** A repeat, a variant with one changed parameter, or a sweep should not
copy a whole file. Proposal: `include: FILE` merged under the including file's keys, resolved
before the run, with the resolved scenario written to `config.effective.yaml` so a replay never
depends on the included file still existing.

## What the runner does

`scripts/agent-run.py` loads a scenario (YAML, with `include` merged), validates it (unknown keys,
conditions, actions and metrics are a `configuration_error`, exit 2), launches the processes, and
evaluates online: every event passes an 80 ms reorder buffer, is written to `events.ndjson` in `t`
order, checked against the invariants and fed to the current `expect` entry. A reached entry fires
its `then` actions; the run stops at the last non-metric entry; trailing `metric` entries are
evaluated on the whole run. `repeat: N` (or `--repeat N`) runs `rep-1 … rep-N` and writes
`aggregate.json` with `per_run` (G4). An sbc-emu script still runs with `--script`: its
`wait-serial` markers become the `expect` list.

Extensions it implements, all marked `x-` in `capabilities.json`: `event_match` with `where` and
`for_ms` (G1, G18), `where` on `no_event` (G2), `path` and `between` on `metric` (G3), node names
(G5, `x-nodes`), `x-clock: wall` (G8), declared `pose` fields (G6, `x-events`), a top-level
`node` on actions (G9), `stream` on `log` (G12: `console` or `uart`), `include` (G11).

Still missing: the `rate` metric kind (G7, scenario 07), `orin.export` (G10, scenario 08), and the
lock-step clock, after which `x-clock` becomes `simulated` and these same files should pass unchanged.
