# Calibrate suite

Grows the plant model one coefficient at a time. The input is the vision point cloud (`PointsReader`, `ObservationChannel`) and the stick commands actually sent (`ControllerChannel`). Results go to `plant/models/active.json`. The plan is in `D:\projects\bpla\ROADMAP.md`.

Only the vertical channel is identified so far.

## Build

```powershell
cd d:\projects\bpla\calibrate
.\scripts\build.ps1
```

Binary: `calibrate\out\debug\calibrate.exe`

## Run (VelociDrone)

Start VelociDrone, then the stand: it starts `vision-host` and `vision-client` when they are not running, waits for their IPC counters to grow and checks the virtual controller (`-WithObserver` also starts `observer`).

```powershell
.\calibrate\scripts\stand.ps1
```

Run from `D:\projects\bpla`: sessions are written to `sessions\<id>` and the model to `plant\models\active.json`. Ctrl+C parks the throttle and stops.

```powershell
.\calibrate\out\debug\calibrate.exe throttle_step
.\calibrate\out\debug\calibrate.exe hover_trim
```

A session holds `journal.bin` (the flight journal, see `plant/README.md`), `experiment.json`, `model.json` and `telemetry.jsonl`. A flight is read with `replay`, `analysis\describe.py` and `analysis\analyze.py`; the journal itself is never opened in an LLM.

## Flights are built from phases

```
flight/       Phase (with its intent and notes), runFlight (phases in order, one tick handed over on finish)
phases/       NeutralHold, TrackReset, VerifyStill, Grounded (the three in order), AcquireHover
experiments/  each experiment = shared phases + its own measuring phase
```

Every experiment starts **grounded**: 3 s of throttle 0 and centered sticks (arm the craft), a vision track reset on the resting drone, then at least 1 s of a still point cloud.

### 1. `throttle_step`

The drone starts at rest on the ground. A visual vertical channel turns point tracks into a hypothesis of height (px) and vertical speed (px/s) in that flight's own scale. Each sample carries support, quality and validity reasons. A missing sample stays invalid and is never stored as zero.

The scale locks once a track has moved down by at least `motionThresholdPx` (1 px), the threshold of visible vertical motion: a smaller common shift of the point cloud is treated as noise, and heights below it are not trusted. Vertical speed is the slope of visual height over the last `speedWindowUs` (0.2 s), in px/s of the point cloud. Both are measurement parameters, not drone properties, and both add to the detection delay that biases `liftoffThrottle` upward.

The current sweep holds each throttle for `settleUs` (0.2 s, a separate constant of the experiment) and raises it by 80 per step until a valid climb (`liftoffThrottle`), dumps 150 below it, then cuts until a valid descent (`stopClimbThrottle`). S4 replaces this linear sweep with coarse-to-fine passes and bisection (ROADMAP, M1).

### 2. `hover_trim`

After `grounded`, `AcquireHover` holds 1 s at \(u_{lift}\), then coasts at \(u_{eq}\) until the speed crosses zero. That apex is \(h_{ref}\). It then holds for 5 s with the active model's \(k_h\):

\[
u = u_{eq} - \frac{k_h}{k_u}(h - h_{ref}) - \frac{k_v}{k_u} v
\]

Staying inside \(\pm 0.5\,\mathrm{px}\) (half of `motionThresholdPx`) accepts \(k_h\). Motion both above and below \(h_{ref}\) means decrease \(k_h\). Never rising above \(h_{ref}\) means increase it. Run the test again after each change.

## Model file

`plant\models\active.json` (schema 3) holds only what the experiments measured, plus the scales it is expressed in:

- `basis`: flight mode, each stick's `min`/`max`/`neutral` in HID counts, the visual channel's `speedWindowUs` and `motionThresholdPx`;
- `sticks`: `liftoffThrottle` (\(u_{lift}\)) and `stopClimbThrottle` (\(u_{eq}\)), written by `throttle_step`;
- `vertical`: `kU`, `kV` (set by hand from `61766524357` so far) and `kH`, written by `hover_trim`.

How each value was checked (status, hold span, heights) stays in the session's `experiment.json`. A successful run also replaces `active.json`; an incomplete one writes only the session's `model.json`.

## Worked example: session `61766524357`

Files: `sessions\legacy\calibrate\61766524357\` (`experiment.json`, `model.json`, `visual_scale.json`, plus raw `visual_channel.jsonl` and `telemetry.jsonl`, which are for analyzers only).

In the air the record fits

\[
\dot h = v, \qquad \dot v = k_u (u - u_{eq}) - k_v v
\]

| Coefficient | Value | Source |
|---|---|---|
| \(u_{eq}\) | 11210 | `throttle_step`, `stopClimbThrottle`: at the apex \(v\) crosses zero |
| \(u_{lift}\) | 12880 | `throttle_step`, `liftoffThrottle`: no motion on the ground below this stick |
| \(k_u\) | 0.004 px/s² per count | `throttle_step`, just after liftoff |
| \(k_v\) | 0.53 1/s | `throttle_step`, speed settles in about 2 s |
| \(k_h\) | 2.6907 | `hover_trim`: at 2.6906 three holds stayed below \(h_{ref}\), at 2.6907 one of three rose above |

On the ground, below \(u_{lift}\), \(\dot v = 0\). In the air the balance is at \(u_{eq}\), 1670 counts lower. This deadzone is the nonlinearity the first step established.

With these values the hold law is

\[
u = 11210 - 672.675\,(h - h_{ref}) - 132.5\, v
\]

Here \(672.675 = k_h/k_u\) counts per px of height error and \(132.5 = k_v/k_u\) counts per px/s.
