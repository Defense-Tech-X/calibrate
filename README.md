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

Start `vision` and the virtual controller first. Run from `D:\projects\bpla`: sessions are written to `sessions\<id>` and the model to `plant\models\active.json`. Each experiment starts with a **reset** (~3 s, throttle 0, sticks centered) so you can arm the sim. Ctrl+C parks the throttle and stops.

```powershell
.\calibrate\out\debug\calibrate.exe throttle_step
.\calibrate\out\debug\calibrate.exe hover_trim
```

### 1. `throttle_step`

The drone starts at rest on the ground. A visual vertical channel turns point tracks into a hypothesis of height (px) and vertical speed (px/s) in that flight's own scale. Each sample carries support, quality and validity reasons. A missing sample stays invalid and is never stored as zero.

The scale locks once a track has moved down by at least 1 px. The same `stepUs` (0.2 s) is the stick hold and the speed-slope window. The sweep raises throttle by 80 per step until a valid climb (`liftoffThrottle`), dumps 150 below it, then cuts until a valid descent (`stopClimbThrottle`).

### 2. `hover_trim`

The drone holds 1 s at \(u_{lift}\), then coasts at \(u_{eq}\) until the speed crosses zero. That apex is \(h_{ref}\). It then holds for 5 s with the active model's \(k_h\):

\[
u = u_{eq} - \frac{k_h}{k_u}(h - h_{ref}) - \frac{k_v}{k_u} v
\]

Staying inside \(\pm 0.5\,\mathrm{px}\) accepts \(k_h\). Motion both above and below \(h_{ref}\) means decrease \(k_h\). Never rising above \(h_{ref}\) means increase it. Run the test again after each change.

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
