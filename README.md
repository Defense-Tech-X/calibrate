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

Start the stand by hand, each application in its own terminal: VelociDrone, `vision-host`, `vision-client` (and `observer` when needed). The virtual controller must be installed and started.

Run from `D:\projects\bpla`: sessions are written to `sessions\<id>` and the model to `plant\models\active.json`. Ctrl+C parks the throttle and stops.

```powershell
.\calibrate\out\debug\calibrate.exe throttle_step
.\calibrate\out\debug\calibrate.exe hover_trim
```

A session holds `journal.bin` (the flight journal, see `plant/README.md`), `experiment.json`, `model.json` and `telemetry.jsonl`. A flight is read with `replay`, `analysis\describe.py` and `analysis\analyze.py`; the journal itself is never opened in an LLM.

## Flights are built from phases

```
flight/                     Phase (with its intent and notes), runFlight (phases in order, one tick handed over on finish, then the landing if any)
phases/                     NeutralHold, TrackReset, VerifyStill, Grounded (the three in order), AcquireHover, HeightRamp, Land
experiments/                each experiment = shared phases + its own measuring phases
experiments/throttle_step/  the run (ThrottleStep), its lift ramp (LiftRamp), the search plan (LiftSearch), the search files
experiments/hover_trim/     the run (HoverTrim) and its hold at a target height (HoldProbe)
```

Every experiment starts **grounded**: 3 s of throttle 0 and centered sticks (arm the craft), a vision track reset on the resting drone, then at least 1 s of a still point cloud.

A `hover_trim` flight ends with **`Land`**, also right after a phase fails. `throttle_step` does not land by the model: the drone may be new, so it comes down on a fixed throttle under the one it was seen descending on. The landing uses the model: the hold law follows a height reference that starts at the current height and goes down at \(h_{ref}/2\) per second, within 0.5..2 px/s, so the drone slows near the ground (\(u_{eq}\) until the height is valid). Touchdown is the height down to 0.5 px over the ground reference of the flight's scale: there the throttle winds down linearly to 0 over 2 s, as a pilot lowers the stick (waiting for a still drone kept it skating on the ground cushion for 10-15 s; a cut at once dropped it from 0.5 px). A drone whose scale never locked has not left the ground, so the throttle goes to 0 at once. Without a valid speed for 1 s in the air, or without touchdown in 40 s, the landing fails and the throttle is cut. Ctrl+C cuts the throttle at once and marks the flight `aborted`: such flights stay out of the analysis. **Lost vision** fails the flight the same way, the landing included: no point cloud for 1 s (`vision-client` down), or fewer than 20 tracked points once a cloud held 20 (`flight/VisionGuard`). The journal keeps the outcome of the measuring phases and the ending (`landed` or `throttle cut`) apart. One run is one flight; a series is several runs.

### 1. `throttle_step`

The drone starts at rest on the ground. A visual vertical channel turns point tracks into a hypothesis of height (px) and vertical speed (px/s) in that flight's own scale. Each sample carries support, quality and validity reasons. A missing sample stays invalid and is never stored as zero.

The scale locks once a track has moved down by at least `motionThresholdPx` (1 px), the threshold of visible vertical motion: a smaller common shift of the point cloud is treated as noise, and heights below it are not trusted. Vertical speed is the slope of visual height over the last `speedWindowUs` (0.2 s), in px/s of the point cloud. Both are measurement parameters, not drone properties, and both add to the detection delay that biases `liftoffThrottle` upward.

One run is **one flight through every regime the model check needs**, and one experiment of a pilot's search for \(u_{lift}\). No model is used in it: the drone may be new.

1. **Lift:** from 0 the stick rises until the drone is seen lifting: a valid visual height (a rise of 1 px), as a pilot sees it; the jolt of a fast stick (around 10500 at 1000/s) moves the points less.
2. **Climb-out:** from that throttle the stick rises by 200 every 0.5 s while the drone still floats under 2 px, until the height reaches 5 px (limit 15 s, else the run fails).
3. **Stop:** the stick drops back to the start of the liftoff region (at or under the throttle the drone lifted on), then goes down at 100/s until the height has stayed 2 px under the highest one for 0.5 s. The throttle at the highest height is where the climb stopped: the top of the balance band seen from above.
4. **Descent:** the stick holds the throttle the drone was seen going down on until the height is down to 0.5 px (limit 40 s), then goes down to 0 over 2 s, as a pilot lowers it.

The phases switch on the height, held over time, as a pilot sees it: the visual speed jumps by several px/s from frame to frame, and one sample of it once read as a descent at 13689 while the drone was still climbing; the drone then held 13489 up to the top of the frame (745278812319). The stop starts from the liftoff region because the liftoff seen on a fast stick lies up to 1000 above the real one: the climb from there leaves the frame.

The detections only switch the phases; the journal keeps the whole flight, and `analysis\model_check.py` checks any form of the model against such flights (prediction against the observed height and speed). A flight takes about 45 s.

The search for \(u_{lift}\) takes two experiments:

1. The lift at 1000/s from 0.
2. The lift at 1000/s from 0 to the start of the region found by experiment 1, then at 100/s, at most 1000 above the answer of experiment 1 (else the run fails).

Slower does not work on this stand: at 10/s and 1/s the drone skates on its cushion for over a minute, drifts off and is never seen lifting (736850033657, 733082266125).

- **Region:** the drone answers the stick late, and the faster the stick, the sooner: it was seen lifting ~0.3 s after 12000 at 1000/s and ~2 s after at 100/s. So a liftoff seen at throttle \(u\) lies within \([u - 1000, u]\) after the 1000/s experiment and \([u - 300, u]\) after the 100/s one, both with margin. The region is kept narrow on purpose: from about 10000 on the drone skates sideways on its cushion, and a long skate delays seeing the liftoff (12514 at 100/s after a 33 s skate, 12266 at 1000/s). The next experiment reaches the start of that region at the faster speeds and never jumps there: a jump near the liftoff hops the drone off.
- **Model:** the answer of experiment 2 goes into the active model as `liftoffThrottle` \(= u_{lift}\): the least throttle that lifts the drone off the ground, where it floats ~1 px on its cushion, the bottom of the balance band whose middle is \(u_{eq}\). `stopClimbThrottle` and `climbOutThrottle` stay as they are. A run after that flies nothing and prints \(u_{lift}\); `--restart` starts a new search, so new flights of this kind start with it. Every run prints where the drone was seen lifting, the region, the climb-out throttle, where the climb stopped, the descent throttle and whether the touchdown was seen; a liftoff on an earlier, faster leg is printed as a warning.
- The search state (`plant\models\throttle_step.json`) holds the answers so far; every run is appended to `plant\models\throttle_step.passes.jsonl` and copied to the session's `experiment.json`. A failed or aborted run leaves the state unchanged: the same experiment repeats. `calibrate.exe throttle_step --restart` renames both files with the session id and starts a fresh search (new scene, new drone, or a state file from an older search).

### 2. `hover_trim`

`hover_trim` tests the hold law (the inverse model) of the active model on the stand. It fits nothing: the coefficients come from `analysis\model_check.py` over the recorded flights, and its own flights join them.

After `grounded`, `AcquireHover` climbs at \(u_{climb}\) until the height is valid and 1 s more, then coasts at \(u_{eq}\) for 4 s (~15-18 px, a fixed time rather than the apex: a false descent in the estimate would end an apex search early). `HoldProbe` then moves the height reference from that height to 8 px at 1.5 px/s and holds it for 10 s with the active model's \(k_h\):

\[
u = u_{eq} - \frac{k_h}{k_u}(h - h_{ref}) - \frac{k_v}{k_u} (v - v_{ref})
\]

where \(v_{ref}\) is the reference's own speed. The arrival tests the law: the report gives the overshoot past 8 px, the time the height last left \(\pm 0.5\,\mathrm{px}\) after the reference arrived, the range over the last 5 s and the mean throttle over the last 2 s (the equilibrium throttle at 8 px once the drone has settled). Staying inside \(\pm 0.5\,\mathrm{px}\) over the last 5 s accepts \(k_h\). Crossing the target outside the band (oscillation) means decrease \(k_h\); staying off the band on one side means increase it. Run the test again after each change. The landing follows the same law.

## Model file

`plant\models\active.json` (schema 3) holds only what the experiments measured, plus the scales it is expressed in:

- `basis`: flight mode, each stick's `min`/`max`/`neutral` in HID counts, the visual channel's `speedWindowUs` and `motionThresholdPx`;
- `sticks`, lowest first: `liftoffThrottle` (\(u_{lift}\)), the least throttle that lifts the drone off the ground (it floats ~1 px on its cushion), written by `throttle_step`; `stopClimbThrottle` (\(u_{eq}\)), the hover throttle in free air, from `analysis\model_check.py`, written by hand; `climbOutThrottle` (\(u_{climb}\)), the least throttle that, held, climbs the drone out of its cushion within ~2 s: the takeoff throttle of `AcquireHover`, written by hand (how to measure it: ROADMAP, open question 6);
- `vertical`: `kU`, `kV` (from `analysis\model_check.py` over the flights of the new scene, written by hand) and `kH`. With an exact model the hold law makes \(\ddot e = -k_h e - 2k_v \dot e\): \(k_h\) is the square of the closed-loop frequency, and the damping comes from \(k_v\) of the model.

How each value was checked (status, hold span, heights) stays in the session's `experiment.json`. Every run writes the session's `model.json`. `active.json` is replaced by a successful `hover_trim` and by the second `throttle_step` experiment (only `liftoffThrottle`); the search itself stays in `throttle_step.json` next to it.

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
