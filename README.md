# calibrate

Flies experiments that check the plant model against the drone and records the flights for the offline analysis. **It only reads the model** (`plant\models\active.json`): coefficients come from `analysis\model_check.py` over accepted flights and are written into the file by hand. The policy and the plan are in `D:\projects\bpla\ROADMAP.md`.

Only the vertical channel is covered so far.

## Build

```powershell
.\scripts\build.ps1
```

Binaries: `out\debug\calibrate.exe`, `out\debug\replay.exe`.

## Run

Start the stand by hand, each application in its own terminal: VelociDrone, `vision-host`, `vision-client` (and `observer` when needed). The virtual controller must be installed and started. **Check that MODE in the simulator's HUD is Angle:** the journal keeps the mode that was sent, not the one the simulator is in.

Run from `D:\projects\bpla`. One run is one flight. Ctrl+C cuts the throttle and stops.

```powershell
.\calibrate\out\debug\calibrate.exe throttle_step
```

```powershell
.\calibrate\out\debug\calibrate.exe hover_trim
```

Exit code 0: the flight went through all its phases; 2: it did not; 1: it did not start. Whether the hypothesis held is in the report, not in the exit code.

## Experiments

Each one starts grounded: 3 s of throttle 0 and centered sticks (arm the craft), a vision track reset, then a still point cloud for 1 s.

| Experiment | Flight | Hypothesis |
|---|---|---|
| `throttle_step` | the stick alone, no hold law: up at 1000/s until the drone is seen lifting (a valid height, 1 px), out of the cushion to 5 px, down at 100/s until it descends, down to the ground | the model's \(u_{lift}\) is within 1000 counts below the throttle the drone was seen lifting at (it answers the stick late) |
| `hover_trim` | climb at \(u_{climb}\), coast at \(u_{eq}\) for 4 s, move to 8 px at 1.5 px/s and hold 10 s on the hold law, land on the same law | the height stays within ±0.5 px of the target over the last 5 s |

A hypothesis is `confirmed`, `refuted` or `not tested`. A refuted one is a result, not a failed flight. The experiments suggest no coefficients.

Lost vision (no point cloud for 1 s, or fewer than 20 points once a cloud held 20) fails the flight and cuts the throttle. If another phase of `hover_trim` fails, the drone still lands on the model.

## After the flight

A session `sessions\<id>` holds:

- `journal.bin`: the whole flight and the model it started on (see `plant/README.md`); read it with `replay` and `analysis\describe.py`, never in an LLM;
- `experiment.json`: the outcome, the hypothesis and what the flight showed;
- `telemetry.jsonl`: the old log, until S11.

The person who watched the flight says whether it is **accepted** for the model fit: nothing but the model's sticks moved the drone. A snag, a collision, wind, a mode other than Angle or a lost scene rules it out, even when the outcome is `completed`.

## Structure

```
main.cpp, Experiment.*      one run: load the model, open the channels, fly, report
flight/                     Phase, runFlight (phases in order, then the landing), VisionGuard
phases/                     shared phases: NeutralHold, TrackReset, VerifyStill, Grounded, AcquireHover, HeightRamp, Land
experiments/throttle_step/  LiftRamp, ClimbOut, StopRamp, Descend
experiments/hover_trim/     HoldProbe
```
