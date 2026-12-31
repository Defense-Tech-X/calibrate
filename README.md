# calibrate

Flies experiments that check the plant model against the drone and records the flights for the offline analysis. **It only reads the model** (`plant\models\active.json`): coefficients come from `analysis\model_check.py` and `analysis\horizontal_check.py` over accepted flights and are written into the file by hand. The method is in `README.md` of the project, the plan in `ROADMAP.md`, the flights so far in `sessions\FLIGHTS.md`.

The vertical channel, sideways motion on the roll stick and forward motion on the pitch stick are covered. Yaw stays neutral.

## Build

```powershell
.\scripts\build.ps1 -Preset release
```

Binaries: `out\release\calibrate.exe`, `out\release\replay.exe`. **Fly the release build:** the debug one is too slow for the takeoff solution, and late estimates make the drone swing. For the same reason run nothing heavy while a drone is in the air.

## Run

Start the stand by hand, each application in its own terminal: VelociDrone, `vision-host`, `vision-client` (and `observer` when needed). The virtual controller must be installed and started. **Check that MODE in the simulator's HUD is Angle:** the journal keeps the mode that was sent, not the one the simulator is in. **Keep the simulator's window active until the landing:** without focus it ignores the stick and flies on with the last throttle.

Run from `D:\projects\bpla`. One run is one flight. Ctrl+C cuts the throttle and stops.

```powershell
.\calibrate\out\release\calibrate.exe throttle_step
```

```powershell
.\calibrate\out\release\calibrate.exe hover_trim
```

```powershell
.\calibrate\out\release\calibrate.exe place_hold
```

The same way: `roll_step`, `pitch_step`, `blind_move`, `long_hold`, `tilt_swing`. `roll_step` and `pitch_step` take the stick offset from the center in counts, 512 by default, `tilt_swing` 4096:

```powershell
.\calibrate\out\release\calibrate.exe roll_step 1024
```

Exit code 0: the flight went through all its phases; 2: it did not; 1: it did not start. Whether the hypothesis held is in the report, not in the exit code.

## The simulator

VelociDrone, a window of 1280×800 on the second monitor (1920×1080), track `492 - level 01 pylons`. `vision/vision-settings` holds the place of the window's client area: measure it again when the window has moved.

- **A new race:** Abort, Start, wait until RACE TIME runs, check MODE = Angle and WIND SPEED in the HUD, then run `calibrate`. Nothing may cover the window during the flight.
- **Wind:** MENU, CHANGE TRACK, WIND SETTINGS, then FLY at the current track and Start. Flights for the model need a wind of 0. Direction 180 blows from the left, 90 from behind, 225 from ahead on the left. Strength 30 reads as 8-35 in gusts of WIND SPEED in the air and about a sixth of it on the ground.
- **WIND SPEED 0 although a wind is set:** the race has not taken it. Abort, MENU, CHANGE TRACK, FLY at the current track, BACK, Start.
- **The drone** (Quad settings, readable only while no race runs): camera 35° up, field of view 109°, 518 g, motors 2050KV, props 51366.
- **After a restart of `vision-host` restart `vision-client` too,** or no point cloud arrives (`vision/README.md`).
- **No video through `observer` in flights for the model:** the clouds then came only 25-28 times a second.

## Experiments

Each one starts grounded: 3 s of throttle 0 and centered sticks (arm the craft), a vision track reset, then a still point cloud for 1 s.

Experiments in the air then take the **start position** (`phases/StartPosition.hpp`): a takeoff, then 8 px held until the height, smoothed over 0.1 s, has stayed within ±0.5 px for 2 s. The picture there becomes the reference of vision's points and of all motion channels (`AnchorScene`, see `plant/README.md`). From the first px of height on, the drone also holds its place over the takeoff point, so a wind does not carry it off. Not settled within 20 s after the reference has reached 8 px, the flight lands. The takeoff depends on the experiment:

- **straight to 8 px** (`ClimbToHeight`), all the horizontal experiments: climb at \(u_{climb}\) until the model's coast \(v/k_v\) reaches 8 px, then follow that coast on the hold law. The start position is ready 6 s after the first height is seen;
- **climb and coast** (`AcquireHover`), `hover_trim`: climb at \(u_{climb}\) for 1 s after the first height, coast at \(u_{eq}\) for 4 s, up to 24-40 px, then come down to 8 px at 1.5 px/s. It takes 20-30 s.

| Experiment | Flight | Hypothesis |
|---|---|---|
| `throttle_step` | the stick alone, no hold law: up at 1000/s until the drone is seen lifting (a valid height, 1 px), out of the cushion to 5 px, down at 100/s until it descends, down to the ground | the model's \(u_{lift}\) is within 1000 counts below the throttle the drone was seen lifting at (it answers the stick late) |
| `hover_trim` | the start position, held 10 s more on the hold law; land on the same law | the height stays within ±0.5 px of the target over the last 5 s |
| `roll_step`, `pitch_step` | the start position, then the roll or pitch stick held 512 counts (or as many as the command line says) over the center for 4 s, neutral for 4 s, the same under it; land | equal holds bring the drone back, to within a quarter of the way it went first |
| `place_hold` | the start position, then on the hold law 8 px to the right, to the left and back, 6 px ahead and back, 4 s at each place, and a minute at the start; land | the drone stays within 1 px of the path and of the place |
| `blind_move` | the start position, a move right and one ahead on the hold law, which teach the plant the px of the flight, then 8 px right, left and ahead on the model's forecast alone, each with a return on the hold law; land | the model alone brings the drone to within 1 px of the place |
| `long_hold` | the start position, held for 5 minutes; land. The flight for a wind | the drone stays within 0.5 px of the point on all three axes |
| `tilt_swing` | the start position, then hard swings of the roll and the pitch stick, half a second to each side, with a return after each; land | the drone goes where the model puts it, to within 0.5 px; shows errors of the camera, which look like a way that follows the tilt |

A hypothesis is `confirmed`, `refuted` or `not tested`. A refuted one is a result, not a failed flight. The experiments suggest no coefficients.

**Touchdown:** the height is down to 0.5 px, or below 2 px it has found no new low for 1 s; the throttle then winds down to 0 over 2 s.

Lost vision (no point cloud for 1 s, or fewer than 20 points once a cloud held 20) fails the flight and cuts the throttle. So does a crash: a height under -5 px or a speed over 30 px/s (`CrashGuard`), except in the phases that bring the drone to the ground, where a hard touch nods it as much. If another phase of an experiment in the air fails, the drone still lands on the model; it also lands once it has gone 25 px over the ground (px of visual height).

## Conclusions

- **A flight checks the model, the analysis corrects it.** An experiment that tunes what it checks proves nothing.
- **Every horizontal experiment starts from the same steady position in the air,** so its result does not carry the takeoff in it. The place is held from the first px of height on: a wind takes the drone before the start position is reached.
- **Hard motion shows the errors, a quiet hold hides them:** the wrong camera center was seen on `tilt_swing`, not on `hover_trim`.
- **A tolerance belongs to its conditions.** The 0.5 px of `long_hold` is one for calm air. In a wind of 30 the drone keeps within 1 px for 94-98 % of the time and goes 2-2.5 px off in the two strongest gusts of five minutes, so the hypothesis reads `refuted` although the hold works.
- **A guard must know the phase:** the touch of the ground looks like a crash in the picture.
- **When the drone swings, look at the flight's conditions first:** the rate and the age of the estimates, the load of the computer, the focus of the window, and only then at the model.

## After the flight

A session `sessions\<id>` holds:

- `journal.bin`: the whole flight and the model it started on (see `plant/README.md`); read it with `replay` and `analysis\describe.py`, never in an LLM;
- `experiment.json`: the outcome, the hypothesis and what the flight showed;
- `telemetry.jsonl`: the old log, to be removed (`ROADMAP.md`, «Долги»).

Before the recording is analysed, the person who watched the flight says whether it is **accepted** for the model fit: nothing but the model's sticks moved the drone. A snag, a collision, wind, late estimates, a mode other than Angle or a lost scene rules it out, even when the outcome is `completed`.

## Structure

```
main.cpp, Experiment.*      one run: load the model, open the channels, fly, report
flight/                     Phase, runFlight (phases in order, then the landing), VisionGuard, CrashGuard
phases/                     shared phases: NeutralHold, TrackReset, VerifyStill, Grounded, Takeoff (AcquireHover, ClimbToHeight),
                            SettleAtHeight, AnchorScene, StartPosition, StayOver, HeightRamp, HorizontalPath, MoveAndHold, Land
experiments/throttle_step/  LiftRamp, ClimbOut, StopRamp, Descend
experiments/hover_trim/     HoldProbe
experiments/tilt_step/      roll_step and pitch_step: StickHold
experiments/tilt_swing/     StickSwing
experiments/moves/          place_hold, blind_move, long_hold: MovesReport
experiments/FromStartPosition.*  a flight from grounded through the start position to the landing
```
