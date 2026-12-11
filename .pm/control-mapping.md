# JoJa Control Mapping (TeleOp — single driver)

Priority when several are held: **Reverse > Intake > idle**. Flywheel and stopper are independent.

## gamepad1

Shooting is **manual**: the driver spins up and opens the stopper whenever they want. Nothing waits for the flywheel.

| Control | Action | Subsystem | Resulting State/Behavior |
|---|---|---|---|
| Left stick Y | Drive forward/back | Drivetrain | `MANUAL`, robot-centric, full speed |
| Left stick X | Strafe left/right | Drivetrain | `MANUAL` |
| Right stick X | Turn | Drivetrain | `MANUAL` |
| Right trigger (hold, > 0.3) | Spin flywheel + indexer | Flywheel, Indexer | Per-side PIDF (boost) to `FLYWHEEL_TARGET_RPM`. Indexer `FEEDING` if stopper open, `INTAKING` if closed. Intake NOT run. Keeps going 0.5 s after release |
| Right bumper / R1 (press) | Toggle stopper | Stopper | `CLOSED` ↔ `OPEN`. Starts `CLOSED`. Indexer + intake feed once it is fully open. 2026-11-18: back on R1 (was Y), no auto shoot |
| (automatic, after Y) | Turret aims at target | Turret | 2026-12-09: always aims (no heading cases, no error bound). angle = (atan2(target y - y, target x - x) - heading - TURRET_ZERO_FACES_DEG + 90) mod 360, shorter way. Target 1 / 2 by robot x zone |
| D-pad left / right (HOLD, before Y) | Straighten the turret | Turret | Turns it slowly (TURRET_NUDGE_DEG_S). Turret starts at 270 and turns to 90 at Play |
| Y (press) | Zero | Odometry, Turret | Position = A pose, turret angle = 90 here; the turret starts aiming |
| Y (press) | Set position to (0,0) | Odometry | Pose = `A_X, A_Y, A_HEADING_DEG`. 2026-11-20: was A |
| Left trigger (hold, > 0.3) | Intake / feed | Intake, Indexer, Stopper | Flywheel off: press → stopper `CLOSED`, Intake + Indexer `INTAKING`. Flywheel on + stopper open: Indexer `FEEDING` (shoots), stopper not touched |
| X (hold) | Outtake (reverse) | Intake, Indexer | Intake `REVERSING`, Indexer `REVERSING` (stopper unchanged). 2026-11-11: was B |
| B (press) | Blockers up / down | Blocker | Toggles `UP` / `DOWN`; starts `DOWN`. 2026-12-10 |
| Left bumper / L1 (press) | Toggle match loader | Match Loader | Toggle only. Starts `UP` (0.64); each press `DOWN` (0.29) ↔ `UP` |

**To shoot:** hold right trigger (flywheel) → press R1 to open the stopper → balls feed → press R1 again to close. Flywheel keeps spinning 0.5 s after you let go of RT.

**While the stopper is open:** a side more than 30 RPM below target gets full power (shot recovery), and the indexer pauses while either side is more than 100 RPM below target, then feeds again once both are back within 40 RPM (feed gate). So each ball hits a wheel that is back at full speed.

**D-pad up / down (press):** flywheel target RPM +10 / -10 (0..6000; 2026-11-22: was 100), on top of the distance RPM. Shown as "Target RPM" on the Driver Hub. Goes back to `FLYWHEEL_TARGET_RPM` from the code when TeleOp stops (2026-11-18).

**Target RPM by distance (2026-11-18, `RPM_BY_DISTANCE`):** every loop the target RPM comes from the distance to the target the aim picks (target 1 / 2 by robot x), straight line between the 4 `RPM_DIST`/`RPM_AT_DIST` points in RoboConstants. All 4 start at 3255 until the team tunes them.

Unused: A (M1 / M2), stick buttons, back, start. (Match loader zero offset is set in JoJa Hardware Test, not here.)

### Init only (Autonomous OpModes)

| Control | Action |
|---|---|
| D-pad left | Select Blue alliance |
| D-pad right | Select Red alliance (mirrors poses) |

## gamepad2

Not used (single driver).


**2026-11-18: auto shoot and the "stopper forced closed when RT not held" rule are REMOVED from TeleOp** (manual again; autos still use AutoShoot). Old notes below for history.

**Auto shoot (2026-11-09):** holding RT spins up the flywheel; once both sides are within `AUTO_SHOOT_READY_RPM` of target for `AUTO_SHOOT_READY_S`, the stopper opens by itself. Each ball is detected as an RPM dip; once no new dip for `AUTO_SHOOT_EMPTY_S` (or no ball within `AUTO_SHOOT_NO_BALL_S`, or `AUTO_SHOOT_MAX_S`), the stopper closes. Once per RT press. Y still toggles the stopper by hand and cancels auto until RT is released. Off switch: `AUTO_SHOOT_ENABLED`.

**Stopper (2026-11-09):** whenever RT is not held, the stopper is forced CLOSED (auto shoot or Y can only open it while RT is held).
