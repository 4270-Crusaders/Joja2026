package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.MatchLoader;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Blocker;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.Battery;
import org.firstinspires.ftc.teamcode.utils.CurrentMonitor;
import org.firstinspires.ftc.teamcode.utils.LoopTimer;

/**
 * JoJa Tele-A: driver TeleOp. MANUAL shooting (2026-11-18, like before auto shoot): RT spins the flywheel, R1 opens /
 * closes the stopper, and the indexer + intake feed once the stopper has FINISHED opening (STOPPER_OPEN_TIME_S).
 * TURRET (2026-12-10): it starts at 270 (where the auto leaves it) and turns to 90 at Play. Before Y: hold D-pad
 * left / right to straighten it by hand. Y = set (0,0) AND turret angle = 90 here, then it always aims at target 1 or 2.
 * Later Y presses only reset (0,0): the turret angle is set by the first Y only (2026-12-13).
 * A / B do nothing.
 */
@TeleOp(name="JoJa Tele-A", group="Competition")
public class JoJaTeleOp extends OpMode {
    private TelemetryManager panels;
    private Telemetry tele;
    private static final double TRIGGER_THRESHOLD = 0.3;

    // ===== Subsystems =====
    private Drivetrain drivetrain;
    private Intake intake;
    private Indexer indexer;
    private Stopper stopper;
    private Blocker blocker; // B: up / down (starts DOWN)
    private Flywheel flywheel;
    private MatchLoader matchLoader;
    // Pedro (Pinpoint) position on the Pedro field. In TeleOp it only reads the position (never drives the motors).
    private Follower follower;
    private Turret turret;
    private double aimDist = 0.0;
    private boolean zeroed = false; // Y pressed in this TeleOp: the turret may aim
    private double turretManualDeg = 0; // before Y: the D-pad moves the turret here (actual angle)
    private final ElapsedTime turretNudgeTimer = new ElapsedTime();
    private int aimTarget = 0; // which target the turret aims at (by robot x). 0 = not picked yet

    // ===== Utils =====
    private GamepadEx driverOp;
    private boolean intakeWasHeld = false; // for left-trigger press / release edges
    private LoopTimer loopTimer; // 5-10 ms loop, telemetry every 50 ms (see utils/LoopTimer)
    private static final double FLYWHEEL_RUN_ON_SECONDS = 0.5; // flywheel keeps spinning this long after RT is released
    private static final double TARGET_RPM_STEP = 10.0; // D-pad up / down changes the target RPM by this much (2026-11-22: was 100)
    private double codeTargetRpm; // FLYWHEEL_TARGET_RPM at init, put back in stop() so the autos use the normal value
    private double rpmOffset = 0.0; // D-pad up / down total (+/- 100 per press)
    private final ElapsedTime sinceSpinReleased = new ElapsedTime();
    private boolean spunSinceStart = false;
    private java.util.List<LynxModule> hubs;
    private CurrentMonitor amps; // RoboConstants.CURRENT_MONITOR: amps per motor on the Driver Hub / Panels


    @Override
    public void init() {
        // Panels: subsystems write to `tele`; panels.update(telemetry) sends it to Panels AND the Driver Hub
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        // Bulk reads: all motor encoders/velocities in one read per hub per loop. Much faster loop, so the
        // flywheel reacts sooner when a POLLEN slows it. Cache is cleared at the start of every loop.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        drivetrain = new Drivetrain(hardwareMap,
                RoboConstants.DRIVE_LEFT_FRONT_NAME,
                RoboConstants.DRIVE_LEFT_BACK_NAME,
                RoboConstants.DRIVE_RIGHT_FRONT_NAME,
                RoboConstants.DRIVE_RIGHT_BACK_NAME, tele);
        intake = new Intake(hardwareMap, RoboConstants.INTAKE_MOTOR_NAME, tele);
        indexer = new Indexer(hardwareMap, RoboConstants.INDEXER_MOTOR_NAME, tele , null );
        stopper = new Stopper(hardwareMap, RoboConstants.STOPPER_SERVO_NAME, tele);
        blocker = new Blocker(hardwareMap, tele); // starts DOWN
        flywheel = new Flywheel(hardwareMap, RoboConstants.FLYWHEEL_LEFT_MOTOR_NAME, RoboConstants.FLYWHEEL_RIGHT_MOTOR_NAME, tele);
        matchLoader = new MatchLoader(hardwareMap, RoboConstants.MATCH_LOADER_SERVO_NAME, tele);
        turret = new Turret(hardwareMap, tele);
        follower = Constants.create(hardwareMap); // keep the robot still during init (Pinpoint IMU calibrates)
        // Pedro just set the drive motors to FLOAT (coast), so the robot slid in TeleOp. Set BRAKE THROUGH Pedro:
        // it remembers the last setting and skips re-sending it. Setting it behind Pedro's back (2026-11-11 first fix)
        // made it skip switching to FLOAT for paths, so R1 drove with brakes on and stopped in the wrong spot.
        ((Mecanum) follower.drivetrain).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Start where the auto ended (real field position, needed for hive aiming); no auto run = the A pose
        follower.setPose(startPose());

        // util
        driverOp = new GamepadEx(gamepad1);
        codeTargetRpm = RoboConstants.FLYWHEEL_TARGET_RPM;
        amps = new CurrentMonitor()
                .add(hardwareMap, "Flywheel L", RoboConstants.FLYWHEEL_LEFT_MOTOR_NAME)
                .add(hardwareMap, "Flywheel R", RoboConstants.FLYWHEEL_RIGHT_MOTOR_NAME)
                .add(hardwareMap, "Indexer", RoboConstants.INDEXER_MOTOR_NAME)
                .add(hardwareMap, "Intake", RoboConstants.INTAKE_MOTOR_NAME)
                .add(hardwareMap, "Drive LF", RoboConstants.DRIVE_LEFT_FRONT_NAME)
                .add(hardwareMap, "Drive LB", RoboConstants.DRIVE_LEFT_BACK_NAME)
                .add(hardwareMap, "Drive RF", RoboConstants.DRIVE_RIGHT_FRONT_NAME)
                .add(hardwareMap, "Drive RB", RoboConstants.DRIVE_RIGHT_BACK_NAME);

        tele.addData(">", "Robot Ready.  Press Play.");
        panels.update(telemetry);
    }

    @Override
    public void start() {
        loopTimer = new LoopTimer();
        follower.setPose(startPose()); // again at Play: the Pinpoint may still have been calibrating at Init
        for (LynxModule hub : hubs) hub.clearBulkCache();
        turret.setAngleHere(RoboConstants.TURRET_TELE_START_DEG); // it's at 270 when Tele starts (where the auto left it)
        turretManualDeg = RoboConstants.TURRET_TELE_HOME_DEG;     // ...and turns to 90 now
        turretNudgeTimer.reset();
        // used once: the next TeleOp (without a new auto first) must not start from this old auto position
        startedFromAuto = JoJaPedroAuto.lastPose != null;
        JoJaPedroAuto.lastPose = null;
    }

    private boolean startedFromAuto = false;

    /** Where the auto ended, or the A pose if no auto ran since the last TeleOp. */
    private static Pose startPose() {
        return JoJaPedroAuto.lastPose != null ? JoJaPedroAuto.lastPose : aPose();
    }

    // During INIT too, so the Graph variables show up in Panels before you press Play
    @Override
    public void init_loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        tele.addData(">", "Robot Ready.  Press Play.");
        graph();
        panels.update(telemetry);
    }

    @Override
    public void loop() {
        loopTimer.tick(); // steady loop time + decides if this is a telemetry loop
        for (LynxModule hub : hubs) hub.clearBulkCache(); // fresh sensor readings this loop (one read per hub)
        driverOp.readButtons();

        /*
         * Drive Stuff
         */
        double fwd = driverOp.getLeftY(), strafe = driverOp.getLeftX(), turn = driverOp.getRightX();
        follower.localizer.update(); // position only: in TeleOp Pedro never drives the motors

        // ===== Turret (2026-12-09) =====
        pickTarget(follower.pose()); // target 1 or 2 (zone by robot x) + distance to it (for the turret AND the RPM)
        // BEFORE Y: hold D-pad left / right = turn the turret by hand. AFTER Y: it always aims at the target.
        double nudgeDt = Math.min(0.1, turretNudgeTimer.seconds());
        turretNudgeTimer.reset();
        if (!zeroed) {
            boolean left = driverOp.getButton(GamepadKeys.Button.DPAD_LEFT);
            boolean right = driverOp.getButton(GamepadKeys.Button.DPAD_RIGHT);
            if (left != right) turretManualDeg += (left ? 1 : -1) * RoboConstants.TURRET_NUDGE_DEG_S * nudgeDt;
            turret.holdActual(turretManualDeg);
        } else {
            // Aim offset (2026-12-13, RoboConstants.TURRET_T1_/T2_..._DEG, + = left): split at target 1's x.
            // Target 1: x < 45.5 -> 20 more RIGHT, x >= 45.5 -> 10 more LEFT. Target 2: x < 45.5 -> 10 more LEFT, x >= 45.5 -> 20 more RIGHT.
            boolean beforeTarget1X = follower.pose().x() < RoboConstants.AIM_TARGET1_X;
            double extraLeft = aimTarget == 1
                    ? (beforeTarget1X ? -RoboConstants.TURRET_T1_BEFORE_RIGHT_DEG : RoboConstants.TURRET_T1_AFTER_LEFT_DEG)
                    : (beforeTarget1X ? RoboConstants.TURRET_T2_BEFORE_LEFT_DEG : -RoboConstants.TURRET_T2_AFTER_RIGHT_DEG);
            turret.aimAt(follower.pose(),
                    aimTarget == 1 ? RoboConstants.AIM_TARGET1_X : RoboConstants.AIM_TARGET2_X,
                    aimTarget == 1 ? RoboConstants.AIM_TARGET1_Y : RoboConstants.AIM_TARGET2_Y, extraLeft);
        }
        drivetrain.drive(fwd, strafe, turn);

        // ===== Match loader toggle =====
        if (driverOp.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) { // L1: match loader up/down
            matchLoader.toggle();
        }
        // 2026-11-09: the match loader MIDDLE position has no button (MatchLoader.middle() etc. still exist).

        // ===== Odometry: Y = this spot is (0,0) (2026-11-20: was A) =====
        if (driverOp.wasJustPressed(GamepadKeys.Button.Y)) {
            follower.setPose(aPose()); // x, y AND heading (RoboConstants A_...)
            aimTarget = 0; // pick the target again on the new map
            // 2026-12-13: the turret angle is set on the FIRST Y only. Pressing Y again later resets the position
            // (above) but never re-zeros the turret, so a mid-match Y can't throw its angle off.
            if (!zeroed) {
                turret.setAngleHere(RoboConstants.TURRET_TELE_HOME_DEG); // this is 90 (after any D-pad straightening)
                turretManualDeg = RoboConstants.TURRET_TELE_HOME_DEG;
                zeroed = true;
            }
        }

        // Blockers: B = up / down (2026-12-10). They start DOWN.
        if (driverOp.wasJustPressed(GamepadKeys.Button.B)) blocker.toggle();

        // Outtake (reverse intake + indexer): hold X (2026-11-11: was B)
        boolean reverseHeld = driverOp.getButton(GamepadKeys.Button.X);
        boolean spinHeld = driverOp.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > TRIGGER_THRESHOLD;
        boolean intakeHeld = driverOp.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > TRIGGER_THRESHOLD;

        // ===== Manual shooting: the driver decides when to shoot (2026-11-18: back to manual, no auto shoot) =====
        // Right trigger (hold) spins the flywheel ONLY (no intake). It keeps spinning FLYWHEEL_RUN_ON_SECONDS
        // after RT is released. R1 toggles the stopper OPEN / CLOSED (back on R1 like before; Y does nothing).
        if (spinHeld) {
            spunSinceStart = true;
            sinceSpinReleased.reset();
        }
        boolean flywheelOn = spinHeld || (spunSinceStart && sinceSpinReleased.seconds() < FLYWHEEL_RUN_ON_SECONDS);
        if (flywheelOn) {
            flywheel.spinUp();
        } else {
            flywheel.stop();
        }
        if (driverOp.wasJustPressed(GamepadKeys.Button.RIGHT_BUMPER)) {
            if (stopper.isOpen()) stopper.close(); else stopper.open();
        }
        // D-pad up / down: target RPM +/- TARGET_RPM_STEP on top of the normal / distance RPM (2026-11-18)
        if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_UP)) rpmOffset += TARGET_RPM_STEP;
        if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) rpmOffset -= TARGET_RPM_STEP;
        // Target RPM by distance to the target (RoboConstants RPM_BY_DISTANCE). The Flywheel reads
        // FLYWHEEL_TARGET_RPM, so it's written every loop; stop() puts the code value back for the autos.
        RoboConstants.FLYWHEEL_TARGET_RPM = Math.max(0.0, Math.min(6000.0, codeTargetRpm + rpmOffset)); // 2026-12-12: was a typed 2680; now the same FLYWHEEL_TARGET_RPM the autos use
        // Intaking closes the stopper automatically (on left-trigger press) so balls collect and hold.
        // Not while the flywheel is on: then the left trigger is how you feed balls into the shooter.
        if (intakeHeld && !intakeWasHeld && !flywheelOn) stopper.close();
        intakeWasHeld = intakeHeld;

        // Shooting = stopper open: the flywheel fights speed drops from POLLEN hitting the wheels at full power
        flywheel.setShooting(stopper.isOpen());
        // Feed gate: while a side is still recovering from the last ball, the indexer pauses so the next ball
        // doesn't hit an already-slow wheel (that's what took it down to ~2800)
        // It slows down (FEEDING_SLOW) instead of stopping: restarting from a dead stop browned out the hub.
        // Spin-up (wheels haven't reached speed yet): indexer waits completely (OFF).
        // 2026-11-05 proportional feed: once at speed, the indexer + intake slow down in proportion to the
        // flywheel dip (feed scale 1 = full, 0 = minimum) instead of full / slow. No stop-restart delays, and
        // they take less battery exactly when the flywheel needs it.
        Indexer.State shootFeed = flywheel.hasReachedSpeed() ? Indexer.State.FEEDING : Indexer.State.OFF;
        // 2026-11-17: feed only once the stopper has FINISHED opening (STOPPER_OPEN_TIME_S after it was told to
        // open), so the first ball never hits a half-open stopper. In order: stopper opens -> then indexer + intake.
        boolean shootingNow = flywheelOn && stopper.isFullyOpen();
        double feedScale = flywheel.getFeedScale();
        indexer.setFeedScale(feedScale);
        intake.setShootScale(feedScale);
        // Load shedding: while shooting, drive power drops toward DRIVE_SHOOT_MIN_SCALE as the dip gets worse
        // (1.0 = off). Spin-up isn't limited (feed scale is 0 then, but nobody is shooting yet).
        double driveScale = (shootingNow && flywheel.hasReachedSpeed())
                ? 1.0 - (1.0 - RoboConstants.DRIVE_SHOOT_MIN_SCALE) * (1.0 - feedScale) : 1.0;
        drivetrain.setPowerScale(driveScale);

        // ===== Intake / indexer (Reverse > shooting > spin-up > intake > idle) =====
        // 2026-11-17: while the flywheel is ON but the stopper is still CLOSED (spinning up / ramping to target),
        // intake + indexer stay OFF, even with the left trigger: all the battery goes to the flywheel.
        // They run only once it's SHOOTING (stopper open).
        if (reverseHeld) {
            intake.setState(Intake.State.REVERSING); // outtake (X) always works, e.g. to clear a jam
            indexer.setState(Indexer.State.REVERSING);
        } else if (shootingNow) {
            // Shooting (stopper open): indexer feeds, intake keeps balls coming (INTAKE_SHOOT_POWER)
            intake.setState(Intake.State.SHOOTING);
            indexer.setState(shootFeed);
        } else if (flywheelOn) {
            // Flywheel ramping up, stopper closed: nothing else runs
            intake.setState(Intake.State.OFF);
            indexer.setState(Indexer.State.OFF);
        } else if (intakeHeld) {
            // Left trigger, flywheel off: collect (stopper closed so balls stay in)
            intake.setState(Intake.State.INTAKING);
            indexer.setState(Indexer.State.INTAKING);
        } else {
            intake.setState(Intake.State.OFF);
            indexer.setState(Indexer.State.OFF);
        }

        // subsystem
        drivetrain.periodic();
        flywheel.periodic();
        intake.periodic();
        indexer.periodic();
        stopper.periodic();
        matchLoader.periodic();
        blocker.periodic();
        amps.update();

        if (!LoopTimer.telemetryNow()) return; // telemetry is slow: only every TELEMETRY_PERIOD_MS
        tele.addData("Battery", Battery.isLow() ? "%.2f V  LOW: swap battery soon" : "%.2f V", Battery.volts());
        tele.addData("Flywheel (RT)", spinHeld ? "ON (held)" : flywheelOn
                ? String.format("ON (stops in %.1f s)", FLYWHEEL_RUN_ON_SECONDS - sinceSpinReleased.seconds()) : "OFF");
        tele.addData("Target RPM (D-pad up/down)", "%.0f  (%s %+.0f)", RoboConstants.FLYWHEEL_TARGET_RPM,
                RoboConstants.RPM_BY_DISTANCE ? "by distance" : "fixed", rpmOffset);
        tele.addData("Distance to target", "%.1f in  (target %d)", aimDist, aimTarget);
        tele.addData("Blocker (B)", blocker.isUp() ? "UP" : "DOWN");
        tele.addData("Stopper (R1)", !stopper.isOpen() ? "CLOSED" : stopper.isFullyOpen() ? "OPEN" : "OPENING");
        Pose pose = follower.pose();
        if (!zeroed) tele.addLine("TURRET NOT AIMING YET: D-pad L/R = straighten it to 90, then Y");
        turret.telemetry();
        tele.addData("Position from", startedFromAuto ? "end of auto (A = reset)" : "A pose (no auto ran)");
        tele.addData("Odometry/X in", "%.2f", pose.x());
        tele.addData("Odometry/Y in", "%.2f", pose.y());
        tele.addData("Odometry/Heading deg", "%.1f", Math.toDegrees(pose.heading()));
        tele.addData("Match loader (L1 up/down)", matchLoader.getState());
        tele.addData("Loop ms", "%.1f", loopTimer.getLoopMs());
        tele.addData("Loop avg ms", "%.1f", loopTimer.getAverageMs());
        tele.addData("Loop max ms (last 1 s)", "%.1f", loopTimer.getMaxMs());
        tele.addData("Drive power scale", "%.2f", driveScale);
        amps.addTelemetry(tele);
        graph();
        panels.update(telemetry);
    }

    /**
     * Which target (aimTarget) and how far away it is (aimDist), every loop. By the robot's x: x > AIM_TARGET1_ZONE_X
     * = target 1, x < AIM_TARGET2_ZONE_X = target 2, in between = keep the last one (first time = the nearer one).
     */
    private void pickTarget(Pose p) {
        double d1 = Math.hypot(RoboConstants.AIM_TARGET1_X - p.x(), RoboConstants.AIM_TARGET1_Y - p.y());
        double d2 = Math.hypot(RoboConstants.AIM_TARGET2_X - p.x(), RoboConstants.AIM_TARGET2_Y - p.y());
        if (p.x() > RoboConstants.AIM_TARGET1_ZONE_X) aimTarget = 1;
        else if (p.x() < RoboConstants.AIM_TARGET2_ZONE_X) aimTarget = 2;
        else if (aimTarget == 0) aimTarget = d1 <= d2 ? 1 : 2;
        aimDist = aimTarget == 1 ? d1 : d2;
    }

    /** Target RPM for this distance: straight line between the 4 RoboConstants RPM_DIST points, flat past the ends. */

    /** The A button pose: RoboConstants A_X, A_Y, A_HEADING_DEG. */
    private static Pose aPose() {
        return new Pose(RoboConstants.A_X, RoboConstants.A_Y, Math.toRadians(RoboConstants.A_HEADING_DEG));
    }

    /**
     * Panels graph: plain number values, so the Graph tab can plot them.
     * In Panels open Graph and pick "Graph/Target RPM", "Graph/Left RPM", "Graph/Right RPM", "Graph/Top", "Graph/Bottom".
     *
     * Zoom: the Panels graph has no y-axis setting, it always fits whatever lines are ticked. So the RPM lines are
     * clamped to TARGET +/- GRAPH_RPM_WINDOW, and Top / Bottom are flat lines at the window edges. With all five
     * ticked, the y-axis stays fixed on the target window instead of 0 to max. A line sitting flat on Top or Bottom
     * means the real RPM is outside the window (e.g. at 0 during spin-up); the Driver Hub still shows the real value.
     */
    private void graph() {
        double target = flywheel.getTargetRpm();
        double lo = target - RoboConstants.GRAPH_RPM_WINDOW;
        double hi = target + RoboConstants.GRAPH_RPM_WINDOW;
        panels.addData("Graph/Target RPM", Math.round(target));
        panels.addData("Graph/Left RPM", Math.round(Math.max(lo, Math.min(hi, flywheel.getLeftRpm()))));
        panels.addData("Graph/Right RPM", Math.round(Math.max(lo, Math.min(hi, flywheel.getRightRpm()))));
        panels.addData("Graph/Top", Math.round(hi));
        panels.addData("Graph/Bottom", Math.round(lo));
    }

    @Override

    public void stop() {
        LoopTimer.release();
        RoboConstants.FLYWHEEL_TARGET_RPM = codeTargetRpm; // undo the D-pad changes (autos use the normal target)
        drivetrain.stop();
        turret.stop();
        flywheel.stop();
        intake.setState(Intake.State.OFF);
        indexer.setState(Indexer.State.OFF);
    }
}
