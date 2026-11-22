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
import org.firstinspires.ftc.teamcode.utils.Battery;
import org.firstinspires.ftc.teamcode.utils.CurrentMonitor;
import org.firstinspires.ftc.teamcode.utils.LoopTimer;

/**
 * JoJa Tele-A: driver TeleOp. MANUAL shooting (2026-11-18, like before auto shoot): RT spins the flywheel, R1 opens /
 * closes the stopper, and the indexer + intake feed once the stopper has FINISHED opening (STOPPER_OPEN_TIME_S).
 * A or B (= M1 / M2 back paddles) aims at target 1 or 2, picked by the robot's x. Y = set (0,0).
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
    private Flywheel flywheel;
    private MatchLoader matchLoader;
    // Pedro (Pinpoint) position on the Pedro field. In TeleOp it only reads the position (never drives the motors).
    private Follower follower;
    private boolean aiming = false;   // A / B: turn so the shooter points at target 1 / 2 (AIM_TARGETn_X/Y)
    private double aimErrDeg = 0.0, aimDist = 0.0, aimThetaDeg = 0.0;
    private int aimTarget = 1; // which target A / B is aiming at (by robot x)
    private double aimLastHeading = 0.0;
    private boolean aimJustStarted = true;
    private final ElapsedTime aimTimer = new ElapsedTime();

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
        indexer = new Indexer(hardwareMap, RoboConstants.INDEXER_MOTOR_NAME, tele);
        stopper = new Stopper(hardwareMap, RoboConstants.STOPPER_SERVO_NAME, tele);
        flywheel = new Flywheel(hardwareMap, RoboConstants.FLYWHEEL_LEFT_MOTOR_NAME, RoboConstants.FLYWHEEL_RIGHT_MOTOR_NAME, tele);
        matchLoader = new MatchLoader(hardwareMap, RoboConstants.MATCH_LOADER_SERVO_NAME, tele);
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

        // ===== A / B (M1 / M2 paddles send A / B): auto heading while HELD (2026-11-22, was a toggle). You keep
        // driving with the left stick; the robot turns itself so the shooter points at the target (picked by robot
        // x, see aimTurn). Let go = off. Moving the right stick while holding = you turn instead. =====
        boolean aimHeld = driverOp.getButton(GamepadKeys.Button.A) || driverOp.getButton(GamepadKeys.Button.B);
        boolean aimNow = aimHeld && Math.abs(turn) <= RoboConstants.AIM_CANCEL_STICK;
        if (aimNow && !aiming) {
            aimJustStarted = true; // fresh turn-speed measurement
            aimTimer.reset();
        }
        aiming = aimNow;
        pickTarget(follower.pose()); // target 1 or 2 + distance to it (for the aim AND the target RPM)
        if (aiming) turn = aimTurn();
        drivetrain.drive(fwd, strafe, turn);

        // ===== Match loader toggle =====
        if (driverOp.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) { // L1: match loader up/down
            matchLoader.toggle();
        }
        // 2026-11-09: the match loader MIDDLE position has no button (MatchLoader.middle() etc. still exist).

        // ===== Odometry: Y = this spot is (0,0) (2026-11-20: was A) =====
        if (driverOp.wasJustPressed(GamepadKeys.Button.Y)) follower.setPose(aPose()); // x, y AND heading (RoboConstants A_...)

        // Outtake (reverse intake + indexer): hold X (2026-11-11: was B; B now does nothing)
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
        double baseRpm = RoboConstants.RPM_BY_DISTANCE ? rpmForDistance(aimDist) : codeTargetRpm;
        RoboConstants.FLYWHEEL_TARGET_RPM = Math.max(0.0, Math.min(6000.0, baseRpm + rpmOffset));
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
        amps.update();

        if (!LoopTimer.telemetryNow()) return; // telemetry is slow: only every TELEMETRY_PERIOD_MS
        tele.addData("Battery", Battery.isLow() ? "%.2f V  LOW: swap battery soon" : "%.2f V", Battery.volts());
        tele.addData("Flywheel (RT)", spinHeld ? "ON (held)" : flywheelOn
                ? String.format("ON (stops in %.1f s)", FLYWHEEL_RUN_ON_SECONDS - sinceSpinReleased.seconds()) : "OFF");
        tele.addData("Target RPM (D-pad up/down)", "%.0f  (%s %+.0f)", RoboConstants.FLYWHEEL_TARGET_RPM,
                RoboConstants.RPM_BY_DISTANCE ? "by distance" : "fixed", rpmOffset);
        tele.addData("Distance to target", "%.1f in  (target %d)", aimDist, aimTarget);
        tele.addData("Stopper (R1)", !stopper.isOpen() ? "CLOSED" : stopper.isFullyOpen() ? "OPEN" : "OPENING");
        Pose pose = follower.pose();
        tele.addData("Aim (A / B)", !aiming ? "OFF"
                : String.format("target %d  %s  (error %.1f deg, %.0f in away)", aimTarget,
                        Math.abs(aimErrDeg) <= RoboConstants.AIM_TOLERANCE_DEG ? "AIMED" : "turning", aimErrDeg, aimDist));
        if (aiming) {
            tele.addData("Aim/theta = atan2(dy, dx) deg", "%.1f", aimThetaDeg);
            tele.addData("Aim/robot heading deg", "%.1f", Math.toDegrees(pose.heading()));
        }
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
     * = target 1, x < AIM_TARGET2_ZONE_X = target 2, in between = keep the last one (A / B just pressed = the nearer one).
     */
    private void pickTarget(Pose p) {
        double d1 = Math.hypot(RoboConstants.AIM_TARGET1_X - p.x(), RoboConstants.AIM_TARGET1_Y - p.y());
        double d2 = Math.hypot(RoboConstants.AIM_TARGET2_X - p.x(), RoboConstants.AIM_TARGET2_Y - p.y());
        if (p.x() > RoboConstants.AIM_TARGET1_ZONE_X) aimTarget = 1;
        else if (p.x() < RoboConstants.AIM_TARGET2_ZONE_X) aimTarget = 2;
        else if (aimJustStarted) aimTarget = d1 <= d2 ? 1 : 2;
        aimDist = aimTarget == 1 ? d1 : d2;
    }

    /** Target RPM for this distance: straight line between the 4 RoboConstants RPM_DIST points, flat past the ends. */
    private static double rpmForDistance(double d) {
        double[] dist = {RoboConstants.RPM_DIST1_IN, RoboConstants.RPM_DIST2_IN, RoboConstants.RPM_DIST3_IN, RoboConstants.RPM_DIST4_IN};
        double[] rpm  = {RoboConstants.RPM_AT_DIST1, RoboConstants.RPM_AT_DIST2, RoboConstants.RPM_AT_DIST3, RoboConstants.RPM_AT_DIST4};
        if (d <= dist[0]) return rpm[0];
        for (int i = 1; i < dist.length; i++) {
            if (d <= dist[i]) {
                double span = dist[i] - dist[i - 1];
                double t = span > 0 ? (d - dist[i - 1]) / span : 1.0;
                return rpm[i - 1] + t * (rpm[i] - rpm[i - 1]);
            }
        }
        return rpm[dist.length - 1];
    }

    /** The A button pose: RoboConstants A_X, A_Y, A_HEADING_DEG. */
    private static Pose aPose() {
        return new Pose(RoboConstants.A_X, RoboConstants.A_Y, Math.toRadians(RoboConstants.A_HEADING_DEG));
    }

    /**
     * A / B aim: turn power that points the SHOOTER at target aimTarget (RoboConstants AIM_TARGETn_X/Y, same map as Odometry/X,Y).
     * theta = atan2(target y - robot y, target x - robot x). The shooter is on the back (AIM_SHOOTER_ON_BACK), so the
     * robot's FRONT faces theta + 180. PD turn: AIM_KP * error - AIM_KD * turn rate, at most AIM_MAX_TURN, at least
     * AIM_MIN_TURN (so it doesn't stall just short), 0 once within AIM_TOLERANCE_DEG.
     */
    private double aimTurn() {
        Pose p = follower.pose();
        double tx = aimTarget == 1 ? RoboConstants.AIM_TARGET1_X : RoboConstants.AIM_TARGET2_X; // from pickTarget()
        double ty = aimTarget == 1 ? RoboConstants.AIM_TARGET1_Y : RoboConstants.AIM_TARGET2_Y;

        // theta = inverse tangent(target y - robot y, target x - robot x): direction robot -> target
        aimThetaDeg = Math.toDegrees(Math.atan2(ty - p.y(), tx - p.x()));
        // Shooter on the back: the robot's FRONT must face the opposite way (theta + 180)
        double want = Math.toRadians(aimThetaDeg) + (RoboConstants.AIM_SHOOTER_ON_BACK ? Math.PI : 0.0);
        double err = want - p.heading();
        err = Math.atan2(Math.sin(err), Math.cos(err)); // -180..180: always the short way (+ = turn left / CCW)
        aimErrDeg = Math.toDegrees(err);

        // How fast the robot is turning right now (rad/s, + = CCW), for the brake (D) term
        double dt = Math.max(0.002, aimTimer.seconds());
        aimTimer.reset();
        double dh = p.heading() - aimLastHeading;
        dh = Math.atan2(Math.sin(dh), Math.cos(dh));
        double rate = aimJustStarted ? 0.0 : dh / dt;
        aimLastHeading = p.heading();
        aimJustStarted = false;

        if (Math.abs(aimErrDeg) <= RoboConstants.AIM_TOLERANCE_DEG) return 0.0;
        // PD: push toward the target, brake by how fast it's already turning (stops overshoot / wobble)
        double ccw = RoboConstants.AIM_KP * err - RoboConstants.AIM_KD * rate;
        double mag = Math.min(RoboConstants.AIM_MAX_TURN, Math.abs(ccw));
        if (Math.signum(ccw) == Math.signum(err)) mag = Math.max(RoboConstants.AIM_MIN_TURN, mag); // overcome friction
        return -Math.signum(ccw) * mag; // Drivetrain turn + = clockwise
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
        flywheel.stop();
        intake.setState(Intake.State.OFF);
        indexer.setState(Indexer.State.OFF);
    }
}
