package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.AutoShoot;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MatchLoader;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.utils.LoopTimer;

import java.util.ArrayList;
import java.util.List;

/**
 * Base for the Pedro Pathing 3 autos made in the Pedro Visualizer (files in Desktop/FTC BioBuzz/AutoPath).
 * 2026-11-12: rebuilt for Pedro 3 (the Pedro 2 version was removed 2026-11-09).
 *
 * Field: (0,0) = bottom-left corner, inches. Heading 0 = facing +X, counterclockwise +.
 * The paths are drawn for RED. BLUE = the same paths turned 180 deg around the field center.
 *
 * INIT: D-pad left = BLUE, D-pad right = RED (default RED). Keep the robot still during Init (Pinpoint calibrates).
 *
 * A subclass gives startPose() and buildSteps(). In buildSteps(), follow(...) drives one path
 * (it starts where the last one ended), and actions go between paths:
 *   spinUpFlywheel(s), shoot(s), intakeOn(), intakeOff(), matchLoaderDown/Middle/Up(s), waitFor(s)
 */
public abstract class JoJaPedroAuto extends OpMode {
    /** Field width used to flip RED -> BLUE. */
    private static final double FIELD_SIZE = 141.5;

    /** Where the robot ended (Pedro field), so JoJa Tele starts from it (hive aiming needs the real position). */
    public static Pose lastPose = null;

    protected abstract Pose startPose();   // RED coordinates, use pose(x, y, deg)
    protected abstract void buildSteps();

    // ===== Coordinates (always write RED numbers; these flip them for BLUE) =====

    private boolean blue = false;

    /**
     * 2026-11-13: JoJa's shooter is on the BACK. The visualizer headings are drawn as the way the SHOOTER faces,
     * so the robot's front (Pedro heading) is turned 180 deg from every drawn heading, and "tangential" paths
     * drive backward (shooter first). false = use the drawn headings as the robot's front.
     */
    public static boolean SHOOTER_ON_BACK = true;

    protected Pose pose(double x, double y, double headingDeg) {
        return blue ? new Pose(FIELD_SIZE - x, FIELD_SIZE - y, heading(headingDeg))
                    : new Pose(x, y, heading(headingDeg));
    }
    protected Pose pt(double x, double y) { return pose(x, y, 0); }
    /** Drawn heading (deg) -> robot front heading (rad): +180 for BLUE (field flip), +180 for the back shooter. */
    private double heading(double deg) {
        if (blue) deg += 180;
        if (SHOOTER_ON_BACK) deg += 180;
        return Math.toRadians(deg);
    }

    /** Turn from startDeg to endDeg along the path (the short way). */
    protected Interpolator linear(double startDeg, double endDeg) {
        return Interpolator.linear(heading(startDeg), heading(endDeg));
    }
    /** Same, but turning the LONG way around. */
    protected Interpolator linearLongWay(double startDeg, double endDeg) {
        return Interpolator.longLinear(heading(startDeg), heading(endDeg));
    }
    protected Interpolator constant(double deg) { return Interpolator.constant(heading(deg)); }
    /** The drawn front faces the way it drives (with SHOOTER_ON_BACK: the robot drives backward, shooter first). */
    protected Interpolator tangent() { return Interpolator.tangent; }

    // ===== Steps =====

    private interface Step {
        void start();
        boolean isDone();
    }

    private TelemetryManager panels;
    protected Telemetry tele;
    protected Follower follower;
    protected Flywheel flywheel;
    protected Intake intake;
    protected Indexer indexer;
    protected Stopper stopper;
    protected MatchLoader matchLoader;
    protected AutoShoot autoShoot; // same automatic shooting as JoJa Tele (opens at target RPM, closes when empty)
    private List<LynxModule> hubs;

    private final List<Step> steps = new ArrayList<>();
    private final List<String> stepNames = new ArrayList<>();
    private int stepIndex = 0;
    private boolean stepStarted = false;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private Pose pathEnd; // where the next follow() starts
    private boolean loaderUpOnNextPath = false; // set by Flower / Garden: the next path raises the match loader
    private boolean loaderUpSlowOnNextPath = false;

    // ===== Step timer (2026-11-20): how long every step took, on the Driver Hub + logcat ("[AutoTime]") =====
    private final ElapsedTime autoTimer = new ElapsedTime(); // since Play
    private final List<String> stepTimes = new ArrayList<>();
    private double totalSeconds = -1; // set when the last step finishes

    // ===== Speed-up options (2026-11-20). Defaults = how the older autos always worked; a subclass may change
    // them at the top of buildSteps(). =====
    /** Seconds to stay intaking at a Garden intake / match loader stop. */
    protected double intakeWaitS = RoboConstants.AUTO_FLOWER_WAIT_S;
    /** Auto shoot "empty" time (no new ball for this long = done). -1 = RoboConstants.AUTO_SHOOT_EMPTY_S. */
    protected double shootEmptyS = -1;
    private final ElapsedTime loaderDownTimer = new ElapsedTime(); // since the match loader was told DOWN
    /**
     * true (default) = the 2026-11-20 path end: close enough (AUTO_END_TOL_...) -> stop + brake, give up after
     * AUTO_ALIGN_MAX_S. false = the old way: done when Pedro reaches the end of the path, and Pedro keeps holding
     * the exact spot (may wobble). 1.5tips-UP uses false.
     */
    protected boolean useEndTolerance = true;

    /** The next path() raises the match loader (fast) as it starts driving (any action). */
    protected void raiseLoaderDuringNextPath() { loaderUpOnNextPath = true; }

    /** The next path() raises the match loader SLOWLY (AUTO_LOADER_UP_SLOW_S) while it drives (any action). */
    protected void raiseLoaderSlowlyDuringNextPath() { loaderUpSlowOnNextPath = true; }

    /** The next path() drives at most this fast (in/s), so the robot stays on a tight curve. Only that one path. */
    protected void slowNextPath(double inchesPerSecond) { nextPathMaxSpeed = inchesPerSecond; }
    private double nextPathMaxSpeed = 0; // 0 = full speed

    private LoopTimer loopTimer; // 5-10 ms loop, telemetry every 50 ms

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        follower = Constants.create(hardwareMap);
        flywheel = new Flywheel(hardwareMap, RoboConstants.FLYWHEEL_LEFT_MOTOR_NAME, RoboConstants.FLYWHEEL_RIGHT_MOTOR_NAME, tele);
        intake = new Intake(hardwareMap, RoboConstants.INTAKE_MOTOR_NAME, tele);
        // 2026-12-12: no flywheel, same as JoJa Tele, so the feed speed follows the flywheel dip the same way (500-1600 RPM)
        indexer = new Indexer(hardwareMap, RoboConstants.INDEXER_MOTOR_NAME, tele, null);
        stopper = new Stopper(hardwareMap, RoboConstants.STOPPER_SERVO_NAME, tele);             // starts CLOSED
        matchLoader = new MatchLoader(hardwareMap, RoboConstants.MATCH_LOADER_SERVO_NAME, tele); // starts UP
        autoShoot = new AutoShoot(flywheel, stopper, tele);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) blue = true;
        if (gamepad1.dpad_right) blue = false;
        Pose s = startPose();
        tele.addData("Alliance (D-pad L = BLUE, R = RED)", blue ? "BLUE" : "RED");
        tele.addData("Place robot at", "x %.1f  y %.1f", s.x(), s.y());
        double frontDeg = ((Math.toDegrees(s.heading()) % 360) + 360) % 360;
        tele.addData("Robot FRONT (intake) faces", "%.0f deg%s", frontDeg,
                SHOOTER_ON_BACK ? String.format("   (shooter faces %.0f deg)", (frontDeg + 180) % 360) : "");
        tele.addLine("Keep the robot still until Play.");
        panels.update(telemetry);
    }

    @Override
    public void start() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        // Paths are built here, after the alliance is picked
        Pose s = startPose();
        follower.setPose(s);
        pathEnd = s;
        loaderUpOnNextPath = false;
        nextPathMaxSpeed = 0;
        intakeWaitS = RoboConstants.AUTO_FLOWER_WAIT_S; // defaults (fresh from Panels); buildSteps() may change them
        shootEmptyS = -1;
        useEndTolerance = true;
        buildSteps();
        autoShoot.setEmptySeconds(shootEmptyS);
        if (loaderUpOnNextPath) { // the auto ENDS with a Flower / Garden: still raise the match loader
            add("match loader up", new Step() {
                public void start() { matchLoader.up(); }
                public boolean isDone() { return true; }
            });
        }
        loopTimer = new LoopTimer();
        autoTimer.reset();
    }

    @Override
    public void loop() {
        loopTimer.tick();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        follower.update();
        lastPose = follower.pose();

        if (stepIndex < steps.size()) {
            Step s = steps.get(stepIndex);
            if (!stepStarted) {
                stepTimer.reset();
                s.start();
                stepStarted = true;
            }
            if (s.isDone()) {
                String t = String.format("%.2f s  %s  (ends at %.1f s)%s", stepTimer.seconds(),
                        stepNames.get(stepIndex), autoTimer.seconds(), pathNote);
                pathNote = "";
                stepTimes.add(t);
                RobotLog.i("[AutoTime] " + t);
                stepIndex++;
                stepStarted = false;
                if (stepIndex >= steps.size()) {
                    totalSeconds = autoTimer.seconds();
                    RobotLog.i("[AutoTime] TOTAL %.1f s", totalSeconds);
                }
            }
        }

        flywheel.setShooting(stopper.isOpen());
        flywheel.periodic();
        intake.periodic();
        indexer.periodic();
        stopper.periodic();
        matchLoader.periodic();

        if (!LoopTimer.telemetryNow()) return;
        Pose p = follower.pose();
        tele.addData("Alliance", blue ? "BLUE" : "RED");
        tele.addData("Step", stepIndex < steps.size()
                ? (stepIndex + 1) + " / " + steps.size() + ": " + stepNames.get(stepIndex) : "DONE");
        tele.addData("Pose", "x %.1f  y %.1f  heading %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        tele.addData("Flywheel L / R / target RPM", "%.0f / %.0f / %.0f",
                flywheel.getLeftRpm(), flywheel.getRightRpm(), flywheel.getTargetRpm());
        tele.addData("Last shot", lastShot);
        tele.addData("Loop avg / max ms", "%.1f / %.1f", loopTimer.getAverageMs(), loopTimer.getMaxMs());
        // Step timer: running = the last 5 steps; finished = every step + the total (stays on screen until Stop)
        tele.addData("AUTO TIME", totalSeconds >= 0 ? String.format("TOTAL %.1f s  %s", totalSeconds,
                totalSeconds <= 30.0 ? "(fits in 30 s)" : "(OVER 30 s!)") : String.format("%.1f s", autoTimer.seconds()));
        int from = totalSeconds >= 0 ? 0 : Math.max(0, stepTimes.size() - 5);
        for (int i = from; i < stepTimes.size(); i++) tele.addLine((i + 1) + ". " + stepTimes.get(i));
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        LoopTimer.release();
        follower.stop();
        flywheel.stop();
        intake.setState(Intake.State.OFF);
        indexer.setState(Indexer.State.OFF);
    }

    private void add(String name, Step step) {
        stepNames.add(name);
        steps.add(step);
    }

    // ===== Step helpers =====

    /** What to do AFTER a path (the path's name in the Pedro Visualizer). */
    protected enum Then {
        SHOOT,    // "Shoot..."   flywheel spins up DURING the path, then auto shoot at the end (like JoJa Tele)
        SHOOT_KEEP_SPINNING, // same as SHOOT, but the flywheel KEEPS spinning after (next shoot is soon: no spin-up wait)
        APPROACH_LOADER, // drive; the match loader starts going DOWN AUTO_LOADER_MOVE_S before the end, so it is
                         //               already down on arrival (the next LOADER_DOWN then doesn't stop to wait)
        FLOWER,   // "Flower" (1.5tips-UP): drive to the end, THEN match loader DOWN + intake + indexer for
                  //               AUTO_FLOWER_WAIT_S (3 s), then off. The next path raises the match loader UP as it drives.
        COLLECT,  // "Garden": intake runs DURING the path, match loader DOWN AUTO_FLOWER_EARLY_S before the end,
                  //               stay AUTO_COLLECT_DWELL_S, then the next path raises the match loader UP as it
                  //               drives away (intake stays on, stopper closed, until the next shoot)
        INTAKE,   // drive with intake + indexer on (stopper closed), no stop, no match loader
        INTAKE_AFTER, // drive with intake + indexer on (no match loader), stay up to AUTO_FLOWER_WAIT_S (ends early when full), then off
        INTAKE_STAY, // "Intake Garden": intake + indexer on WHILE driving in (no match loader), then stay there
                     //               AUTO_FLOWER_WAIT_S (3 s) still intaking, then off
        LOADER_DOWN, // "Matchloader-down": match loader DOWN BEFORE the path (waits AUTO_LOADER_MOVE_S for the
                     //               servo), drive, then stay there AUTO_FLOWER_WAIT_S (4 s) with intake + indexer on
        LOADER_UP,   // "Matchloader-up": drive, then match loader UP after the path
        LOADER_UP_SLOW, // match loader goes UP slowly (AUTO_LOADER_UP_SLOW_S) WHILE driving the path
        PARK,     // "Park": everything off, stay there
        NOTHING   // no name: just drive
    }

    /** Drive one path, then do {@code then}. points = control points (if any), then the END point. */
    protected void path(String name, Then then, Interpolator heading, Pose... points) {
        switch (then) {
            // 2026-11-20: stopper CLOSED while driving to the shoot spot (no ball leaks out early); auto shoot opens it there
            case SHOOT:
                follow(name, new Runnable() { public void run() { stopper.close(); flywheel.spinUp(); } }, null, heading, points);
                shootNow();
                break;
            case SHOOT_KEEP_SPINNING:
                follow(name, new Runnable() { public void run() { stopper.close(); flywheel.spinUp(); } }, null, heading, points);
                shootNow(true);
                break;
            case APPROACH_LOADER:
                follow(name, null, new Runnable() { public void run() { lowerLoader(); } },
                        RoboConstants.AUTO_LOADER_MOVE_S, heading, points);
                break;
            case FLOWER:
                // 2026-11-14: drive to the end, THEN match loader down + intake + indexer 3 s (then off).
                // The next path raises the match loader while it drives.
                follow(name, null, null, heading, points);
                loaderDownStep();
                intakeForStep(intakeWaitS);
                loaderUpOnNextPath = true;
                break;
            case COLLECT:
                follow(name, new Runnable() { public void run() { collectOn(); } },
                        new Runnable() { public void run() { lowerLoader(); } }, heading, points);
                waitFor(RoboConstants.AUTO_COLLECT_DWELL_S);
                loaderUpOnNextPath = true; // match loader goes back up while driving the next path
                break;
            case INTAKE:
                follow(name, new Runnable() { public void run() { collectOn(); } }, null, heading, points);
                break;
            case INTAKE_AFTER:
                // 2026-12-12: intake + indexer already on while driving in, so balls start coming in on the way
                follow(name, new Runnable() { public void run() { collectOn(); } }, null, heading, points);
                intakeForStep(intakeWaitS);
                break;
            case INTAKE_STAY:
                follow(name, new Runnable() { public void run() { collectOn(); } }, null, heading, points);
                intakeForStep(intakeWaitS);
                break;
            case LOADER_DOWN:
                // 1) match loader down (wait for the servo)  2) drive  3) intake + indexer for 3 s there, then off
                loaderDownStep();
                // 2026-11-14: DOWN again as the path starts, so it's surely down the whole way in
                follow(name, new Runnable() { public void run() { matchLoader.down(); } }, null, heading, points);
                intakeForStep(intakeWaitS);
                break;
            case LOADER_UP:
                follow(name, null, null, heading, points);
                add("match loader up", new Step() {
                    public void start() { matchLoader.up(); }
                    public boolean isDone() { return true; }
                });
                break;
            case LOADER_UP_SLOW:
                follow(name, new Runnable() { public void run() { matchLoader.upSlowly(RoboConstants.AUTO_LOADER_UP_SLOW_S); } },
                        null, heading, points);
                break;
            case PARK:
                follow(name, new Runnable() { public void run() { allOff(); } }, null, heading, points);
                break;
            default:
                follow(name, null, null, heading, points);
                break;
        }
    }

    /**
     * Same as Then.SHOOT (stopper closed + flywheel spins up while driving), but WAITS {@code waitS}
     * at the end of the path before shooting.
     */
    protected void pathWaitThenShoot(String name, double waitS, Interpolator heading, Pose... points) {
        follow(name, new Runnable() { public void run() { stopper.close(); flywheel.spinUp(); } }, null, heading, points);
        waitFor(waitS);
        shootNow();
    }

    /** Drive one path (no action). */
    protected void follow(Interpolator heading, Pose... points) { follow(null, null, null, heading, points); }

    /**
     * Drive one path from where the last path ended. points = control points (if any), then the END point.
     * onStart runs when the path starts (e.g. spin up the flywheel while driving). onNearEnd runs once, about
     * AUTO_FLOWER_EARLY_S before the robot reaches the end (from its speed and the distance left; at the latest
     * when the path ends). Waits until the robot reaches the end, then keeps holding that point.
     */
    private void follow(String name, final Runnable onStart, final Runnable onNearEnd, Interpolator heading,
                        Pose... points) {
        follow(name, onStart, onNearEnd, RoboConstants.AUTO_FLOWER_EARLY_S, heading, points);
    }

    /** Same, but onNearEnd runs {@code earlySeconds} before the end. */
    private void follow(String name, final Runnable onStart, final Runnable onNearEnd, final double earlySeconds,
                        Interpolator heading, Pose... points) {
        Pose[] all = new Pose[points.length + 1];
        all[0] = pathEnd;
        System.arraycopy(points, 0, all, 1, points.length);
        Path p = all.length == 2 ? Paths.line(all[0], all[1]) : Paths.curve(all);
        // tangential + shooter on the back = drive backward (back / shooter faces the way it drives)
        Path turned = (heading == Interpolator.tangent && SHOOTER_ON_BACK) ? p.reverseTangent() : p.heading(heading);
        final Path path = nextPathMaxSpeed > 0
                ? turned.with(Constants.foresightConfig.maxVelocityConstraint.at(nextPathMaxSpeed)) : turned;
        nextPathMaxSpeed = 0;
        pathEnd = points[points.length - 1];
        final int number = countPaths() + 1;
        final boolean loaderUp = loaderUpOnNextPath; // the path before was a Flower / Garden
        loaderUpOnNextPath = false;
        final boolean loaderUpSlow = loaderUpSlowOnNextPath; // see raiseLoaderSlowlyDuringNextPath()
        loaderUpSlowOnNextPath = false;
        final Pose endPose = path.endPose();
        add("path " + number + (name != null && !name.isEmpty() ? " (" + name + ")" : ""), new Step() {
            boolean nearEndDone = false;
            boolean reachedEnd = false;
            final ElapsedTime alignTimer = new ElapsedTime(); // since it reached the end of the curve
            final ElapsedTime stuckTimer = new ElapsedTime(); // since it last moved 0.5 in
            Pose anchor;
            public void start() {
                nearEndDone = false;
                reachedEnd = false;
                stuckTimer.reset();
                anchor = follower.pose();
                if (loaderUp) matchLoader.up(); // raised while this path drives away from the Flower / Garden
                if (loaderUpSlow) matchLoader.upSlowly(RoboConstants.AUTO_LOADER_UP_SLOW_S);
                if (onStart != null) onStart.run();
                follower.follow(path); // Pedro holds the end point after (holdEnd)
            }
            public boolean isDone() {
                // 2026-11-20: done = close enough (AUTO_END_TOL_IN / _DEG), not the exact spot; then STOP (brake)
                // so it doesn't wobble. Can't line up within AUTO_ALIGN_MAX_S, or stuck that long = go on anyway.
                Pose p = follower.pose();
                if (!reachedEnd && (follower.atParametricEnd() || !follower.isBusy())) {
                    reachedEnd = true;
                    alignTimer.reset();
                }
                if (Math.hypot(p.x() - anchor.x(), p.y() - anchor.y()) > 0.5) {
                    anchor = p;
                    stuckTimer.reset();
                }
                double distErr = Math.hypot(endPose.x() - p.x(), endPose.y() - p.y());
                double headErr = Math.toDegrees(Math.abs(Math.atan2(Math.sin(endPose.heading() - p.heading()),
                        Math.cos(endPose.heading() - p.heading()))));
                boolean close = distErr <= RoboConstants.AUTO_END_TOL_IN && headErr <= RoboConstants.AUTO_END_TOL_DEG;
                boolean gaveUp = (reachedEnd && alignTimer.seconds() >= RoboConstants.AUTO_ALIGN_MAX_S)
                        || stuckTimer.seconds() >= RoboConstants.AUTO_ALIGN_MAX_S;
                boolean done = (reachedEnd && close) || gaveUp;
                if (!useEndTolerance) {
                    done = reachedEnd; // old way: end of the path reached, Pedro keeps holding the exact spot
                } else if (done) {
                    stopAndBrake();
                    if (!close) pathNote = String.format(" GAVE UP lining up (%.1f in, %.0f deg off)", distErr, headErr);
                }
                if (onNearEnd != null && !nearEndDone) {
                    // time left = distance left / speed (speed floored so a slow robot still triggers near the end)
                    double speed = Math.max(Math.abs(follower.tangentialVelocity()), 5.0); // in/s
                    double secondsLeft = follower.remainingDistance() / speed;
                    if (done || (stepTimer.seconds() > 0.1 && secondsLeft <= earlySeconds)) {
                        onNearEnd.run();
                        nearEndDone = true;
                    }
                }
                return done;
            }
        });
    }

    /**
     * Match loader down, then wait until it has been down AUTO_LOADER_MOVE_S, so the servo is all the way down before
     * the next step. 2026-11-20: if it was already lowered while driving in (APPROACH_LOADER), it only waits the
     * part of AUTO_LOADER_MOVE_S that's left (usually nothing).
     */
    private void loaderDownStep() {
        add("match loader down", new Step() {
            public void start() { if (matchLoader.getState() != MatchLoader.State.DOWN) lowerLoader(); }
            public boolean isDone() { return loaderDownTimer.seconds() >= RoboConstants.AUTO_LOADER_MOVE_S; }
        });
    }

    /**
     * Path done: stop driving and BRAKE, so the robot sits still (no wobbling back and forth for the exact spot)
     * while it shoots / intakes. Brake is set THROUGH Pedro (its Mecanum remembers the setting, see JoJa Tele).
     */
    private void stopAndBrake() {
        follower.stop();
        ((Mecanum) follower.drivetrain).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }
    private String pathNote = ""; // added to the step timer line, e.g. " GAVE UP lining up"

    /** Match loader DOWN + start its "how long has it been down" timer (for loaderDownStep). */
    private void lowerLoader() {
        if (matchLoader.getState() != MatchLoader.State.DOWN) loaderDownTimer.reset();
        matchLoader.down();
    }

    /** Stay here with intake + indexer on (stopper closed) for {@code seconds}, then turn them off. */
    private void intakeForStep(final double seconds) {
        add(String.format("intake %.1f s", seconds), new Step() {
            public void start() { collectOn(); }
            public boolean isDone() {
                // 2026-12-12: done early once the indexer is full (balls stacked against the stopper)
                boolean full = RoboConstants.AUTO_INTAKE_STOP_WHEN_FULL && indexer.isJammed()
                        && stepTimer.seconds() >= RoboConstants.AUTO_INTAKE_MIN_S;
                if (!full && stepTimer.seconds() < seconds) return false;
                if (full) pathNote = " (full)";
                intake.setState(Intake.State.OFF);
                indexer.setState(Indexer.State.OFF);
                return true;
            }
        });
    }

    private void collectOn() {
        stopper.close();
        intake.setState(Intake.State.INTAKING);
        indexer.setState(Indexer.State.INTAKING);
    }

    private void allOff() {
        flywheel.stop();
        stopper.close();
        intake.setState(Intake.State.OFF);
        indexer.setState(Indexer.State.OFF);
    }

    /**
     * Shoot like JoJa Tele with RT held: flywheel to target, the stopper opens once both sides are at target RPM
     * (AUTO_SHOOT_READY_...), indexer + intake feed (proportional feed), and the stopper closes once no more balls
     * come through (AUTO_SHOOT_EMPTY_S). Then everything off. Never longer than AUTO_SHOOT_STEP_MAX_S.
     */
    protected void shootNow() { shootNow(false); }

    /** keepSpinning = the flywheel stays on after this shot (everything else off), so the next shoot needn't spin up. */
    protected void shootNow(final boolean keepSpinning) {
        add(keepSpinning ? "shoot (flywheel stays on)" : "shoot", new Step() {
            public void start() {
                flywheel.spinUp();
                autoShoot.update(false, true); // fresh start (IDLE)
            }
            public boolean isDone() {
                autoShoot.update(true, true);
                if (stopper.isFullyOpen()) {
                    // feeding, same rule as JoJa Tele: only once the flywheel has reached speed. Safety for auto: if the
                    // stopper was opened by the time limit (never at speed), feed anyway so the auto can't get stuck.
                    indexer.setState(flywheel.hasReachedSpeed() || autoShoot.openedEarly()
                            ? Indexer.State.FEEDING : Indexer.State.OFF);
                    intake.setState(Intake.State.SHOOTING);
                } else {
                    // 2026-12-12, same as JoJa Tele: feeders OFF until the stopper is all the way open. Pushing balls
                    // against it loads the servo, and takes battery from the flywheel.
                    indexer.setState(Indexer.State.OFF);
                    intake.setState(Intake.State.OFF);
                }
                indexer.setFeedScale(flywheel.getFeedScale());
                intake.setShootScale(flywheel.getFeedScale());

                boolean done = autoShoot.getPhase() == AutoShoot.Phase.DONE;
                boolean timeout = stepTimer.seconds() >= RoboConstants.AUTO_SHOOT_STEP_MAX_S;
                if (!done && !timeout) return false;
                lastShot = done ? autoShoot.getBalls() + " balls, " + autoShoot.getLastReason()
                        : "TIMEOUT (never reached target RPM?)";
                autoShoot.update(false, true);
                allOff();
                // 2026-12-12: another shoot later = stay at speed, so it doesn't start from 0 RPM there
                if (keepSpinning || (RoboConstants.AUTO_FLYWHEEL_STAYS_ON && shootComesLater())) flywheel.spinUp();
                return true;
            }
        });
    }
    private String lastShot = "-";

    /** true = there is another shoot step after the one running now. */
    private boolean shootComesLater() {
        for (int i = stepIndex + 1; i < stepNames.size(); i++) if (stepNames.get(i).startsWith("shoot")) return true;
        return false;
    }

    private int countPaths() {
        int n = 0;
        for (String s : stepNames) if (s.startsWith("path")) n++;
        return n;
    }

    protected void waitFor(final double seconds) {
        add(String.format("wait %.1f s", seconds), new Step() {
            public void start() { }
            public boolean isDone() {
                // get the flywheel up to speed before the wait ends, so the next shoot doesn't wait for it
                if (RoboConstants.AUTO_FLYWHEEL_STAYS_ON && shootComesLater()
                        && stepTimer.seconds() >= seconds - RoboConstants.AUTO_PRESPIN_S) flywheel.spinUp();
                return stepTimer.seconds() >= seconds;
            }
        });
    }

    /** Flywheel on (RoboConstants.FLYWHEEL_TARGET_RPM), wait {@code seconds}. Keeps spinning until shoot() ends. */
    protected void spinUpFlywheel(final double seconds) {
        add("spin up flywheel", new Step() {
            public void start() { flywheel.spinUp(); }
            public boolean isDone() { return stepTimer.seconds() >= seconds; }
        });
    }

    /**
     * Stopper open + intake + indexer feed for {@code seconds} (same proportional feed as JoJa Tele);
     * then flywheel off, stopper closed, feed off. Spins the flywheel up first if it isn't yet.
     */
    protected void shoot(final double seconds) {
        add(String.format("shoot %.1f s", seconds), new Step() {
            public void start() {
                flywheel.spinUp();
                stopper.open();
                intake.setState(Intake.State.SHOOTING); // INTAKE_SHOOT_POWER while shooting
            }
            public boolean isDone() {
                indexer.setState(flywheel.hasReachedSpeed() ? Indexer.State.FEEDING : Indexer.State.OFF);
                indexer.setFeedScale(flywheel.getFeedScale());
                intake.setShootScale(flywheel.getFeedScale());
                if (stepTimer.seconds() < seconds) return false;
                flywheel.stop();
                stopper.close();
                intake.setState(Intake.State.OFF);
                indexer.setState(Indexer.State.OFF);
                return true;
            }
        });
    }

    /** Intake + indexer on (collect speed), stopper closed so balls stay in. Instant (keeps running while driving). */
    protected void intakeOn() {
        add("intake on", new Step() {
            public void start() {
                stopper.close();
                intake.setState(Intake.State.INTAKING);
                indexer.setState(Indexer.State.INTAKING);
            }
            public boolean isDone() { return true; }
        });
    }

    protected void intakeOff() {
        add("intake off", new Step() {
            public void start() {
                intake.setState(Intake.State.OFF);
                indexer.setState(Indexer.State.OFF);
            }
            public boolean isDone() { return true; }
        });
    }

    protected void matchLoaderDown(final double seconds) {
        add("match loader down", new Step() {
            public void start() { matchLoader.down(); }
            public boolean isDone() { return stepTimer.seconds() >= seconds; }
        });
    }

    protected void matchLoaderMiddle(final double seconds) {
        add("match loader middle", new Step() {
            public void start() { matchLoader.middle(); }
            public boolean isDone() { return stepTimer.seconds() >= seconds; }
        });
    }

    protected void matchLoaderUp(final double seconds) {
        add("match loader up", new Step() {
            public void start() { matchLoader.up(); }
            public boolean isDone() { return stepTimer.seconds() >= seconds; }
        });
    }
}
