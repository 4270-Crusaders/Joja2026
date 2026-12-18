package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.utils.Battery;
import org.firstinspires.ftc.teamcode.utils.SysIdFit;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.List;

import io.github.davidsigreat.volta.VoltageMotor;
import io.github.davidsigreat.volta.configs.NeutralMode;
import io.github.davidsigreat.volta.configs.VoltageMotorConfig;
import io.github.davidsigreat.volta.controls.NeutralOut;
import io.github.davidsigreat.volta.controls.VoltageOut;

/**
 * WPILib-style system identification, run through Volta (2026-12-12). See utils/SysIdFit for the math.
 *
 * The 4 WPILib tests, each a "segment" of data:
 *   quasistatic forward   volts ramp up slowly (RAMP_V_PER_S), so acceleration is ~0: gives kS and kV
 *   dynamic forward       a sudden STEP_V step, big acceleration: gives kA
 *   quasistatic / dynamic reverse   the same backwards (indexer only: the flywheel must never spin backwards)
 * 2026-12-13, more data for better numbers: every test is run REPEATS times, the dynamic test is done at 3 step
 * sizes (LOW / normal / HIGH volts), and each step is followed by a STEP-DOWN to STEP_DOWN_FRACTION of its volts, so
 * the motor also slows down while still spinning forward (that separates kA from kS much better). Speed and
 * acceleration come from a local fit through every sample (SysIdFit), not 2 points. Each run is also fitted on its
 * own, and the spread between runs is shown, so you can see how repeatable the numbers are.
 * Then ONE least squares fit of all of it:  V = kS * sign(v) + kV * v + kA * a   (volts, RPM, RPM/s)
 * and the velocity kP from an LQR on that model, like WPILib's Feedback Analysis.
 *
 * Volts are sent with Volta's VoltageOut (battery compensated), and the volts recorded are what the motor really
 * got (power x battery). Every sample is also saved to /sdcard/FIRST/sysid/ as a CSV.
 *
 * Driver Hub: D-pad up / down = Flywheel (both sides, each fitted on its own) or Indexer, A = start, B = abort.
 * After: Y = apply kS / kV / kA live (until restart), X = also apply the LQR kP. To keep them, copy them into
 * RoboConstants: the FLYWHEEL_LEFT/RIGHT_VOLTA_k and INDEXER_VOLTA_k constants (volts, shown with their names).
 *
 * Settings below are live in Panels. Put the robot somewhere safe and use a charged battery.
 */
@Configurable
@TeleOp(name = "JoJa Volta SysId (WPILib)", group = "Test")
public class JoJaVoltaSysId extends LinearOpMode {
    // ===== Test settings (WPILib's defaults are 1 V/s ramp, 7 V step) =====
    public static int REPEATS = 2;                      // whole test set this many times (more data, and a spread check)
    public static double RAMP_V_PER_S = 1.0;
    public static double FLYWHEEL_RAMP_MAX_V = 10.0;   // quasistatic stops here
    public static double FLYWHEEL_STEP_LOW_V = 4.0;    // dynamic steps: LOW, normal, HIGH (0 = skip that one)
    public static double FLYWHEEL_STEP_V = 7.0;
    public static double FLYWHEEL_STEP_HIGH_V = 10.0;
    public static double FLYWHEEL_STEP_S = 3.0;
    public static double INDEXER_RAMP_MAX_V = 8.0;
    public static double INDEXER_STEP_LOW_V = 3.0;
    public static double INDEXER_STEP_V = 6.0;
    public static double INDEXER_STEP_HIGH_V = 8.0;
    public static double INDEXER_STEP_S = 2.0;
    public static double STEP_DOWN_FRACTION = 0.4;     // after each step: drop to this x the step volts (0 = no step-down)
    public static double STEP_DOWN_S = 2.0;
    public static double COAST_S = 3.0;                 // spin down between tests
    // ===== Fit =====
    public static double FLYWHEEL_MOTION_THRESHOLD_RPM = 100; // WPILib's "Velocity Threshold"
    public static double INDEXER_MOTION_THRESHOLD_RPM = 50;
    public static double ACCEL_WINDOW_S = 0.10;  // acceleration = speed change over +/- this (longer = less noise)
    public static double MEASUREMENT_DELAY_S = 0.0225; // how late the hub's speed is (pairs speed with earlier volts)
    // ===== LQR feedback (how far off the speed may be, using how many volts of feedback) =====
    public static double FLYWHEEL_MAX_ERROR_RPM = 50;
    public static double INDEXER_MAX_ERROR_RPM = 100;
    public static double MAX_FEEDBACK_V = 7.0;

    private enum Mechanism { FLYWHEEL, INDEXER }

    private static class Side {
        String name;
        DcMotorEx motor;
        VoltageMotor volta;
        boolean absSpeed;      // indexer: the encoder's sign is ignored (like Indexer.java)
        double rpmPerTps;      // ticks/s -> RPM
        final SysIdFit data = new SysIdFit();
        SysIdFit.Result fit;
        double kP;             // LQR, volts per RPM
        final double[] spreadPct = new double[3]; // kS kV kA: biggest minus smallest run, % (NaN = 1 run)
        int runsOk;
        double rpm;
    }

    private static class Abort extends RuntimeException { }

    private TelemetryManager panels;
    private Telemetry tele;
    private List<LynxModule> hubs;
    private final VoltageOut volts = new VoltageOut(0);
    private final NeutralOut neutral = new NeutralOut();
    private final ElapsedTime teleTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private int segment = 0;
    private double loopSum = 0;
    private int loops = 0;

    @Override
    public void runOpMode() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        Battery.init(hardwareMap);
        Battery.shared().readIntervalSeconds = 0.02; // fresh battery readings: the recorded volts depend on them

        Mechanism mech = Mechanism.FLYWHEEL;
        boolean upWas = false, downWas = false;
        while (!isStopRequested() && !(opModeIsActive() && gamepad1.a)) {
            if (gamepad1.dpad_up && !upWas) mech = Mechanism.FLYWHEEL;
            if (gamepad1.dpad_down && !downWas) mech = Mechanism.INDEXER;
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;
            tele.addLine("JoJa Volta SysId (WPILib method)");
            tele.addData("Mechanism (D-pad up / down)", mech == Mechanism.FLYWHEEL ? "FLYWHEEL (both sides)" : "INDEXER");
            tele.addData("Battery", "%.2f V", Battery.volts());
            tele.addData("Test takes about", "%.0f s", estimateSeconds(mech));
            tele.addLine(opModeIsActive() ? "A = start, B = abort" : "Press Play, then A to start.");
            panels.update(telemetry);
            sleep(20);
        }
        if (isStopRequested()) return;

        Side[] sides = mech == Mechanism.FLYWHEEL
                ? new Side[]{side("LEFT", RoboConstants.FLYWHEEL_LEFT_MOTOR_NAME, RoboConstants.FLYWHEEL_LEFT_DIRECTION, false,
                        60.0 / (RoboConstants.FLYWHEEL_TPR * RoboConstants.FLYWHEEL_GEAR_RATIO), NeutralMode.COAST),
                        side("RIGHT", RoboConstants.FLYWHEEL_RIGHT_MOTOR_NAME, RoboConstants.FLYWHEEL_RIGHT_DIRECTION, false,
                        60.0 / (RoboConstants.FLYWHEEL_TPR * RoboConstants.FLYWHEEL_GEAR_RATIO), NeutralMode.COAST)}
                : new Side[]{side("INDEXER", RoboConstants.INDEXER_MOTOR_NAME, RoboConstants.INDEXER_DIRECTION, true,
                        60.0 / (RoboConstants.INDEXER_TPR * RoboConstants.INDEXER_GEAR_RATIO), NeutralMode.COAST)};

        boolean fly = mech == Mechanism.FLYWHEEL;
        double rampMax = fly ? FLYWHEEL_RAMP_MAX_V : INDEXER_RAMP_MAX_V;
        double stepS = fly ? FLYWHEEL_STEP_S : INDEXER_STEP_S;
        double[] steps = fly ? new double[]{FLYWHEEL_STEP_LOW_V, FLYWHEEL_STEP_V, FLYWHEEL_STEP_HIGH_V}
                : new double[]{INDEXER_STEP_LOW_V, INDEXER_STEP_V, INDEXER_STEP_HIGH_V};
        int[] dirs = fly ? new int[]{+1} : new int[]{+1, -1}; // the flywheel must never spin backwards
        int repeats = Math.max(1, REPEATS);
        int[] runFirstSeg = new int[repeats + 1];
        try {
            for (int run = 0; run < repeats; run++) {
                runFirstSeg[run] = segment + 1;
                String rl = "run " + (run + 1) + "/" + repeats + ": ";
                for (int dir : dirs) {
                    String d = dir > 0 ? "forward" : "reverse";
                    quasistatic(sides, ++segment, dir, rampMax, rl + "quasistatic " + d);
                    coast(sides);
                    for (double v : steps) {
                        if (v <= 0) continue;
                        dynamic(sides, ++segment, dir * v, stepS, String.format("%sdynamic %s %.0f V", rl, d, v));
                        if (STEP_DOWN_FRACTION > 0) dynamic(sides, ++segment, dir * v * STEP_DOWN_FRACTION, STEP_DOWN_S,
                                String.format("%sstep down %s %.0f -> %.1f V", rl, d, v, v * STEP_DOWN_FRACTION));
                        coast(sides);
                    }
                }
            }
            runFirstSeg[repeats] = segment + 1;
            stopAll(sides);
        } catch (Abort a) {
            stopAll(sides);
            while (opModeIsActive()) {
                tele.addLine("ABORTED. Nothing was changed. Stop the OpMode.");
                panels.update(telemetry);
                sleep(50);
            }
            return;
        }

        double loopS = loopSum / Math.max(1, loops);
        int half = Math.max(1, (int) Math.round(ACCEL_WINDOW_S / Math.max(1e-3, loopS)));
        double threshold = mech == Mechanism.FLYWHEEL ? FLYWHEEL_MOTION_THRESHOLD_RPM : INDEXER_MOTION_THRESHOLD_RPM;
        double maxErr = mech == Mechanism.FLYWHEEL ? FLYWHEEL_MAX_ERROR_RPM : INDEXER_MAX_ERROR_RPM;
        double nominal = mech == Mechanism.FLYWHEEL ? RoboConstants.FLYWHEEL_NOMINAL_VOLTAGE : RoboConstants.INDEXER_NOMINAL_VOLTAGE;
        boolean allOk = true;
        for (Side s : sides) {
            s.fit = s.data.fit(threshold, half, MEASUREMENT_DELAY_S);
            // each run on its own: how repeatable are the numbers? (spread = biggest minus smallest, % of the full fit)
            double[] lo = {1e18, 1e18, 1e18}, hi = {-1e18, -1e18, -1e18};
            int good = 0;
            for (int run = 0; run < repeats && repeats > 1; run++) {
                SysIdFit.Result r = s.data.fit(threshold, half, MEASUREMENT_DELAY_S, runFirstSeg[run], runFirstSeg[run + 1] - 1);
                if (!r.ok) continue;
                good++;
                double[] k = {r.kS, r.kV, r.kA};
                for (int j = 0; j < 3; j++) { lo[j] = Math.min(lo[j], k[j]); hi[j] = Math.max(hi[j], k[j]); }
            }
            double[] full = {s.fit.kS, s.fit.kV, s.fit.kA};
            for (int j = 0; j < 3; j++) s.spreadPct[j] = good >= 2 && full[j] != 0 ? 100 * (hi[j] - lo[j]) / Math.abs(full[j]) : Double.NaN;
            s.runsOk = good;
            s.kP = s.fit.ok ? SysIdFit.lqrVelocityKp(s.fit.kV, s.fit.kA, maxErr, MAX_FEEDBACK_V, loopS, MEASUREMENT_DELAY_S) : 0;
            allOk &= s.fit.ok;
            String csv = save(mech, s);
            RobotLog.i("[SysId] copy: public static double %s_VOLTA_kS = %.7f; ..._kV = %.7f; ..._kA = %.7f; ..._kP = %.7f;",
                    mech == Mechanism.FLYWHEEL ? "FLYWHEEL_" + s.name : "INDEXER", s.fit.kS, s.fit.kV, s.fit.kA, s.kP);
            RobotLog.i("[SysId] %s %s: kS %.4f V  kV %.7f V/RPM  kA %.7f V/(RPM/s)  kP %.7f V/RPM  r2 %.4f  rmse %.3f V  n %d"
                    + "  spread %.1f/%.1f/%.1f%%  %s  csv %s", mech, s.name, s.fit.kS, s.fit.kV, s.fit.kA, s.kP, s.fit.r2,
                    s.fit.rmse, s.fit.samples, s.spreadPct[0], s.spreadPct[1], s.spreadPct[2], s.fit.problem, csv);
        }

        int applied = 0; // 0 nothing, 1 feedforward, 2 feedforward + kP
        while (opModeIsActive()) {
            if (allOk && gamepad1.y && applied < 1) { apply(mech, sides, nominal, false); applied = 1; }
            if (allOk && gamepad1.x && applied < 2) { apply(mech, sides, nominal, true); applied = 2; }
            tele.addData("Loop", "%.1f ms (accel window +/- %d samples)", loopS * 1000, half);
            for (Side s : sides) {
                SysIdFit.Result f = s.fit;
                tele.addLine("===== " + mech + " " + s.name + (f.ok ? "" : ": FAILED, " + f.problem) + " =====");
                tele.addData("Fit r2 / rmse / samples", "%.4f / %.3f V / %d", f.r2, f.rmse, f.samples);
                tele.addData("Volts: kS / kV / kA", "%.4f / %.7f / %.7f", f.kS, f.kV, f.kA);
                tele.addData("Volts: LQR kP", "%.7f", s.kP);
                if (repeats > 1) tele.addData("Run-to-run spread kS / kV / kA", "%.1f%% / %.1f%% / %.1f%% (%d runs ok)",
                        s.spreadPct[0], s.spreadPct[1], s.spreadPct[2], s.runsOk);
                // copy these straight into RoboConstants (volts)
                String p = mech == Mechanism.FLYWHEEL ? "FLYWHEEL_" + s.name + "_VOLTA_" : "INDEXER_VOLTA_";
                tele.addLine(String.format("%skS = %.7f;  %skV = %.7f;", p, f.kS, p, f.kV));
                tele.addLine(String.format("%skA = %.7f;  %skP = %.7f;", p, f.kA, p, s.kP));
            }
            tele.addLine(!allOk ? "Can't apply: a fit failed. Check the motor / encoder, then run again."
                    : applied == 2 ? "APPLIED kS / kV / kA + kP live. Copy the JoJa numbers into RoboConstants to keep them."
                    : applied == 1 ? "APPLIED kS / kV / kA live. X = also apply kP."
                    : "Y = apply kS / kV / kA live, X = also apply kP (until restart).");
            tele.addLine("r2 under ~0.95 or a spread over ~5%? The data is noisy: raise the motion threshold or ACCEL_WINDOW_S,"
                    + " or REPEATS, and run again.");
            panels.update(telemetry);
            sleep(50);
        }
    }

    // ===== Tests =====

    private static double estimateSeconds(Mechanism mech) {
        boolean fly = mech == Mechanism.FLYWHEEL;
        double[] steps = fly ? new double[]{FLYWHEEL_STEP_LOW_V, FLYWHEEL_STEP_V, FLYWHEEL_STEP_HIGH_V}
                : new double[]{INDEXER_STEP_LOW_V, INDEXER_STEP_V, INDEXER_STEP_HIGH_V};
        double perDir = (fly ? FLYWHEEL_RAMP_MAX_V : INDEXER_RAMP_MAX_V) / Math.max(0.05, RAMP_V_PER_S) + COAST_S;
        for (double v : steps) if (v > 0) perDir += (fly ? FLYWHEEL_STEP_S : INDEXER_STEP_S)
                + (STEP_DOWN_FRACTION > 0 ? STEP_DOWN_S : 0) + COAST_S;
        return Math.max(1, REPEATS) * (fly ? 1 : 2) * perDir;
    }

    private void quasistatic(Side[] sides, int segment, int dir, double maxV, String label) {
        ElapsedTime t = new ElapsedTime();
        double v = 0;
        while (v < maxV) {
            v = RAMP_V_PER_S * t.seconds();
            step(sides, segment, t.seconds(), dir * Math.min(v, maxV), label);
        }
    }

    private void dynamic(Side[] sides, int segment, double stepV, double seconds, String label) {
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < seconds) step(sides, segment, t.seconds(), stepV, label);
    }

    private void coast(Side[] sides) {
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < COAST_S) step(sides, 0, t.seconds(), 0.0, "coasting to a stop");
    }

    /** One loop: send the volts, record {segment, t, volts the motor really got, RPM}. segment 0 = not recorded. */
    private void step(Side[] sides, int segment, double t, double commandV, String label) {
        if (!opModeIsActive() || gamepad1.b) { stopAll(sides); throw new Abort(); }
        pace();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        double battery = Battery.volts();
        for (Side s : sides) {
            if (commandV == 0) s.volta.set(neutral); else s.volta.set(volts.withOutput(commandV));
            s.volta.update();
            double rpm = s.motor.getVelocity() * s.rpmPerTps;
            if (s.absSpeed) rpm = Math.abs(rpm) * Math.signum(commandV); // speed follows the volts' direction
            s.rpm = rpm;
            if (segment > 0) s.data.add(segment, t, s.volta.getPower() * battery, rpm);
        }
        if (teleTimer.milliseconds() >= RoboConstants.TELEMETRY_PERIOD_MS) {
            teleTimer.reset();
            tele.addLine(label);
            tele.addData("Volts", "%.2f", commandV);
            for (Side s : sides) tele.addData("RPM " + s.name, "%.0f", s.rpm);
            tele.addData("Battery", "%.2f V", battery);
            tele.addLine("B = abort");
            panels.update(telemetry);
        }
    }

    /** Steady loop period, like LoopTimer (LOOP_MIN_PERIOD_MS). */
    private void pace() {
        double minMs = RoboConstants.LOOP_MIN_PERIOD_MS;
        double waitMs = minMs - loopTimer.milliseconds();
        if (waitMs > 0.5) sleep((long) waitMs);
        while (loopTimer.milliseconds() < minMs) { /* last fraction of a ms */ }
        loopSum += loopTimer.seconds();
        loops++;
        loopTimer.reset();
    }

    // ===== Setup / results =====

    private Side side(String name, String motorName, com.qualcomm.robotcore.hardware.DcMotorSimple.Direction dir,
                      boolean absSpeed, double rpmPerTps, NeutralMode neutralMode) {
        Side s = new Side();
        s.name = name;
        s.motor = hardwareMap.get(DcMotorEx.class, motorName);
        s.motor.setDirection(dir);
        s.absSpeed = absSpeed;
        s.rpmPerTps = rpmPerTps;
        VoltageMotorConfig c = new VoltageMotorConfig();
        c.motorOutput.neutralMode = neutralMode;
        c.motorOutput.powerDeadband = 0.0; // every volt change is sent: the record must match what was applied
        s.volta = new VoltageMotor(Battery.shared(), c, s.motor);
        return s;
    }

    private void stopAll(Side[] sides) {
        for (Side s : sides) { s.volta.set(neutral); s.volta.update(); }
    }

    private void apply(Mechanism mech, Side[] sides, double nominal, boolean withKp) {
        for (Side s : sides) {
            if (mech == Mechanism.INDEXER) { // the Volta constants are in volts: no conversion
                RoboConstants.INDEXER_VOLTA_kS = s.fit.kS;
                RoboConstants.INDEXER_VOLTA_kV = s.fit.kV;
                RoboConstants.INDEXER_VOLTA_kA = s.fit.kA;
                if (withKp) RoboConstants.INDEXER_VOLTA_kP = s.kP;
            } else if (s.name.equals("LEFT")) { // the Volta constants are in volts: no conversion
                RoboConstants.FLYWHEEL_LEFT_VOLTA_kS = s.fit.kS;
                RoboConstants.FLYWHEEL_LEFT_VOLTA_kV = s.fit.kV;
                RoboConstants.FLYWHEEL_LEFT_VOLTA_kA = s.fit.kA;
                if (withKp) RoboConstants.FLYWHEEL_LEFT_VOLTA_kP = s.kP;
            } else {
                RoboConstants.FLYWHEEL_RIGHT_VOLTA_kS = s.fit.kS;
                RoboConstants.FLYWHEEL_RIGHT_VOLTA_kV = s.fit.kV;
                RoboConstants.FLYWHEEL_RIGHT_VOLTA_kA = s.fit.kA;
                if (withKp) RoboConstants.FLYWHEEL_RIGHT_VOLTA_kP = s.kP;
            }
        }
        RobotLog.i("[SysId] Applied %s %s live (until restart).", mech, withKp ? "kS / kV / kA + kP" : "kS / kV / kA");
    }

    /** Saves every sample as a CSV (segment, t, volts, rpm). Returns the path, or the error. */
    private String save(Mechanism mech, Side s) {
        File dir = new File(AppUtil.ROOT_FOLDER, "sysid");
        //noinspection ResultOfMethodCallIgnored
        dir.mkdirs();
        File f = new File(dir, String.format("%s_%s_%d.csv", mech.name().toLowerCase(), s.name.toLowerCase(),
                System.currentTimeMillis() / 1000));
        try (FileWriter w = new FileWriter(f)) {
            w.write("segment,t,volts,rpm\n");
            for (double[] r : s.data.rows()) w.write(String.format("%d,%.4f,%.4f,%.2f%n", (int) r[0], r[1], r[2], r[3]));
            return f.getAbsolutePath();
        } catch (IOException e) {
            return "not saved: " + e.getMessage();
        }
    }
}
