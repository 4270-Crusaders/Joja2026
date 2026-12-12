package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

/**
 * Flywheel system identification for the Flywheel control loop (rework 2026-11-05), BOTH sides at once.
 * Runs at the same fast loop as JoJa Tele (LOOP_MIN_PERIOD_MS, bulk reads), so what it measures is what the
 * real loop sees.
 *
 * Motor model (2026-12-11, quadratic):  volts = kS + kV * rpm + kQ * rpm^2 + kA * (rpm/s)
 * Same idea as WPILib SysId (least-squares fit of the motor model), but done on the robot and shown on the Driver Hub.
 *
 * Test 1, voltage sweep: 0 to 10 V in 0.5 V steps (21 points). Holds each one until the speed settles, then a
 *         least-squares QUADRATIC fit of volts vs rpm (only points where the wheel turned) gives kS, kV and kQ.
 * Test 2, step: jumps STEP_FROM_V -> STEP_TO_V and records speed + acceleration:
 *         kA         = least squares of (volts - kS - kV*rpm - kQ*rpm^2) = kA * accel   (like WPILib's dynamic test)
 *         dead time  = how long before the wheel starts reacting (loop + hub + velocity measurement delay)
 *         tau        = how long until it covers 63% of the step (used for kP / kI)
 * Gains (lambda / IMC tuning of a first-order plant with dead time):
 *         kP = tau * kV / (lambda + deadTime),  kI = kP / tau,  kD = 0 (a flywheel doesn't need it; D adds noise)
 *         lambda = how fast the closed loop should settle (CLOSED_LOOP_TIME_CONSTANT, never under 2 x dead time).
 *
 * Units: the Flywheel loop multiplies its power by (FLYWHEEL_NOMINAL_VOLTAGE / battery), so 1.0 "power" = 12 V.
 * The JoJa numbers are therefore volts / 12, independent of the battery during the test.
 * (2026-11-05 fix: the old SysId divided by the test battery voltage, ~8% too small on a 13 V battery.)
 *
 * Controls: Play, then A = start (about 65 s). B = abort at any time. After the test: Y = apply the results live
 * (until the app restarts), then try them in JoJa Flywheel Tuner and copy them into RoboConstants.
 * Results are also written to the robot log with the tag [SysId].
 *
 * Put the robot somewhere safe: the flywheel spins up to about 10 V. Use a charged battery (12.5 V+).
 */
@TeleOp(name="JoJa Flywheel SysId", group="Test")
public class JoJaFlywheelSysId extends LinearOpMode {
    // ===== Test settings =====
    // 0, 0.5, 1, ... 10 V (21 points). The low ones may not turn the wheel: those are left out of the fit.
    private static final double SWEEP_START_V = 0.0, SWEEP_END_V = 10.0, SWEEP_STEP_V = 0.5;
    private static final double[] SWEEP_VOLTS = sweepVolts();
    private static final double MOVING_RPM = 100;         // slower than this = not turning yet (left out of the fit)
    private static final int ACCEL_HALF_WINDOW = 3;       // accel = speed change over +/- this many samples
    private static final double SETTLE_SECONDS = 2.5;     // per sweep voltage (last AVERAGE_SECONDS are averaged)
    private static final double AVERAGE_SECONDS = 0.5;
    private static final double STEP_FROM_V = 4.0;
    private static final double STEP_TO_V = 9.0;
    private static final double STEP_RECORD_SECONDS = 3.0;
    // How fast the closed loop should settle (seconds). Smaller = more aggressive (more kP / kI), may oscillate.
    private static final double CLOSED_LOOP_TIME_CONSTANT = 0.15;
    private static final double BATTERY_PERIOD_S = 0.05;

    private TelemetryManager panels;
    private Telemetry tele;
    private DcMotorEx left, right;
    private VoltageSensor battery;
    private List<LynxModule> hubs;
    private double batteryVolts = 12.0;
    private final ElapsedTime batteryTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime teleTimer = new ElapsedTime();
    private double loopMsSum = 0.0;
    private int loopCount = 0;

    /** Thrown when B is pressed or the OpMode is stopped. */
    private static class Abort extends RuntimeException { }

    /** Per-side results. */
    private static class Result {
        String name;
        double kS, kV, kQ, kA, tau, deadTime, lambda;  // SysId units (volts, RPM, seconds)
        double r2;                                     // how well the quadratic fits the sweep (1.0 = perfect)
        int points;                                    // sweep points used in the fit
        double pS, pV, pQ, pA, pP, pI, pD;             // JoJa power units (1.0 = FLYWHEEL_NOMINAL_VOLTAGE)
        boolean ok;
        String error = "";
    }

    @Override
    public void runOpMode() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        left = hardwareMap.get(DcMotorEx.class, RoboConstants.FLYWHEEL_LEFT_MOTOR_NAME);
        right = hardwareMap.get(DcMotorEx.class, RoboConstants.FLYWHEEL_RIGHT_MOTOR_NAME);
        left.setDirection(RoboConstants.FLYWHEEL_LEFT_DIRECTION);
        right.setDirection(RoboConstants.FLYWHEEL_RIGHT_DIRECTION);
        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
            m.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
            m.setPower(0.0);
        }
        Iterator<VoltageSensor> it = hardwareMap.voltageSensor.iterator();
        battery = it.hasNext() ? it.next() : null;
        readBattery();

        tele.addLine("JoJa Flywheel SysId");
        tele.addLine("Flywheel clear, charged battery. Press Play, then A to start. B aborts.");
        panels.update(telemetry);
        waitForStart();

        while (opModeIsActive() && !gamepad1.a) {
            readBattery();
            tele.addLine("Press A to start the SysId test (about 65 s: 0-10 V in 0.5 V steps). B aborts.");
            tele.addData("Battery", "%.2f V", batteryVolts);
            panels.update(telemetry);
            sleep(20);
        }
        if (!opModeIsActive()) return;

        Result l = new Result(), r = new Result();
        l.name = "LEFT";
        r.name = "RIGHT";
        try {
            runTests(l, r);
        } catch (Abort a) {
            stopMotors();
            while (opModeIsActive()) {
                tele.addLine("ABORTED. Nothing was changed. Stop the OpMode.");
                panels.update(telemetry);
                sleep(50);
            }
            return;
        }
        stopMotors();

        boolean applied = false;
        while (opModeIsActive()) {
            if (gamepad1.y && !applied && l.ok && r.ok) {
                apply(l, true);
                apply(r, false);
                applied = true;
                RobotLog.i("[SysId] Applied results to RoboConstants (live until restart).");
            }
            tele.addData("Loop during test", "%.1f ms avg", loopMsSum / Math.max(1, loopCount));
            showResult(l);
            showResult(r);
            tele.addLine(applied ? "APPLIED live. Try them in JoJa Flywheel Tuner, then copy them into RoboConstants."
                    : (l.ok && r.ok) ? "Y = apply these live (until restart). Copy the JoJa numbers into RoboConstants to keep them."
                    : "A side failed: nothing can be applied. Check the motor / encoder and run again.");
            panels.update(telemetry);
            sleep(50);
        }
    }

    // ===================================================================================
    // Tests
    // ===================================================================================

    private void runTests(Result l, Result r) {
        int n = SWEEP_VOLTS.length;
        double[] rpmL = new double[n], rpmR = new double[n];

        // ----- Test 1: steady-state voltage sweep (0-10 V, 0.5 V steps) -> kS, kV, kQ -----
        for (int i = 0; i < n; i++) {
            double v = SWEEP_VOLTS[i];
            String label = String.format("Sweep %d/%d: %.1f V", i + 1, n, v);
            hold(v, SETTLE_SECONDS - AVERAGE_SECONDS, label, null);
            List<double[]> s = new ArrayList<>();
            hold(v, AVERAGE_SECONDS, label + " (measuring)", s);
            rpmL[i] = average(s, 1);
            rpmR[i] = average(s, 2);
            RobotLog.i(String.format("[SysId] sweep %.1f V -> L %.0f RPM, R %.0f RPM", v, rpmL[i], rpmR[i]));
        }
        fitQuadratic(l, SWEEP_VOLTS, rpmL);
        fitQuadratic(r, SWEEP_VOLTS, rpmR);

        // ----- Test 2: step response -> kA (least squares), dead time, tau -----
        String settle = "Step: settling at " + STEP_FROM_V + " V";
        hold(STEP_FROM_V, SETTLE_SECONDS - 0.5, settle, null);
        List<double[]> before = new ArrayList<>();
        hold(STEP_FROM_V, 0.5, settle, before);
        List<double[]> step = new ArrayList<>(); // {t, rpmL, rpmR}
        hold(STEP_TO_V, STEP_RECORD_SECONDS, String.format("Step: %.1f V -> %.1f V", STEP_FROM_V, STEP_TO_V), step);
        stopMotors();

        stepResponse(l, step, 1, average(before, 1));
        stepResponse(r, step, 2, average(before, 2));
        fitKa(l, step, 1);
        fitKa(r, step, 2);
        computeGains(l);
        computeGains(r);
        logResult(l);
        logResult(r);
    }

    /**
     * Least-squares fit volts = kS + kV * rpm + kQ * rpm^2, using points where the wheel actually turned.
     * rpm is scaled to thousands inside (x = rpm / 1000) so the numbers stay well-behaved, then scaled back.
     */
    private void fitQuadratic(Result res, double[] volts, double[] rpm) {
        // Normal equations: sums of x^0..x^4 and y*x^0..x^2
        double[] sx = new double[5];
        double[] sy = new double[3];
        int k = 0;
        for (int i = 0; i < volts.length; i++) {
            if (rpm[i] < MOVING_RPM) continue; // didn't break static friction yet
            double x = rpm[i] / 1000.0, y = volts[i], xp = 1;
            for (int j = 0; j < 5; j++) { sx[j] += xp; if (j < 3) sy[j] += y * xp; xp *= x; }
            k++;
        }
        res.points = k;
        if (k < 4) {
            res.ok = false;
            res.error = "only " + k + " moving points (need 4+). Motor / encoder plugged in?";
            return;
        }
        double[][] m = {
                {sx[0], sx[1], sx[2], sy[0]},
                {sx[1], sx[2], sx[3], sy[1]},
                {sx[2], sx[3], sx[4], sy[2]}};
        double[] c = solve3(m); // c0 + c1*x + c2*x^2, x in thousands of RPM
        if (c == null) {
            res.ok = false;
            res.error = "fit failed (all points at the same speed?)";
            return;
        }
        res.kS = c[0];
        res.kV = c[1] / 1000.0;
        res.kQ = c[2] / 1.0e6;

        // R^2: how much of the volts the curve explains
        double mean = sy[0] / k, ssTot = 0, ssRes = 0;
        for (int i = 0; i < volts.length; i++) {
            if (rpm[i] < MOVING_RPM) continue;
            double fit = res.kS + res.kV * rpm[i] + res.kQ * rpm[i] * rpm[i];
            ssRes += (volts[i] - fit) * (volts[i] - fit);
            ssTot += (volts[i] - mean) * (volts[i] - mean);
        }
        res.r2 = ssTot > 1e-9 ? 1.0 - ssRes / ssTot : 0.0;

        // The slope (volts per RPM) must be positive over the whole tested range, or the curve is nonsense
        double maxRpm = 0;
        for (double v : rpm) maxRpm = Math.max(maxRpm, v);
        double slopeLow = res.kV, slopeHigh = res.kV + 2 * res.kQ * maxRpm;
        res.ok = slopeLow > 0 && slopeHigh > 0;
        if (!res.ok) res.error = "curve slope <= 0 somewhere (check motor direction / encoder)";
    }

    /** Gaussian elimination with pivoting on a 3x4 augmented matrix. null = singular. */
    private static double[] solve3(double[][] a) {
        for (int col = 0; col < 3; col++) {
            int piv = col;
            for (int r = col + 1; r < 3; r++) if (Math.abs(a[r][col]) > Math.abs(a[piv][col])) piv = r;
            if (Math.abs(a[piv][col]) < 1e-12) return null;
            double[] t = a[col]; a[col] = a[piv]; a[piv] = t;
            for (int r = 0; r < 3; r++) {
                if (r == col) continue;
                double f = a[r][col] / a[col][col];
                for (int j = col; j < 4; j++) a[r][j] -= f * a[col][j];
            }
        }
        return new double[]{a[0][3] / a[0][0], a[1][3] / a[1][1], a[2][3] / a[2][2]};
    }

    /**
     * kA by least squares on the step (like WPILib SysId's dynamic test): for every sample,
     *     leftover = volts - (kS + kV*rpm + kQ*rpm^2)     and     accel = d(rpm)/dt
     * then kA = sum(leftover * accel) / sum(accel^2). Only samples where the wheel is really speeding up are used.
     * Falls back to (local slope) * tau if there aren't enough of those.
     */
    private void fitKa(Result res, List<double[]> s, int col) {
        if (!res.ok) return;
        int h = ACCEL_HALF_WINDOW;
        double num = 0, den = 0;
        int used = 0;
        for (int i = h; i < s.size() - h; i++) {
            double dt = s.get(i + h)[0] - s.get(i - h)[0];
            if (dt <= 1e-4) continue;
            double accel = (s.get(i + h)[col] - s.get(i - h)[col]) / dt; // RPM/s
            if (accel < 500) continue; // nearly settled: the leftover is just noise there
            double w = s.get(i)[col];
            double leftover = s.get(i)[3] - (res.kS + res.kV * w + res.kQ * w * w);
            num += leftover * accel;
            den += accel * accel;
            used++;
        }
        if (used >= 5 && den > 0 && num > 0) {
            res.kA = num / den;
        } else {
            double w = s.get(s.size() - 1)[col];
            res.kA = (res.kV + 2 * res.kQ * w) * res.tau; // local slope * tau
        }
    }

    /** Dead time (first 5% of the step) and tau (63.2% point, minus dead time), with interpolation. */
    private void stepResponse(Result res, List<double[]> s, int col, double startRpm) {
        if (!res.ok) return;
        double tEnd = s.get(s.size() - 1)[0];
        double sum = 0;
        int cnt = 0;
        for (double[] p : s) if (p[0] >= tEnd - 0.5) { sum += p[col]; cnt++; }
        double finalRpm = sum / Math.max(1, cnt);
        double delta = finalRpm - startRpm;
        if (delta < 200) {
            res.ok = false;
            res.error = "step barely changed the speed (encoder / motor problem?)";
            return;
        }
        double t5 = crossing(s, col, startRpm + 0.05 * delta);
        double t63 = crossing(s, col, startRpm + 0.632 * delta);
        // 5% point of a pure first-order response is at 0.051 * tau; take that out to get the real dead time
        res.tau = Math.max(0.02, (t63 - t5) / (1.0 - 0.051));
        res.deadTime = Math.max(0.0, t5 - 0.051 * res.tau);
    }

    /** First time the speed crosses {@code goal}, interpolated between samples. */
    private double crossing(List<double[]> s, int col, double goal) {
        for (int i = 1; i < s.size(); i++) {
            double[] a = s.get(i - 1), b = s.get(i);
            if (b[col] >= goal) {
                double span = b[col] - a[col];
                double f = (span > 1e-6) ? (goal - a[col]) / span : 1.0;
                return a[0] + Math.max(0.0, Math.min(1.0, f)) * (b[0] - a[0]);
            }
        }
        return s.get(s.size() - 1)[0];
    }

    /** First-order + dead time model -> PI (lambda tuning), then volts -> JoJa power (1.0 = nominal volts). */
    private void computeGains(Result res) {
        if (!res.ok) return;
        res.lambda = Math.max(CLOSED_LOOP_TIME_CONSTANT, 2.0 * res.deadTime);
        // Local slope of the curve near shooting speed (STEP_TO_V): volts per RPM there
        double wHigh = (-res.kV + Math.sqrt(Math.max(0, res.kV * res.kV + 4 * res.kQ * (STEP_TO_V - res.kS))))
                / (2 * res.kQ);
        if (Math.abs(res.kQ) < 1e-15 || Double.isNaN(wHigh)) wHigh = (STEP_TO_V - res.kS) / res.kV;
        double slope = res.kV + 2 * res.kQ * wHigh;
        double kpVolts = res.tau * slope / (res.lambda + res.deadTime); // V per RPM of error
        double kiVolts = kpVolts / res.tau;                               // V per (RPM*s)
        double vNom = RoboConstants.FLYWHEEL_NOMINAL_VOLTAGE;
        res.pS = res.kS / vNom;
        res.pV = res.kV / vNom;
        res.pQ = res.kQ / vNom;
        res.pA = res.kA / vNom;
        res.pP = kpVolts / vNom;
        res.pI = kiVolts / vNom;
        res.pD = 0.0;
    }

    private void apply(Result res, boolean isLeft) {
        if (isLeft) {
            RoboConstants.FLYWHEEL_LEFT_kS = res.pS;
            RoboConstants.FLYWHEEL_LEFT_kV = res.pV;
            RoboConstants.FLYWHEEL_LEFT_kQ = res.pQ;
            RoboConstants.FLYWHEEL_LEFT_kA = res.pA;
            RoboConstants.FLYWHEEL_LEFT_kP = res.pP;
            RoboConstants.FLYWHEEL_LEFT_kI = res.pI;
            RoboConstants.FLYWHEEL_LEFT_kD = res.pD;
        } else {
            RoboConstants.FLYWHEEL_RIGHT_kS = res.pS;
            RoboConstants.FLYWHEEL_RIGHT_kV = res.pV;
            RoboConstants.FLYWHEEL_RIGHT_kQ = res.pQ;
            RoboConstants.FLYWHEEL_RIGHT_kA = res.pA;
            RoboConstants.FLYWHEEL_RIGHT_kP = res.pP;
            RoboConstants.FLYWHEEL_RIGHT_kI = res.pI;
            RoboConstants.FLYWHEEL_RIGHT_kD = res.pD;
        }
    }

    // ===================================================================================
    // Output
    // ===================================================================================

    private void showResult(Result res) {
        tele.addLine("====== " + res.name + " ======");
        if (!res.ok) {
            tele.addData("FAILED", res.error);
            return;
        }
        tele.addData("kS", "%.4f V", res.kS);
        tele.addData("kV", "%.7f V/RPM", res.kV);
        tele.addData("kQ", "%.4e V/RPM^2", res.kQ);
        tele.addData("kA", "%.7f V/(RPM/s)", res.kA);
        tele.addData("Fit", "R^2 %.4f from %d points", res.r2, res.points);
        tele.addData("tau / dead time / lambda", "%.3f / %.3f / %.3f s", res.tau, res.deadTime, res.lambda);
        tele.addLine("-- copy these into RoboConstants (power units) --");
        tele.addData("JoJa kS", "%.4f", res.pS);
        tele.addData("JoJa kV", "%.7f", res.pV);
        tele.addData("JoJa kQ", "%.4e", res.pQ);
        tele.addData("JoJa kA", "%.7f", res.pA);
        tele.addData("JoJa kP", "%.7f", res.pP);
        tele.addData("JoJa kI", "%.7f", res.pI);
        tele.addData("JoJa kD", "%.1f", res.pD);
    }

    private void logResult(Result res) {
        if (!res.ok) {
            RobotLog.i("[SysId] " + res.name + " FAILED: " + res.error);
            return;
        }
        RobotLog.i(String.format("[SysId] %s model: kS=%.4f V kV=%.7f V/RPM kQ=%.4e V/RPM^2 kA=%.7f V/(RPM/s) R2=%.4f n=%d tau=%.3f s dead=%.3f s lambda=%.3f s loop=%.1f ms",
                res.name, res.kS, res.kV, res.kQ, res.kA, res.r2, res.points, res.tau, res.deadTime, res.lambda,
                loopMsSum / Math.max(1, loopCount)));
        RobotLog.i(String.format("[SysId] %s JoJa: kS=%.4f kV=%.7f kQ=%.4e kA=%.7f kP=%.7f kI=%.7f kD=%.1f",
                res.name, res.pS, res.pV, res.pQ, res.pA, res.pP, res.pI, res.pD));
    }

    // ===================================================================================
    // Helpers
    // ===================================================================================

    /**
     * Hold {@code volts} on both motors for {@code seconds} at the fast loop rate.
     * If {@code samples} is not null, records {t, rpmL, rpmR, volts actually applied} every loop.
     */
    private void hold(double volts, double seconds, String label, List<double[]> samples) {
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < seconds) {
            pace();
            checkAbort();
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (batteryTimer.seconds() >= BATTERY_PERIOD_S) readBattery();
            double p = Math.max(0.0, Math.min(1.0, volts / batteryVolts));
            left.setPower(p);
            right.setPower(p);
            double rl = rpm(left), rr = rpm(right);
            if (samples != null) samples.add(new double[]{t.seconds(), rl, rr, p * batteryVolts});
            if (teleTimer.milliseconds() >= RoboConstants.TELEMETRY_PERIOD_MS) {
                teleTimer.reset();
                tele.addLine(label);
                tele.addData("RPM L", "%.0f", rl);
                tele.addData("RPM R", "%.0f", rr);
                tele.addData("Battery V", "%.2f", batteryVolts);
                tele.addData("Loop ms", "%.1f", loopMsSum / Math.max(1, loopCount));
                tele.addLine("B = abort");
                panels.update(telemetry);
            }
        }
    }

    /** Same steady loop period as LoopTimer (LOOP_MIN_PERIOD_MS). */
    private void pace() {
        double minMs = RoboConstants.LOOP_MIN_PERIOD_MS;
        double waitMs = minMs - loopTimer.milliseconds();
        if (waitMs > 0.5) sleep((long) waitMs);
        while (loopTimer.milliseconds() < minMs) { /* last fraction of a ms */ }
        loopMsSum += loopTimer.milliseconds();
        loopCount++;
        loopTimer.reset();
    }

    private static double[] sweepVolts() {
        int n = (int) Math.round((SWEEP_END_V - SWEEP_START_V) / SWEEP_STEP_V) + 1;
        double[] v = new double[n];
        for (int i = 0; i < n; i++) v[i] = SWEEP_START_V + i * SWEEP_STEP_V;
        return v;
    }

    private static double average(List<double[]> s, int col) {
        double sum = 0;
        for (double[] p : s) sum += p[col];
        return sum / Math.max(1, s.size());
    }

    private double rpm(DcMotorEx m) {
        return (m.getVelocity() / RoboConstants.FLYWHEEL_TPR) * 60.0 / RoboConstants.FLYWHEEL_GEAR_RATIO;
    }

    private void readBattery() {
        batteryTimer.reset();
        if (battery == null) return;
        double v = battery.getVoltage();
        if (v > 6.0) batteryVolts = v;
    }

    private void stopMotors() {
        left.setPower(0.0);
        right.setPower(0.0);
    }

    private void checkAbort() {
        if (!opModeIsActive() || gamepad1.b) {
            stopMotors();
            throw new Abort();
        }
    }
}
