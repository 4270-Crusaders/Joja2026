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
 * Indexer system identification (2026-11-17), same method as JoJa Flywheel SysId.
 * Finds INDEXER_kS, INDEXER_kV and INDEXER_kP for the Indexer target-RPM loop.
 *
 * Motor model:  volts = kS + kV * rpm (+ kA * rpm/s)
 *
 * Test 1, voltage sweep: holds each voltage in SWEEP_VOLTS until the speed settles; a straight-line fit of
 *         volts vs rpm gives kS (where the line starts) and kV (its slope).
 * Test 2, step: jumps STEP_FROM_V -> STEP_TO_V and measures the dead time and tau (63% time).
 * kP (lambda tuning, first-order plant + dead time): kP = tau * kV / (lambda + deadTime)
 *         lambda = CLOSED_LOOP_TIME_CONSTANT (never under 2 x dead time).
 *
 * Units: the Indexer multiplies its power by (INDEXER_NOMINAL_VOLTAGE / battery), so the JoJa numbers are
 * volts / INDEXER_NOMINAL_VOLTAGE (12 V), independent of the battery during the test.
 *
 * The speed is read through RoboConstants.INDEXER_ENCODER_MOTOR_NAME (see there), sign ignored.
 *
 * BEFORE RUNNING: take ALL balls out (the indexer spins up to ~10 V on its own). Charged battery.
 * Controls: Play, then A = start (about 15 s). B = abort. After: Y = apply the results live (until restart),
 * then check them in JoJa Indexer Graph Test and copy them into RoboConstants. Also logged with tag [IndexerSysId].
 */
@TeleOp(name="JoJa Indexer SysId", group="Test")
public class JoJaIndexerSysId extends LinearOpMode {
    // ===== Test settings =====
    private static final double[] SWEEP_VOLTS = {1.5, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    private static final double SETTLE_SECONDS = 1.0;     // per sweep voltage (the indexer settles fast)
    private static final double AVERAGE_SECONDS = 0.4;    // last part of each settle is averaged
    private static final double STEP_FROM_V = 3.0;
    private static final double STEP_TO_V = 9.0;
    private static final double STEP_RECORD_SECONDS = 1.5;
    // How fast the closed loop should get back to speed (seconds). Smaller = more kP (may buzz / wobble).
    private static final double CLOSED_LOOP_TIME_CONSTANT = 0.08;
    private static final double MIN_MOVING_RPM = 50;
    private static final double BATTERY_PERIOD_S = 0.05;

    private TelemetryManager panels;
    private Telemetry tele;
    private DcMotorEx motor, encoder;
    private VoltageSensor battery;
    private List<LynxModule> hubs;
    private double batteryVolts = 12.0;
    private final ElapsedTime batteryTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime teleTimer = new ElapsedTime();
    private double loopMsSum = 0.0;
    private int loopCount = 0;
    private final List<String> sweepLines = new ArrayList<>();

    /** Thrown when B is pressed or the OpMode is stopped. */
    private static class Abort extends RuntimeException { }

    // Results
    private double kS, kV, kA, tau, deadTime, lambda;  // SysId units (volts, RPM, seconds)
    private double pS, pV, pP;                          // JoJa power units (1.0 = INDEXER_NOMINAL_VOLTAGE)
    private boolean ok = false;
    private String error = "";

    @Override
    public void runOpMode() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        motor = hardwareMap.get(DcMotorEx.class, RoboConstants.INDEXER_MOTOR_NAME);
        motor.setDirection(RoboConstants.INDEXER_DIRECTION);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
        encoder = hardwareMap.get(DcMotorEx.class, RoboConstants.INDEXER_ENCODER_MOTOR_NAME);
        encoder.setPower(0.0); // that motor (the intake) stays off: only its encoder port is used
        Iterator<VoltageSensor> it = hardwareMap.voltageSensor.iterator();
        battery = it.hasNext() ? it.next() : null;
        readBattery();

        tele.addLine("JoJa Indexer SysId");
        tele.addLine("TAKE ALL BALLS OUT. Charged battery. Press Play, then A to start. B aborts.");
        panels.update(telemetry);
        waitForStart();

        while (opModeIsActive() && !gamepad1.a) {
            readBattery();
            for (LynxModule hub : hubs) hub.clearBulkCache();
            tele.addLine("Press A to start (about 15 s). B aborts. NO BALLS in the indexer.");
            tele.addData("Battery", "%.2f V", batteryVolts);
            tele.addData("Indexer RPM now", "%.0f", rpm());
            panels.update(telemetry);
            sleep(20);
        }
        if (!opModeIsActive()) return;

        try {
            runTests();
        } catch (Abort a) {
            motor.setPower(0.0);
            while (opModeIsActive()) {
                tele.addLine("ABORTED. Nothing was changed. Stop the OpMode.");
                panels.update(telemetry);
                sleep(50);
            }
            return;
        }
        motor.setPower(0.0);

        boolean applied = false;
        while (opModeIsActive()) {
            if (gamepad1.y && !applied && ok) {
                RoboConstants.INDEXER_kS = pS;
                RoboConstants.INDEXER_kV = pV;
                RoboConstants.INDEXER_kP = pP;
                applied = true;
                RobotLog.i("[IndexerSysId] Applied results to RoboConstants (live until restart).");
            }
            tele.addData("Loop during test", "%.1f ms avg", loopMsSum / Math.max(1, loopCount));
            if (!ok) {
                tele.addData("FAILED", error);
            } else {
                tele.addData("Model kS", "%.3f V", kS);
                tele.addData("Model kV", "%.6f V/RPM", kV);
                tele.addData("Model kA", "%.6f V/(RPM/s)", kA);
                tele.addData("tau / dead time / lambda", "%.3f / %.3f / %.3f s", tau, deadTime, lambda);
                tele.addData("Max speed at 12 V (fit)", "%.0f RPM", (12.0 - kS) / kV);
                tele.addLine("");
                tele.addData("INDEXER_kS", "%.4f", pS);
                tele.addData("INDEXER_kV", "%.7f", pV);
                tele.addData("INDEXER_kP", "%.5f", pP);
            }
            for (String s : sweepLines) tele.addLine(s);
            tele.addLine(applied ? "APPLIED live. Check in JoJa Indexer Graph Test, then copy the 3 numbers into RoboConstants."
                    : ok ? "Y = apply these live (until restart). Copy the 3 INDEXER_ numbers into RoboConstants to keep them."
                    : "Failed: nothing can be applied. Check the encoder cable / INDEXER_ENCODER_MOTOR_NAME and run again.");
            panels.update(telemetry);
            sleep(50);
        }
    }

    // ===================================================================================
    // Tests
    // ===================================================================================

    private void runTests() {
        int n = SWEEP_VOLTS.length;
        double[] rpms = new double[n];

        // ----- Test 1: steady-state voltage sweep -> kS, kV -----
        for (int i = 0; i < n; i++) {
            double v = SWEEP_VOLTS[i];
            String label = String.format("Sweep %d/%d: %.1f V", i + 1, n, v);
            hold(v, SETTLE_SECONDS - AVERAGE_SECONDS, label, null);
            List<double[]> s = new ArrayList<>();
            hold(v, AVERAGE_SECONDS, label + " (measuring)", s);
            rpms[i] = average(s);
            sweepLines.add(String.format("  %.1f V -> %.0f RPM", v, rpms[i]));
            RobotLog.i(String.format("[IndexerSysId] sweep %.1f V -> %.0f RPM", v, rpms[i]));
        }
        fitLine(SWEEP_VOLTS, rpms);

        // ----- Test 2: step response -> dead time, tau -----
        if (ok) {
            hold(STEP_FROM_V, SETTLE_SECONDS - 0.3, "Step: settling at " + STEP_FROM_V + " V", null);
            List<double[]> before = new ArrayList<>();
            hold(STEP_FROM_V, 0.3, "Step: settling", before);
            List<double[]> step = new ArrayList<>(); // {t, rpm}
            hold(STEP_TO_V, STEP_RECORD_SECONDS, String.format("Step: %.1f V -> %.1f V", STEP_FROM_V, STEP_TO_V), step);
            motor.setPower(0.0);
            stepResponse(step, average(before));
        }
        computeGains();
        if (ok) {
            RobotLog.i(String.format("[IndexerSysId] model: kS=%.3f V kV=%.6f V/RPM kA=%.6f tau=%.3f s dead=%.3f s lambda=%.3f s",
                    kS, kV, kA, tau, deadTime, lambda));
            RobotLog.i(String.format("[IndexerSysId] JoJa: INDEXER_kS=%.4f INDEXER_kV=%.7f INDEXER_kP=%.5f", pS, pV, pP));
        } else {
            RobotLog.i("[IndexerSysId] FAILED: " + error);
        }
    }

    /** Least-squares fit volts = kS + kV * rpm, using points where the roller actually turned. */
    private void fitLine(double[] volts, double[] rpm) {
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        int k = 0;
        for (int i = 0; i < volts.length; i++) {
            if (rpm[i] < MIN_MOVING_RPM) continue; // didn't break static friction yet
            sx += rpm[i]; sy += volts[i]; sxx += rpm[i] * rpm[i]; sxy += rpm[i] * volts[i];
            k++;
        }
        double den = k * sxx - sx * sx;
        if (k < 3 || Math.abs(den) < 1e-9) {
            ok = false;
            error = "not enough moving points: RPM stayed ~0 (encoder not read? check the EH port 3 cable)";
            return;
        }
        kV = (k * sxy - sx * sy) / den;
        kS = Math.max(0.0, (sy - kV * sx) / k);
        ok = kV > 0;
        if (!ok) error = "kV came out <= 0 (speed went DOWN as volts went up?)";
    }

    /** Dead time (5% point) and tau (63.2% point minus dead time), with interpolation. */
    private void stepResponse(List<double[]> s, double startRpm) {
        double tEnd = s.get(s.size() - 1)[0];
        double sum = 0;
        int cnt = 0;
        for (double[] p : s) if (p[0] >= tEnd - 0.3) { sum += p[1]; cnt++; }
        double finalRpm = sum / Math.max(1, cnt);
        double delta = finalRpm - startRpm;
        if (delta < 100) {
            ok = false;
            error = "step barely changed the speed (encoder / motor problem?)";
            return;
        }
        double t5 = crossing(s, startRpm + 0.05 * delta);
        double t63 = crossing(s, startRpm + 0.632 * delta);
        tau = Math.max(0.01, (t63 - t5) / (1.0 - 0.051));
        deadTime = Math.max(0.0, t5 - 0.051 * tau);
        kA = kV * tau;
    }

    private double crossing(List<double[]> s, double goal) {
        for (int i = 1; i < s.size(); i++) {
            double[] a = s.get(i - 1), b = s.get(i);
            if (b[1] >= goal) {
                double span = b[1] - a[1];
                double f = (span > 1e-6) ? (goal - a[1]) / span : 1.0;
                return a[0] + Math.max(0.0, Math.min(1.0, f)) * (b[0] - a[0]);
            }
        }
        return s.get(s.size() - 1)[0];
    }

    /** Volts -> JoJa power (1.0 = INDEXER_NOMINAL_VOLTAGE), kP by lambda tuning. */
    private void computeGains() {
        if (!ok) return;
        lambda = Math.max(CLOSED_LOOP_TIME_CONSTANT, 2.0 * deadTime);
        double kpVolts = tau * kV / (lambda + deadTime); // V per RPM of error
        double vNom = RoboConstants.INDEXER_NOMINAL_VOLTAGE;
        pS = kS / vNom;
        pV = kV / vNom;
        pP = kpVolts / vNom;
    }

    // ===================================================================================
    // Helpers
    // ===================================================================================

    /** Hold {@code volts} on the indexer at the fast loop rate; if samples != null, record {t, rpm} every loop. */
    private void hold(double volts, double seconds, String label, List<double[]> samples) {
        ElapsedTime t = new ElapsedTime();
        while (t.seconds() < seconds) {
            pace();
            checkAbort();
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (batteryTimer.seconds() >= BATTERY_PERIOD_S) readBattery();
            motor.setPower(Math.max(0.0, Math.min(1.0, volts / batteryVolts)));
            double r = rpm();
            if (samples != null) samples.add(new double[]{t.seconds(), r});
            if (teleTimer.milliseconds() >= RoboConstants.TELEMETRY_PERIOD_MS) {
                teleTimer.reset();
                tele.addLine(label);
                tele.addData("Indexer RPM", "%.0f", r);
                tele.addData("Battery V", "%.2f", batteryVolts);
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

    private static double average(List<double[]> s) {
        double sum = 0;
        for (double[] p : s) sum += p[1];
        return sum / Math.max(1, s.size());
    }

    /** Roller RPM, sign ignored (same as the Indexer class). */
    private double rpm() {
        return Math.abs(encoder.getVelocity()) / RoboConstants.INDEXER_TPR * 60.0 / RoboConstants.INDEXER_GEAR_RATIO;
    }

    private void readBattery() {
        batteryTimer.reset();
        if (battery == null) return;
        double v = battery.getVoltage();
        if (v > 6.0) batteryVolts = v;
    }

    private void checkAbort() {
        if (!opModeIsActive() || gamepad1.b) {
            motor.setPower(0.0);
            throw new Abort();
        }
    }
}
