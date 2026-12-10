package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Servo test (2026-12-09, after the rebuild): at Play every servo goes to position 0.0 (one end of its travel).
 * Then move it by hand:
 *
 *   D-pad up / down   = +0.01 / -0.01 (hold = keeps going)
 *   A                 = back to 0.0
 *   X                 = next servo (when this test has more than one)
 *   hold LT + D-pad/A = ALL servos get the same change (only tests where triggerMovesAll() is true)
 *
 * Position 0.0 - 1.0 is the whole travel. Write the numbers you want into RoboConstants.
 * CAREFUL: at 0.0 the servo is at the END of its travel. If the part hits something there, press Stop.
 */
public abstract class JoJaServoTestBase extends OpMode {
    private static final double STEP = 0.01;
    private static final double REPEAT_AFTER_S = 0.4, REPEAT_EVERY_S = 0.05;

    private TelemetryManager panels;
    private Telemetry tele;
    private String[] labels;
    private Servo[] servos;
    private double[] pos;
    private int selected = 0;
    private final ElapsedTime holdTimer = new ElapsedTime(), repeatTimer = new ElapsedTime();
    private boolean pUp, pDown, pA, pX;

    /** Display names, e.g. "Left blocker (CH servo 1)". */
    protected abstract String[] labels();
    /** Hardware map names, same order as labels(). */
    protected abstract String[] names();
    /** RoboConstants values to show next to it, or null. */
    protected String saved(int i) { return null; }
    /** true = holding the left trigger makes the D-pad and A move ALL servos together (same change). */
    protected boolean triggerMovesAll() { return false; }
    /** Servo direction, same order as names(). */
    protected Servo.Direction direction(int i) { return Servo.Direction.FORWARD; }

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        labels = labels();
        String[] n = names();
        servos = new Servo[n.length];
        pos = new double[n.length];
        for (int i = 0; i < n.length; i++) {
            servos[i] = hardwareMap.get(Servo.class, n[i]);
            servos[i].setDirection(direction(i));
        }
        tele.addLine("HANDS CLEAR: at Play every servo here goes to 0.0 (one end of its travel).");
        panels.update(telemetry);
    }

    @Override
    public void start() {
        for (int i = 0; i < servos.length; i++) set(i, 0.0);
    }

    @Override
    public void loop() {
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean all = triggerMovesAll() && gamepad1.left_trigger > 0.5;
        if (gamepad1.x && !pX) selected = (selected + 1) % servos.length;
        if (gamepad1.a && !pA) {
            if (all) for (int i = 0; i < servos.length; i++) set(i, 0.0);
            else set(selected, 0.0);
        }

        // Press = one step. Hold = one step every REPEAT_EVERY_S after REPEAT_AFTER_S.
        if ((up && !pUp) || (down && !pDown)) {
            step(all, up ? STEP : -STEP);
            holdTimer.reset();
            repeatTimer.reset();
        } else if ((up || down) && holdTimer.seconds() > REPEAT_AFTER_S && repeatTimer.seconds() > REPEAT_EVERY_S) {
            step(all, up ? STEP : -STEP);
            repeatTimer.reset();
        }
        pUp = up; pDown = down; pA = gamepad1.a; pX = gamepad1.x;

        for (int i = 0; i < servos.length; i++) {
            String line = String.format("%.2f", pos[i]);
            String s = saved(i);
            if (s != null) line += "   (code: " + s + ")";
            tele.addData(((all || i == selected) && servos.length > 1 ? "> " : "") + labels[i], line);
        }
        tele.addLine("");
        tele.addLine("D-pad up / down = +/- 0.01 (hold = keeps going) | A = back to 0.0"
                + (servos.length > 1 ? " | X = next servo" : "")
                + (triggerMovesAll() ? " | HOLD LT = move BOTH together" : ""));
        panels.update(telemetry);
    }

    private void step(boolean all, double d) {
        if (all) for (int i = 0; i < servos.length; i++) set(i, pos[i] + d);
        else set(selected, pos[selected] + d);
    }

    private void set(int i, double p) {
        pos[i] = Math.round(Math.max(0.0, Math.min(1.0, p)) * 100.0) / 100.0;
        servos[i].setPosition(pos[i]);
    }
}
