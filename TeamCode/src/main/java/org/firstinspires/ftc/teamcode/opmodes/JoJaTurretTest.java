package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;

/**
 * Turret test (2026-11-30): REV Smart Robot Servo in CONTINUOUS mode. The servo only gets a speed, so the angle
 * comes from the encoder. Where the turret is when you press Play = real 270 (TURRET_START_DEG, back), shown as 90. The wheels never drive.
 *
 * Shown angle: right = down to 0, left = up to 180. Past 180 it starts again from 0 (182 -> 2), below 0 it starts
 * again from 180 (-3 -> 177). The motor control uses the REAL angle (no jump), so it never spins around at 0 / 180.
 *
 *   A = go back to the start (real 270)              D-pad left / right = turn 5 deg left / right (per press)
 *   hold LB / RB = turn left / right slowly          B = STOP
 *
 * NO LIMITS: it can turn forever. Watch the wires.
 */
@TeleOp(name="JoJa Turret Test", group="Test")
public class JoJaTurretTest extends OpMode {
    private TelemetryManager panels;
    private Telemetry tele;
    private CRServoImplEx servo;
    private DcMotorEx encoder; // the indexer motor (CH M3): only its encoder port is read, it never gets power
    private final ElapsedTime goTimer = new ElapsedTime();
    private int zeroTicks = 0;
    private int lastTicks = 0, totalTicks = 0; // total rotated: left and right both add up
    private int moveStartTicks = 0;            // where the latest move started (a move ends after 0.5 s standing still)
    private final ElapsedTime stillTimer = new ElapsedTime();
    private boolean going = false; // driving itself to target
    private double target = RoboConstants.TURRET_START_DEG; // real angle, deg, + = left
    private double goStart = 0;    // how far from the target it was when the move started
    private final ElapsedTime atTargetTimer = new ElapsedTime();
    private String last = "-";
    private boolean pA, pLeft, pRight;

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        encoder = hardwareMap.get(DcMotorEx.class, RoboConstants.TURRET_ENCODER_MOTOR_NAME);
        encoder.setDirection(RoboConstants.INDEXER_DIRECTION);
        servo = hardwareMap.get(CRServoImplEx.class, RoboConstants.TURRET_SERVO_NAME);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500)); // REV Smart Robot Servo: 1500 us = stop
        tele.addLine("JoJa Turret Test. Line the turret up at the BACK (real 270, mark / pin, then take the pin out), then press Play.");
        panels.update(telemetry);
    }

    @Override
    public void start() {
        zeroTicks = encoder.getCurrentPosition();
        servo.setPower(0);
    }

    @Override
    public void loop() {
        int ticks = encoder.getCurrentPosition() - zeroTicks;
        if (Math.abs(ticks - lastTicks) >= 4) { // < 4 = jitter
            if (stillTimer.seconds() > 0.5) moveStartTicks = lastTicks; // was standing still: a new move starts
            stillTimer.reset();
            totalTicks += Math.abs(ticks - lastTicks);
            lastTicks = ticks;
        }
        double moved = RoboConstants.TURRET_ENCODER_SIGN * (lastTicks - moveStartTicks) * 360.0 / RoboConstants.TURRET_TICKS_PER_REV;
        double angle = RoboConstants.TURRET_START_DEG + RoboConstants.TURRET_ENCODER_SIGN * ticks * 360.0 / RoboConstants.TURRET_TICKS_PER_REV; // + = left

        // Not driving itself and it moved (LB / RB, by hand): the next 5 deg counts from where it really is
        if (!going && Math.abs(angle - target) > 3) target = angle;
        double step = RoboConstants.TURRET_STEP_DEG;
        if (gamepad1.a && !pA) goTo(RoboConstants.TURRET_START_DEG, angle);
        if (gamepad1.dpad_left && !pLeft) goTo(target + step, angle);
        if (gamepad1.dpad_right && !pRight) goTo(target - step, angle);
        pA = gamepad1.a; pLeft = gamepad1.dpad_left; pRight = gamepad1.dpad_right;

        double power = 0; // + = left
        if (gamepad1.b) { going = false; last = "STOP"; }
        else if (gamepad1.left_bumper)  { going = false; power = RoboConstants.TURRET_TEST_SLOW_POWER; }
        else if (gamepad1.right_bumper) { going = false; power = -RoboConstants.TURRET_TEST_SLOW_POWER; }
        else if (going) power = drive(angle);
        if (!going && Math.abs(power) > 0) target = angle;
        servo.setPower(RoboConstants.TURRET_SERVO_SIGN * power);

        tele.addData("Turret angle (0 - 180)", String.format("%.1f deg", wrap180(angle)));
        tele.addData("Real angle (no wrap)", String.format("%.1f deg", angle));
        tele.addData("Target angle", String.format("%.1f deg", wrap180(target)));
        tele.addData("ANGLE MOVED (last move)", String.format("%.1f deg %s", Math.abs(moved),
                moved > 0 ? "LEFT" : moved < 0 ? "RIGHT" : ""));
        tele.addData("Rotations (+ = left)", String.format("%.2f turns", (angle - RoboConstants.TURRET_START_DEG) / 360.0));
        tele.addData("Total rotated (left + right)", String.format("%.1f deg = %.2f turns",
                totalTicks * 360.0 / RoboConstants.TURRET_TICKS_PER_REV, totalTicks / RoboConstants.TURRET_TICKS_PER_REV));
        tele.addData("Encoder ticks (90 deg = 2048)", ticks);
        tele.addData("Servo power (+ = left)", String.format("%.2f", power));
        tele.addData("Last", last);
        tele.addLine("");
        tele.addLine("A = go to start (270) | D-pad L/R = 5 deg | LB/RB = slow turn | B = STOP");
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        if (servo != null) servo.setPower(0);
    }

    /** Real angle to the 0 - 180 angle: 182 -> 2, -3 -> 177. Exactly 0 and exactly 180 stay. */
    private static double wrap180(double deg) {
        while (deg > 180) deg -= 180;
        while (deg < 0) deg += 180;
        return deg;
    }

    private void goTo(double deg, double angle) {
        target = deg;
        going = true;
        goStart = Math.abs(target - angle);
        goTimer.reset();
        atTargetTimer.reset();
        last = String.format("going to %.1f", wrap180(target));
    }

    /** Power toward the target. Gives up if it gets farther away (a SIGN is wrong) or the encoder doesn't move for 1 s. */
    private double drive(double angle) {
        double err = target - angle;
        if (Math.abs(err) <= RoboConstants.TURRET_TOLERANCE_DEG) {
            if (atTargetTimer.seconds() > 0.2) { going = false; last = String.format("at %.1f", wrap180(target)); }
            return 0; // stays here 0.2 s before it's done, so a coast past the target gets corrected
        }
        atTargetTimer.reset();
        String fail = null;
        if (Math.abs(err) > goStart + 15) fail = "wrong way. Check TURRET_ENCODER_SIGN / SERVO_SIGN";
        else if (goTimer.seconds() > 1 && stillTimer.seconds() > 1) fail = "not moving. Check the encoder cable / TURRET_MIN_POWER";
        else if (goTimer.seconds() > 8) fail = "took over 8 s";
        if (fail != null) { going = false; target = angle; last = "STOPPED: " + fail; return 0; }
        double mag = Math.min(RoboConstants.TURRET_TEST_POWER,
                Math.max(RoboConstants.TURRET_MIN_POWER, RoboConstants.TURRET_KP * Math.abs(err)));
        return Math.signum(err) * mag;
    }
}
