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
 * comes from the encoder. Where the turret is when you press Play = 0 deg. The wheels never drive.
 *
 *   hold D-pad left / right = turn left / right      hold LB / RB = same, slower
 *   A = go to 0 deg (any other button above, or B, cancels it)
 *   Y = this is 0 deg (total rotated too)            B = STOP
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
    private boolean going = false; // A: driving itself to 0
    private double goStart = 0;    // how far from 0 it was when A was pressed
    private String last = "-";
    private boolean pA, pY;

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        encoder = hardwareMap.get(DcMotorEx.class, RoboConstants.TURRET_ENCODER_MOTOR_NAME);
        encoder.setDirection(RoboConstants.INDEXER_DIRECTION);
        servo = hardwareMap.get(CRServoImplEx.class, RoboConstants.TURRET_SERVO_NAME);
        servo.setPwmRange(new PwmControl.PwmRange(500, 2500)); // REV Smart Robot Servo: 1500 us = stop
        tele.addLine("JoJa Turret Test. Point the turret at 0 deg by hand, then press Play.");
        panels.update(telemetry);
    }

    @Override
    public void start() {
        zeroTicks = encoder.getCurrentPosition();
        servo.setPower(0);
    }

    @Override
    public void loop() {
        if (gamepad1.y && !pY) { zeroTicks = encoder.getCurrentPosition(); going = false; last = "0 deg is here"; lastTicks = 0; totalTicks = 0; moveStartTicks = 0; }
        int ticks = encoder.getCurrentPosition() - zeroTicks;
        if (Math.abs(ticks - lastTicks) >= 4) { // < 4 = jitter
            if (stillTimer.seconds() > 0.5) moveStartTicks = lastTicks; // was standing still: a new move starts
            stillTimer.reset();
            totalTicks += Math.abs(ticks - lastTicks);
            lastTicks = ticks;
        }
        double moved = RoboConstants.TURRET_ENCODER_SIGN * (lastTicks - moveStartTicks) * 360.0 / RoboConstants.TURRET_TICKS_PER_REV;
        double angle = RoboConstants.TURRET_ENCODER_SIGN * ticks * 360.0 / RoboConstants.TURRET_TICKS_PER_REV; // + = left

        if (gamepad1.a && !pA) { going = true; goStart = Math.abs(angle); goTimer.reset(); last = "going to 0"; }
        pA = gamepad1.a; pY = gamepad1.y;

        double power = 0; // + = left
        if (gamepad1.b) { going = false; last = "STOP"; }
        else if (gamepad1.dpad_left)    { going = false; power = RoboConstants.TURRET_TEST_POWER; }
        else if (gamepad1.dpad_right)   { going = false; power = -RoboConstants.TURRET_TEST_POWER; }
        else if (gamepad1.left_bumper)  { going = false; power = RoboConstants.TURRET_TEST_SLOW_POWER; }
        else if (gamepad1.right_bumper) { going = false; power = -RoboConstants.TURRET_TEST_SLOW_POWER; }
        else if (going) power = goToZero(angle);
        servo.setPower(RoboConstants.TURRET_SERVO_SIGN * power);

        tele.addData("Turret angle (+ = left)", String.format("%.1f deg", angle));
        tele.addData("ANGLE MOVED (last move)", String.format("%.1f deg %s", Math.abs(moved),
                moved > 0 ? "LEFT" : moved < 0 ? "RIGHT" : ""));
        tele.addData("Rotations (+ = left)", String.format("%.2f turns", angle / 360.0));
        tele.addData("Total rotated (left + right)", String.format("%.1f deg = %.2f turns",
                totalTicks * 360.0 / RoboConstants.TURRET_TICKS_PER_REV, totalTicks / RoboConstants.TURRET_TICKS_PER_REV));
        tele.addData("Encoder ticks (90 deg = 2048)", ticks);
        tele.addData("Servo power (+ = left)", String.format("%.2f", power));
        tele.addData("Last", last);
        tele.addLine("");
        tele.addLine("D-pad L/R = turn | LB/RB = slow");
        tele.addLine("A = go to 0 | Y = 0 is here | B = STOP");
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        if (servo != null) servo.setPower(0);
    }

    /** Power toward 0 deg. Gives up if it gets farther away (a SIGN is wrong) or takes over 4 s (encoder not read / stuck). */
    private double goToZero(double angle) {
        if (Math.abs(angle) <= RoboConstants.TURRET_TOLERANCE_DEG) { going = false; last = "at 0"; return 0; }
        if (Math.abs(angle) > goStart + 15) { going = false; last = "STOPPED: wrong way. Check TURRET_ENCODER_SIGN / SERVO_SIGN"; return 0; }
        if (goTimer.seconds() > 4) { going = false; last = "STOPPED: took over 4 s. Check the encoder cable / TURRET_MIN_POWER"; return 0; }
        double mag = Math.min(RoboConstants.TURRET_TEST_POWER,
                Math.max(RoboConstants.TURRET_MIN_POWER, RoboConstants.TURRET_KP * Math.abs(angle)));
        return -Math.signum(angle) * mag;
    }
}
