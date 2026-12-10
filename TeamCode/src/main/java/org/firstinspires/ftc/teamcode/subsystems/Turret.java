package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;

/**
 * Turret (rewritten 2026-12-09). Continuous servo + encoder on the turret.
 *
 * ACTUAL angle = how far the turret has turned from 0 (from the encoder, + = left). 0 = where it was at Play,
 *                or where it was when zeroHere() was last called (Y in JoJa Tele).
 * REAL angle   = ACTUAL mod 360, so always 0 - 360.
 *
 * Aim: theta = inverse tangent of (target y - robot y) / (target x - robot x)   (atan2: right in all 4 directions)
 *      turret angle = (theta - robot heading - TURRET_ZERO_FACES_DEG) mod 360
 * The turret is driven to that angle inside 0 - 360 (one turn, so the wires never wind up more than one turn).
 * No error bound: it always pushes toward the target (power = TURRET_KP * error).
 */
public class Turret {
    private final CRServoImplEx servo; // null = not in the configuration
    private final DcMotorEx encoder;
    private final Telemetry tele;
    private int zeroTicks = 0;
    private double actual = 0, target = 0, power = 0, thetaDeg = 0;

    public Turret(HardwareMap hMap, Telemetry tele) {
        this.tele = tele;
        encoder = hMap.get(DcMotorEx.class, RoboConstants.TURRET_ENCODER_MOTOR_NAME);
        servo = hMap.tryGet(CRServoImplEx.class, RoboConstants.TURRET_SERVO_NAME);
        if (servo != null) servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
    }

    /** Where the turret is right now = 0 deg. */
    public void zeroHere() {
        zeroTicks = encoder.getCurrentPosition();
        actual = 0;
        target = 0;
    }

    /** Turn to this ACTUAL angle and stay there (D-pad straightening before Y). */
    public void holdActual(double deg) {
        read();
        target = deg;
        drive();
    }

    /** Point at the target (tx, ty). Same map as the robot pose. */
    public void aimAt(Pose p, double tx, double ty) {
        read();
        thetaDeg = Math.toDegrees(Math.atan2(ty - p.y(), tx - p.x()));
        target = mod360(thetaDeg - Math.toDegrees(p.heading()) - RoboConstants.TURRET_ZERO_FACES_DEG);
        drive();
    }

    private void read() {
        actual = RoboConstants.TURRET_ENCODER_SIGN * (encoder.getCurrentPosition() - zeroTicks)
                * 360.0 / RoboConstants.TURRET_TICKS_PER_REV;
    }

    private void drive() {
        power = RoboConstants.TURRET_KP * (target - actual);
        power = Math.max(-RoboConstants.TURRET_MAX_POWER, Math.min(RoboConstants.TURRET_MAX_POWER, power));
        if (servo != null) servo.setPower(RoboConstants.TURRET_SERVO_SIGN * power);
    }

    public double getActual() { return actual; }

    public void stop() {
        power = 0;
        if (servo != null) servo.setPower(0);
    }

    public void telemetry() {
        if (servo == null) {
            tele.addLine("TURRET: no Continuous Rotation Servo named \"turret\" in the configuration");
            return;
        }
        tele.addData("Turret real angle (actual mod 360)", String.format("%.1f  (actual %.1f)", mod360(actual), actual));
        tele.addData("Turret target", String.format("%.1f  (theta %.1f)", target, thetaDeg));
        tele.addData("Turret power", String.format("%.2f", power));
    }

    public static double mod360(double deg) { return ((deg % 360) + 360) % 360; }
}
