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
 *      turret angle = (theta - robot heading - TURRET_ZERO_FACES_DEG + TURRET_TELE_HOME_DEG) mod 360
 * Shortest way (2026-12-10): two mod values are compared,
 *      LEFT  turn = (wanted - real) mod 360      RIGHT turn = (real - wanted) mod 360
 * and the turret turns the SMALLER one (never more than 180). ACTUAL can go past 360 or below 0 (more than one
 * turn), so watch the wires.
 * No error bound: it always pushes toward the target (power = TURRET_KP * error).
 */
public class Turret {
    private final CRServoImplEx servo; // null = not in the configuration
    private final DcMotorEx encoder;
    private final Telemetry tele;
    private int zeroTicks = 0;
    private double offsetDeg = 0; // the angle at zeroTicks (setAngleHere)
    private double actual = 0, target = 0, power = 0, thetaDeg = 0, leftTurnDeg = 0, rightTurnDeg = 0, aimOffsetDeg = 0;

    public Turret(HardwareMap hMap, Telemetry tele) {
        this.tele = tele;
        encoder = hMap.get(DcMotorEx.class, RoboConstants.TURRET_ENCODER_MOTOR_NAME);
        servo = hMap.tryGet(CRServoImplEx.class, RoboConstants.TURRET_SERVO_NAME);
        if (servo != null) servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
    }

    /** Where the turret is right now = 0 deg. */
    public void zeroHere() { setAngleHere(0); }

    /** Where the turret is right now = this angle (JoJa Tele: 270 at Play, 90 at Y). */
    public void setAngleHere(double deg) {
        zeroTicks = encoder.getCurrentPosition();
        offsetDeg = deg;
        actual = deg;
        target = deg;
    }

    /** Turn to this ACTUAL angle and stay there (D-pad straightening before Y). */
    public void holdActual(double deg) {
        read();
        target = deg;
        drive();
    }

    private void setShortestTargetFromReal(double desiredRealDeg){
        double currentReal = mod360(actual);
        double desiredReal = mod360(desiredRealDeg);
        leftTurnDeg = mod360(desiredReal - currentReal);
        rightTurnDeg = mod360(currentReal - desiredReal);

        if (leftTurnDeg <= rightTurnDeg){
            target = actual + leftTurnDeg;
        } else{
            target = actual - rightTurnDeg;
        }
    }


    /** Point at the target (tx, ty). Same map as the robot pose. */
    public void aimAt(Pose p, double tx, double ty) { aimAt(p, tx, ty, 0.0); }

    /** Same, turned extraLeftDeg further (+ = more to the LEFT, - = more to the RIGHT) than the real angle. */
    public void aimAt(Pose p, double tx, double ty, double extraLeftDeg) {
        read();
        aimOffsetDeg = extraLeftDeg;
        thetaDeg = Math.toDegrees(Math.atan2(ty - p.y(), tx - p.x()));
        double desiredReal = mod360(thetaDeg - Math.toDegrees(p.heading()) - RoboConstants.TURRET_ZERO_FACES_DEG
                + RoboConstants.TURRET_TELE_HOME_DEG   // at HOME the turret faces TURRET_ZERO_FACES_DEG
                + extraLeftDeg);
        setShortestTargetFromReal(desiredReal);
        drive();
    }

    private void read() {
        actual = offsetDeg + RoboConstants.TURRET_ENCODER_SIGN * (encoder.getCurrentPosition() - zeroTicks)
                * 360.0 / RoboConstants.TURRET_TICKS_PER_REV;
    }

    private void drive() {
        power = RoboConstants.TURRET_KP * (target - actual);
        power = Math.max(-RoboConstants.TURRET_MAX_POWER, Math.min(RoboConstants.TURRET_MAX_POWER, power));
        if (!RoboConstants.TURRET_ENABLED) power = 0; // turret disabled in code (RoboConstants.TURRET_ENABLED)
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
        if (!RoboConstants.TURRET_ENABLED) tele.addLine("TURRET DISABLED (RoboConstants.TURRET_ENABLED = false)");
        tele.addData("Turret real angle (actual mod 360)", String.format("%.1f  (actual %.1f)", mod360(actual), actual));
        tele.addData("Turret target", String.format("%.1f  (theta %.1f, offset %+.1f = %s)", target, thetaDeg, aimOffsetDeg,
                aimOffsetDeg > 0 ? "more LEFT" : aimOffsetDeg < 0 ? "more RIGHT" : "none"));
        tele.addData("Turret left / right turn", String.format("%.1f / %.1f  -> %s", leftTurnDeg, rightTurnDeg,
                leftTurnDeg <= rightTurnDeg ? "LEFT" : "RIGHT"));
        tele.addData("Turret power", String.format("%.2f", power));
    }

    public static double mod360(double deg) { return ((deg % 360) + 360) % 360; }
}
