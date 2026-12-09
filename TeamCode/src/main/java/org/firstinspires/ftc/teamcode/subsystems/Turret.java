package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;

/**
 * Turret (2026-12-01): always points at the target, the robot itself doesn't turn. Continuous servo + encoder.
 *
 * REAL angle (90 = front, 270 = back): 270 = where it's placed before the match (TURRET_START_DEG), left = up, right = down. The motor uses this,
 * because 182 and 2 are opposite directions. SHOWN angle: 0 - 180 (182 is shown as 2, -3 as 177).
 *
 * Aims only in these cases (robot heading), otherwise goes to TURRET_PARK_DEG (270):
 *   target 1 zone:  100-260 GENERAL   280-350 SPECIAL
 *   target 2 zone:  100-260 SPECIAL   280-350 GENERAL
 */
public class Turret {
    // Encoder count at the start angle (270, back). static = auto sets it and TeleOp keeps it
    private static int startTicks;
    private static boolean startSet = false;

    private final CRServoImplEx servo; // null = not in the configuration
    private final DcMotorEx encoder;
    private final Telemetry tele;

    private boolean enabled = true;
    private String fault = null;
    private double angle, target;
    private boolean aiming = false;
    private String mode = "PARK";
    private double checkAngle, checkSign = 0; // safety: where the turret was when the power last changed direction
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime rateTimer = new ElapsedTime();
    private double lastHeading = Double.NaN, robotRateDegS = 0; // how fast the robot turns (+ = left)

    public Turret(HardwareMap hMap, Telemetry tele) {
        this.tele = tele;
        encoder = hMap.get(DcMotorEx.class, RoboConstants.TURRET_ENCODER_MOTOR_NAME);
        servo = hMap.tryGet(CRServoImplEx.class, RoboConstants.TURRET_SERVO_NAME);
        if (servo != null) servo.setPwmRange(new PwmControl.PwmRange(500, 2500));
    }

    /** "The turret is at the start angle (270, back) right now." Auto calls this at Play. */
    public static void setStartHere(HardwareMap hMap) {
        startTicks = hMap.get(DcMotorEx.class, RoboConstants.TURRET_ENCODER_MOTOR_NAME).getCurrentPosition();
        startSet = true;
    }

    /**
     * TeleOp at Play. afterAuto = an auto ran just before: keep its start (the turret has moved since).
     * Otherwise the turret was lined up at the back for this TeleOp: where it is now = 270.
     */
    public void start(HardwareMap hMap, boolean afterAuto) {
        if (!afterAuto || !startSet) setStartHere(hMap);
        resetCheck();
    }

    public void toggle() {
        enabled = fault == null ? !enabled : true; // after a fault: one press = try again
        fault = null;
        resetCheck();
    }

    public void resetCheck() {
        checkSign = 0;
        moveTimer.reset();
    }

    /** Call every loop. zone = 1 or 2 (which target). */
    public void aim(Pose p, int zone) {
        readAngle();
        // Robot turn rate, smoothed over ~0.05 s
        double dt = Math.max(0.002, rateTimer.seconds());
        rateTimer.reset();
        double hDeg = Math.toDegrees(p.heading());
        if (!Double.isNaN(lastHeading) && dt < 0.2) {
            double rate = Math.IEEEremainder(hDeg - lastHeading, 360) / dt;
            robotRateDegS += dt / (0.05 + dt) * (rate - robotRateDegS);
        }
        lastHeading = hDeg;
        double heading = mod360(Math.toDegrees(p.heading()));
        // Already aiming: the edges are a little wider, so it doesn't jump between aim and 270 at exactly 100, 260, ...
        double w = aiming ? RoboConstants.TURRET_CASE_EDGE_DEG : 0;
        boolean a = heading >= RoboConstants.TURRET_CASE_A_MIN - w && heading <= RoboConstants.TURRET_CASE_A_MAX + w;
        boolean b = heading >= RoboConstants.TURRET_CASE_B_MIN - w && heading <= RoboConstants.TURRET_CASE_B_MAX + w;
        aiming = a || b;
        mode = !aiming ? "PARK" : (zone == 1) == a ? "GENERAL" : "SPECIAL";

        double want = RoboConstants.TURRET_PARK_DEG;
        if (aiming) {
            double h = p.heading(), ox = RoboConstants.TURRET_X_OFFSET_IN, oy = RoboConstants.TURRET_Y_OFFSET_IN;
            double x = p.x() + ox * Math.cos(h) - oy * Math.sin(h);
            double y = p.y() + ox * Math.sin(h) + oy * Math.cos(h);
            double tx = zone == 1 ? RoboConstants.AIM_TARGET1_X : RoboConstants.AIM_TARGET2_X;
            double ty = zone == 1 ? RoboConstants.AIM_TARGET1_Y : RoboConstants.AIM_TARGET2_Y;
            want = RoboConstants.TURRET_START_DEG - RoboConstants.TURRET_START_FACES_DEG
                    + Math.toDegrees(Math.atan2(ty - y, tx - x) - h);
        }
        target = reachable(want, angle);
        // Turn with the robot: robot turns left -> turret turns right at the same rate (only while aiming)
        move(aiming ? -RoboConstants.TURRET_TURN_FF_GAIN * robotRateDegS / RoboConstants.TURRET_FULL_SPEED_DEG_S : 0);
    }

    /** Autos, and TeleOp before Y: call every loop. Goes to exactly this REAL angle (never past the wire limits) and stays there. */
    public void hold(double deg) {
        readAngle();
        mode = "HOLD";
        target = Math.max(RoboConstants.TURRET_MIN_DEG, Math.min(RoboConstants.TURRET_MAX_DEG, deg));
        lastHeading = Double.NaN; // aim() starts its turn-rate measurement fresh
        move(0);
    }

    /** Real angle right now (reads the encoder). */
    public double readAngleNow() {
        readAngle();
        return angle;
    }

    /** Is the turret really at this angle (within 3 deg)? false after a safety stop / wire limit if it never got there. */
    public boolean isAt(double deg) { return Math.abs(angle - deg) <= 3; }

    private void readAngle() {
        angle = RoboConstants.TURRET_START_DEG + RoboConstants.TURRET_ENCODER_SIGN
                * (encoder.getCurrentPosition() - startTicks) * 360.0 / RoboConstants.TURRET_TICKS_PER_REV;
    }

    /** Same direction as want, inside the wire limits, and the shortest way there from where the turret is. */
    private static double reachable(double want, double from) {
        double lo = RoboConstants.TURRET_MIN_DEG, hi = RoboConstants.TURRET_MAX_DEG;
        double near = from + Math.IEEEremainder(want - from, 360);
        double best = Double.NaN;
        for (int k = -2; k <= 2; k++) {
            double c = near + 360 * k;
            if (c >= lo && c <= hi && (Double.isNaN(best) || Math.abs(c - from) < Math.abs(best - from))) best = c;
        }
        return Double.isNaN(best) ? Math.max(lo, Math.min(hi, near)) : best;
    }

    /** ff = extra power from the robot turning (turn with the robot), added to the push toward the target. */
    private void move(double ff) {
        double err = target - angle;
        double power = 0;
        if (enabled && fault == null) {
            if (Math.abs(err) > RoboConstants.TURRET_TOLERANCE_DEG)
                power = Math.signum(err) * Math.max(RoboConstants.TURRET_MIN_POWER, RoboConstants.TURRET_KP * Math.abs(err));
            // ff can't push past a wire limit
            if ((ff > 0 && angle >= RoboConstants.TURRET_MAX_DEG) || (ff < 0 && angle <= RoboConstants.TURRET_MIN_DEG)) ff = 0;
            power = Math.max(-RoboConstants.TURRET_MAX_POWER, Math.min(RoboConstants.TURRET_MAX_POWER, power + ff));
            if (Math.abs(power) < 0.02) power = 0;
        }

        // Safety: turning the wrong way, or not turning at all = OFF
        if (power == 0 || Math.signum(power) != checkSign) {
            checkSign = Math.signum(power);
            checkAngle = angle;
            moveTimer.reset();
        } else {
            double went = (angle - checkAngle) * checkSign; // + = the right way
            if (went < -25) fault = "WRONG WAY: check TURRET_ENCODER_SIGN / SERVO_SIGN";
            else if (went > 2 || Math.abs(err) <= 15) {
                if (went > 2) checkAngle = angle;
                moveTimer.reset();
            } else if (moveTimer.seconds() > 0.7) fault = "NOT MOVING: check encoder cable / wires / jam";
            if (fault != null) power = 0;
        }
        if (servo != null) servo.setPower(RoboConstants.TURRET_SERVO_SIGN * power);
    }

    public void stop() {
        if (servo != null) servo.setPower(0);
    }

    public void telemetry() {
        if (servo == null) {
            tele.addLine("TURRET: no Continuous Rotation Servo named \"turret\" in the configuration");
            return;
        }
        String state = mode.equals("HOLD") ? String.format("HOLD  %s", isAt(target) ? "there" : "turning") : mode + (!aiming ? String.format("  going to %.0f", RoboConstants.TURRET_PARK_DEG)
                : Math.abs(target - angle) <= 3 ? "  AIMED" : "  turning");
        tele.addData("Turret (D-pad left = on/off)", fault != null ? "STOPPED " + fault : !enabled ? "OFF" : state);
        tele.addData("Turret angle (real)", String.format("%.1f  (%.1f)", wrap180(angle), angle));
        tele.addData("Turret target (real)", String.format("%.1f  (%.1f)", wrap180(target), target));
    }

    /** Real angle to the 0 - 180 angle: 182 to 2, -3 to 177. Exactly 0 and exactly 180 stay. */
    private static double wrap180(double deg) {
        while (deg > 180) deg -= 180;
        while (deg < 0) deg += 180;
        return deg;
    }

    private static double mod360(double d) { return ((d % 360) + 360) % 360; }
}
