package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.utils.LoopTimer;

/**
 * Blockers (2026-12-09): two positional servos, left (CH servo 1) and right (EH servo 2), that go UP to block
 * defense from other robots. The right servo is REVERSED (it's mounted mirrored), so a bigger number moves both
 * blockers the same way. Each one has its own UP / DOWN position in RoboConstants (LEFT_/RIGHT_BLOCKER_..._POS).
 * The OpMode calls up() / down() / toggle(); this class writes the servos in periodic(). Starts DOWN.
 * They move SLOWLY: BLOCKER_SPEED_PER_S (servo position per second). Lower = slower.
 */
public class Blocker extends SubsystemBase {

    public enum State {
        DOWN,
        UP
    }

    Telemetry telemetry;
    private final Servo left, right;
    private State state = State.DOWN;
    // Slow move (2026-12-10): the servos are sent a position that walks toward the target at BLOCKER_SPEED_PER_S,
    // instead of jumping straight there. NaN = nothing sent yet (the first periodic() goes straight to DOWN).
    private double lPos = Double.NaN, rPos = Double.NaN;
    private final ElapsedTime dtTimer = new ElapsedTime();

    public Blocker(final HardwareMap hMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        left = hMap.get(Servo.class, RoboConstants.BLOCKER_LEFT_SERVO_NAME);
        right = hMap.get(Servo.class, RoboConstants.BLOCKER_RIGHT_SERVO_NAME);
        left.setDirection(RoboConstants.BLOCKER_LEFT_DIRECTION);
        right.setDirection(RoboConstants.BLOCKER_RIGHT_DIRECTION);
        // Nothing is commanded until the first periodic(), so the blockers don't move at init.
        RobotLog.i("[Blocker] Initialized.");
    }

    public void up() { state = State.UP; }

    public void down() { state = State.DOWN; }

    public void toggle() { state = (state == State.UP) ? State.DOWN : State.UP; }

    public State getState() { return state; }

    public boolean isUp() { return state == State.UP; }

    // Each blocker has its own UP / DOWN number (RoboConstants), so both can sit at the same height.
    private double leftTarget() {
        return state == State.UP ? RoboConstants.LEFT_BLOCKER_UP_POS : RoboConstants.LEFT_BLOCKER_DOWN_POS;
    }

    private double rightTarget() {
        return state == State.UP ? RoboConstants.RIGHT_BLOCKER_UP_POS : RoboConstants.RIGHT_BlOCKER_DOWN_POS;
    }

    @Override
    public void periodic() {
        double l = leftTarget(), r = rightTarget();
        double maxStep = RoboConstants.BLOCKER_SPEED_PER_S * Math.min(dtTimer.seconds(), 0.1); // cap: no jump after a slow loop
        dtTimer.reset();
        if (Double.isNaN(lPos)) { lPos = l; rPos = r; } // first loop: go straight to the start (DOWN) position
        else { lPos = stepToward(lPos, l, maxStep); rPos = stepToward(rPos, r, maxStep); }
        left.setPosition(lPos);
        right.setPosition(rPos);

        if (!LoopTimer.telemetryNow()) return; // telemetry only every TELEMETRY_PERIOD_MS
        telemetry.addLine("====== Blocker ======");
        telemetry.addData("Blocker/State", state);
        telemetry.addData("Blocker/Left target", l);
        telemetry.addData("Blocker/Right target", r);
        telemetry.addData("Blocker/Left now", "%.3f", lPos);
        telemetry.addData("Blocker/Right now", "%.3f", rPos);
    }

    /** Move pos toward target by at most maxStep. */
    private static double stepToward(double pos, double target, double maxStep) {
        if (RoboConstants.BLOCKER_SPEED_PER_S <= 0) return target; // 0 = full speed (no slowing)
        double d = target - pos;
        return Math.abs(d) <= maxStep ? target : pos + Math.signum(d) * maxStep;
    }
}
