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
 * Ball stopper: a single positional servo that blocks balls from reaching the flywheel.
 * The OpMode decides when to open or close it (gated on the Flywheel being AT_SPEED);
 * this class only stores the requested state and writes the servo in periodic().
 */
public class Stopper extends SubsystemBase {

    public enum State {
        CLOSED,
        OPEN
    }

    Telemetry telemetry;
    private final Servo stopper;
    private State state = State.CLOSED;
    private final ElapsedTime openTimer = new ElapsedTime(); // since open() was called (for isFullyOpen)

    public Stopper(final HardwareMap hMap, final String servoName, Telemetry telemetry) {
        this.telemetry = telemetry;
        stopper = hMap.get(Servo.class, servoName);
        stopper.setDirection(RoboConstants.STOPPER_DIRECTION);
        // Hold the preloads from init: command CLOSED right away (same as the reference Indexer).
        stopper.setPosition(RoboConstants.STOPPER_CLOSED_POS);
        RobotLog.i("[Stopper] Initialized.");
    }

    public void open() {
        if (state != State.OPEN) openTimer.reset(); // starts opening now
        state = State.OPEN;
    }

    public void close() {
        state = State.CLOSED;
    }

    /**
     * true once the stopper has had STOPPER_OPEN_TIME_S to swing all the way open (2026-11-17).
     * The OpMode starts the indexer only then, so balls never hit a half-open stopper.
     */
    public boolean isFullyOpen() {
        return state == State.OPEN && openTimer.seconds() >= RoboConstants.STOPPER_OPEN_TIME_S;
    }

    public State getState() {
        return state;
    }

    public boolean isOpen() {
        return state == State.OPEN;
    }

    private double getTargetPosition() {
        return state == State.OPEN ? RoboConstants.STOPPER_OPEN_POS : RoboConstants.STOPPER_CLOSED_POS;
    }

    @Override
    public void periodic() {
        double target = getTargetPosition();
        stopper.setPosition(target);

        if (!LoopTimer.telemetryNow()) return; // telemetry only every TELEMETRY_PERIOD_MS
        telemetry.addLine("====== Stopper ======");
        telemetry.addData("Stopper/State", state);
        telemetry.addData("Stopper/TargetPos", target);
        telemetry.addData("Stopper/ServoPos", stopper.getPosition());
    }
}
