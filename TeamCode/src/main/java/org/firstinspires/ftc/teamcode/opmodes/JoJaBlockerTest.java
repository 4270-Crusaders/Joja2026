package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RoboConstants;

/** Left + right blocker servos: both go to 0.0 at Play, X picks which one the D-pad moves, hold LT = both together. See JoJaServoTestBase. */
@TeleOp(name="JoJa Blocker Test", group="Test")
public class JoJaBlockerTest extends JoJaServoTestBase {
    @Override protected String[] labels() { return new String[]{"Left blocker (CH servo 1)", "Right blocker (EH servo 2)"}; }
    @Override protected String[] names() {
        return new String[]{RoboConstants.BLOCKER_LEFT_SERVO_NAME, RoboConstants.BLOCKER_RIGHT_SERVO_NAME};
    }
    @Override protected boolean triggerMovesAll() { return true; } // hold LT = both blockers move together
    @Override protected Servo.Direction direction(int i) {
        return i == 0 ? RoboConstants.BLOCKER_LEFT_DIRECTION : RoboConstants.BLOCKER_RIGHT_DIRECTION; // right = REVERSE
    }
    @Override protected String saved(int i) {
        return i == 0
                ? String.format("UP %.3f  DOWN %.3f", RoboConstants.LEFT_BLOCKER_UP_POS, RoboConstants.LEFT_BLOCKER_DOWN_POS)
                : String.format("UP %.3f  DOWN %.3f", RoboConstants.RIGHT_BLOCKER_UP_POS, RoboConstants.RIGHT_BlOCKER_DOWN_POS);
    }
}
