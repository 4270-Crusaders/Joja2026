package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RoboConstants;

/** Left + right match loader servos: both go to 0.0 at Play, X picks which one the D-pad moves. See JoJaServoTestBase. */
@TeleOp(name="JoJa Match Loader Test", group="Test")
public class JoJaMatchLoaderTest extends JoJaServoTestBase {
    @Override protected String[] labels() { return new String[]{"Left match loader (CH servo 2)", "Right match loader (EH servo 0)"}; }
    @Override protected String[] names() { return new String[]{RoboConstants.MATCH_LOADER_LEFT_SERVO_NAME, RoboConstants.MATCH_LOADER_SERVO_NAME}; }
    @Override protected String saved(int i) {
        if (i == 0) return null; // left: not measured yet
        return String.format("UP %.3f  MIDDLE %.3f  DOWN %.3f", RoboConstants.MATCH_LOADER_UP_POS,
                RoboConstants.MATCH_LOADER_MIDDLE_POS, RoboConstants.MATCH_LOADER_DOWN_POS);
    }
}
