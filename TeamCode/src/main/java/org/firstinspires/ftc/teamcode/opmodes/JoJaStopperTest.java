package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RoboConstants;

/** Stopper servo (CH servo 0): goes to 0.0 at Play, then D-pad up / down. See JoJaServoTestBase. */
@TeleOp(name="JoJa Stopper Test", group="Test")
public class JoJaStopperTest extends JoJaServoTestBase {
    @Override protected String[] labels() { return new String[]{"Stopper (CH servo 0)"}; }
    @Override protected String[] names() { return new String[]{RoboConstants.STOPPER_SERVO_NAME}; }
    @Override protected String saved(int i) {
        return String.format("OPEN %.3f  CLOSED %.3f", RoboConstants.STOPPER_OPEN_POS, RoboConstants.STOPPER_CLOSED_POS);
    }
}
