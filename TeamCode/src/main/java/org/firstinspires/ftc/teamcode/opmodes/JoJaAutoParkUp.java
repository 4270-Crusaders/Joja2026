package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * From AutoPath/Park-up.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-22.
 *   Park -> drive to the park spot (turning 90 -> 180 deg), everything off, stay there
 */
@Autonomous(name="JoJa Park-up", group="Pedro")
public class JoJaAutoParkUp extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        return pose(10.26, 132.48, 90);
    }

    @Override
    protected void buildSteps() {
        path("Park", Then.PARK, linear(90, 180),
                pt(10.47, 121.42));
    }
}
