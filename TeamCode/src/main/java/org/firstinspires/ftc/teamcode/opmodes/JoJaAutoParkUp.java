package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * From AutoPath/Park-up.pp.json (RED numbers; BLUE is flipped automatically). 2026-12-12.
 *   Park -> drive to the park spot (heading stays 270 deg), everything off, stay there
 */
@Autonomous(name="JoJa Park-up", group="Pedro")
public class JoJaAutoParkUp extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        // The visualizer start says 90 deg, but Park is drawn at 270 deg, so the robot is placed at 270.
        return pose(9.22, 132.90, 270);
    }

    @Override
    protected void buildSteps() {
        path("Park", Then.PARK, constant(270),
                pt(9.43, 119.54));
    }
}
