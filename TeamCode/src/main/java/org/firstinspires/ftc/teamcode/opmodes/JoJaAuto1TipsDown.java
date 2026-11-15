package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * From AutoPath/1tips-DOWN.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-14.
 * Each path's NAME is what the robot does (see JoJaPedroAuto.Then).
 */
@Autonomous(name="JoJa 1tips-DOWN", group="Pedro")
public class JoJaAuto1TipsDown extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        return pose(55.50, 8.28, 90);
    }

    @Override
    protected void buildSteps() {
        path("Shoot1", Then.SHOOT, constant(90),
                pt(58.08, 17.75));

        // Garden (bottom-left), no match loader
        path("Garden", Then.NOTHING, constant(90),
                pt(10.14, 18.40));
        // drive in, then intake + indexer 3 s
        path("Garden-intake", Then.INTAKE_AFTER, constant(90),
                pt(9.21, 10.37));
        // no name: just drive out
        path("", Then.NOTHING, constant(90),
                pt(17.81, 16.59));
        path("Shoot2", Then.SHOOT, constant(90),
                pt(58.22, 19.87));

        // The visualizer draws this one starting at 0 deg (Shoot2 ended at 90), so the robot turns at the start
        path("Shoot3", Then.SHOOT, linear(0, 270),
                pt(34.48, 46.20), pt(20.07, 38.08), pt(10.19, 84.28), pt(10.20, 92.24));
    }
}
