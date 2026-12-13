package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoboConstants;

/**
 * From AutoPath/2tips-DOWN.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-20, updated 2026-12-12.
 * Same as 2tips-DOWN2 until Shoot3, then straight to Park (no 2nd flower, no Shoot4).
 *
 * Made faster to fit in 30 s (the step timer on the Driver Hub shows where the time goes):
 *   1) intake stops are AUTO2_INTAKE_WAIT_S (2 s) instead of 3 s
 *   3) the match loader goes DOWN while driving Flower1, so Matchloader-Down doesn't stop to wait for it
 *   5) auto shoot "empty" wait is AUTO2_SHOOT_EMPTY_S (0.4 s)
 */

@Autonomous(name="JoJa 2tips-DOWN", group="Pedro")
public class JoJaAuto2TipsDown extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        return pose(55.08, 8.28, 90);
    }

    @Override
    protected void buildSteps() {
        intakeWaitS = RoboConstants.AUTO2_INTAKE_WAIT_S;
        shootEmptyS = RoboConstants.AUTO2_SHOOT_EMPTY_S;

        path("Shoot1", Then.SHOOT, constant(90),
                pt(57.67, 9.60));

        // Garden (bottom-left): no match loader. Drive in, intake + indexer, drive out
        path("Garden", Then.NOTHING, constant(90),
                pt(9.72, 12.76));
        path("Garden intake", Then.INTAKE_AFTER, constant(90),
                pt(9.20, 9.80));
        path("Garden end", Then.NOTHING, constant(90),
                pt(17.81, 16.59));
        path("Shoot2", Then.SHOOT, linear(90, 48),
                pt(31.07, 17.57));

        // Flower 1 (left): match loader goes down near the end of Flower1
        path("Flower1", Then.APPROACH_LOADER, linear(50, 0),
                pt(34.58, 46.44), pt(23.84, 47.07));
        path("Matchloader-Down", Then.LOADER_DOWN, constant(0),
                pt(16.75, 46.92));
        path("Matchloader-up", Then.LOADER_UP, constant(0),
                pt(22.45, 47.15));
        path("Shoot3", Then.SHOOT, linear(0, 287),
                pt(34.48, 46.20), pt(15.26, 118.90), pt(56.55, 98.90), pt(49.68, 121.90));

        path("Park", Then.PARK, linear(270, 0),
                pt(28.98, 118.92), pt(12.26, 120.12));
    }
}
