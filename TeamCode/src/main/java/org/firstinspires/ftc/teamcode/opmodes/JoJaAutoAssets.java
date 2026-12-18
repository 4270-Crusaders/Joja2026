package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.RoboConstants;

/**
 * From AutoPath/AssetsComp.pp.json (RED numbers; BLUE is flipped automatically). 2026-12-11, updated 2026-12-13.
 *   Shoot1 -> shoot | Flower1 -> Matchloader-Down1 -> Matchloader-Up1 | Shoot2 -> shoot |
 *   Park (2026-12-13: Flower2 / match loader 2 / Shoot3 removed in the visualizer)
 */
@Autonomous(name="JoJaAssetsComp", group="Pedro")
public class JoJaAutoAssets extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        return pose(58.9, 132.9, 270);
    }

    @Override
    protected void buildSteps() {
        intakeWaitS = RoboConstants.AUTO2_INTAKE_WAIT_S;
        shootEmptyS = RoboConstants.AUTO2_SHOOT_EMPTY_S;

        waitFor(12.0);

        path("Shoot1", Then.SHOOT, constant(270),
                pt(58.72, 132.90));
        slowNextPath(RoboConstants.AUTO_TIGHT_CURVE_SPEED); // tight U-turn
        path("Flower1", Then.APPROACH_LOADER, constant(270),
                pt(60.50, 107.06), pt(49.85, 118.58));
        path("Matchloader-Down1", Then.LOADER_DOWN, constant(270),
                pt(49.43, 127.35));
        path("Matchloader-Up1", Then.LOADER_UP, constant(270),
                pt(49.95, 118.36));
        slowNextPath(RoboConstants.AUTO_TIGHT_CURVE_SPEED); // tight U-turn
        path("Shoot2", Then.SHOOT, linear(270, 297.5),
                pt(42.03, 112.86), pt(43.18, 119.23));

        // Park (unnamed in the visualizer): from Shoot2 down and over to the left side
        path("Park", Then.PARK, linear(0, 90),
                pt(39.94, 84.46), pt(12.65, 92.62));
    }
}
