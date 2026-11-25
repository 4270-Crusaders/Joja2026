package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * From AutoPath/Complementaryauto-up.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-22.
 *   wait 4 s | Shoot1 -> shoot | Flower1 -> Matchloader-down1 -> matchloader-up1 -> Shoot2 -> shoot |
 *   Flower2 -> Matchloader-down2 -> Matchloader-up2 | Shoot3 -> drive there, wait 2 s, THEN shoot | Park
 */
@Autonomous(name="JoJa Complementary-up", group="Pedro")
public class JoJaAutoComplementaryUp extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        // The visualizer start says 90 deg, but Shoot1 is drawn at 270 deg, so the robot is placed at 270.
        return pose(62.27, 132.48, 270);
    }

    @Override
    protected void buildSteps() {
        waitFor(8 .0);

        path("Shoot1", Then.SHOOT, constant(270),
                pt(58.96, 124.96));

        // Flower 1 (top)
        path("Flower1", Then.NOTHING, constant(270),
                pt(61.41, 114.57), pt(49.56, 119.35));
        path("Matchloader-down1", Then.LOADER_DOWN, constant(270),
                pt(49.43, 126.35));
        path("matchloader-up1", Then.LOADER_UP, constant(270),
                pt(49.50, 119.33));
        path("Shoot2", Then.SHOOT, constant(270),
                pt(61.58, 115.06), pt(58.90, 125.70));

        // Flower 2 (left): match loader goes down near the end of Flower2 (same as 2tips-DOWN2's Flower1)
        path("Flower2", Then.APPROACH_LOADER, linear(270, 0),
                pt(23.57, 117.27), pt(26.18, 82.39), pt(23.84, 47.07));
        path("Matchloader-down2", Then.LOADER_DOWN, constant(0),
                pt(17.05, 46.92));
        path("Matchloader-up2", Then.LOADER_UP, constant(0),
                pt(23.75, 47.32));

        // Shoot3: drive there (flywheel spins up on the way), wait 2 s, then shoot
        pathWaitThenShoot("Shoot3", 2.0, linear(0, 74),
                pt(40.91, 16.14));

        path("Park", Then.PARK, linear(74, 90),
                pt(9.93, 91.51));
    }
}
