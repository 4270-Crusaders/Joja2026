package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * From AutoPath/2tips-DOWN.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-14.
 * Each match loader stop is 3 parts: drive up to it | Matchloader-down: match loader DOWN, drive in,
 * intake + indexer 3 s | Matchloader-up: drive out, match loader UP.
 */
@Autonomous(name="JoJa 2tips-DOWN", group="Pedro")
public class JoJaAuto2TipsDown extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        return pose(55.08, 8.28, 90);
    }

    @Override
    protected void buildSteps() {
        path("Shoot1", Then.SHOOT, constant(90),
                pt(57.87, 16.07));

        // Garden (bottom-left)
        path("Garden", Then.NOTHING, constant(90),
                pt(10.14, 18.40));
        // no match loader at the garden: drive in, then intake + indexer 3 s; then just drive out
        path("Garden intake", Then.INTAKE_AFTER, constant(90),
                pt(9.21, 9.16));
        path("", Then.NOTHING, constant(90),
                pt(17.81, 16.59));
        path("Shoot2", Then.SHOOT, constant(90),
                pt(57.17, 16.32));

        // Flower 1 (left)
        path("Flower1", Then.NOTHING, linear(90, 0),
                pt(34.58, 46.44), pt(23.84, 47.07));
        // match loader DOWN first, drive in, intake + indexer 3 s
        path("Matchloader-Down", Then.LOADER_DOWN, constant(0),
                pt(17.74, 46.92));
        // drive out, then match loader UP
        path("Matchloader-up", Then.LOADER_UP, constant(0),
                pt(22.45, 47.15));
        path("Shoot3", Then.SHOOT, linear(0, 270),
                pt(34.48, 46.20), pt(15.26, 118.90), pt(58.22, 102.87), pt(60.12, 130.25));

        // 2026-11-14 11:37: Flower2 + its match loader paths were removed in the visualizer: Park right after Shoot3
        path("Park", Then.PARK, tangent(),
                pt(35.66, 99.07), pt(24.88, 92.50), pt(11.63, 94.02));
    }
}
