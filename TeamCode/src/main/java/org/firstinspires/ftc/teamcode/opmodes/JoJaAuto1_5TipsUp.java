package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * From AutoPath/1.5tips-UP.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-14, updated 2026-11-20.
 *   Path1 -> wait 11.25 s | Shoot1 -> shoot | Flower -> drive up to it | Matchloader-down -> match loader DOWN,
 *   drive in, intake + indexer 3 s | Matchloader-up -> drive out, match loader UP | Shoot2 -> shoot | Park
 */
@Autonomous(name="JoJa 1.5tips-UP", group="Pedro")
public class JoJaAuto1_5TipsUp extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        // The visualizer start says 90 deg, but Path1 is drawn at 270 deg, so the robot is placed at 270.
        return pose(60.92, 132.22, 270);
    }

    @Override
    protected void buildSteps() {
        // 2026-11-20: NO error bound / 3 s give-up in this auto. Each path ends when Pedro reaches its end, and Pedro
        // keeps holding the exact spot (wobbling is OK here).
        useEndTolerance = false;
        path("Path1", Then.NOTHING, constant(270),
                pt(66.78, 68.92));
        waitFor(11.25); // Path1: wait at the end (2026-11-20: 15 s -> 3/4 = 11.25 s)
        // 270 -> 90 is a half turn: either way is 180 deg, Pedro picks one
        path("Shoot1", Then.SHOOT, linear(270, 90),
                pt(79.96, 71.72), pt(58.69, 15.53));
        // 2026-11-20 visualizer: the flower is now 3 paths (same as 2tips-DOWN)
        path("Flower", Then.NOTHING, linear(90, 270),
                pt(70.80, 47.30), pt(70.59, 71.70), pt(70.77, 118.63), pt(46.71, 118.50), pt(47.06, 118.46));
        path("Matchloader-down", Then.LOADER_DOWN, constant(270),
                pt(45.65, 126.95));
        path("Matchloader-up", Then.LOADER_UP, constant(270),
                pt(47.11, 118.34));
        path("Shoot2", Then.SHOOT, constant(270),
                pt(47.00, 107.88), pt(56.78, 126.50));
        path("Park", Then.PARK, linear(270, 0),
                pt(54.21, 108.18), pt(22.21, 129.57), pt(12.85, 117.59));
    }
}
