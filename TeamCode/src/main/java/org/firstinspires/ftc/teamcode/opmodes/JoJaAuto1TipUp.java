package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * From AutoPath/1tip-up.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-20 (updated 19:59 visualizer).
 *   wait 10 s at the start | Shoot1 -> shoot | Flower -> drive up to it | Matchloader-down -> match loader DOWN, drive in, intake + indexer 3 s |
 *   Matchloader-up -> drive out, match loader UP | Shoot2 -> shoot | Park
 */
@Autonomous(name="JoJa 1tip-up", group="Pedro")
public class JoJaAuto1TipUp extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        // The visualizer start says 90 deg, but Shoot1 is drawn at 270 deg, so the robot is placed at 270.
        return pose(62.47, 131.64, 270);
    }

    @Override
    protected void buildSteps() {
        waitFor(10.0); // 2026-11-22: stay at the start 10 s, then do the whole path
        path("Shoot1", Then.SHOOT, constant(270),
                pt(57.46, 124.97));
        path("Flower", Then.NOTHING, constant(270),
                pt(55.09, 105.49), pt(47.27, 118.46));
        path("Matchloader-down", Then.LOADER_DOWN, constant(270),
                pt(45.48, 126.60));
        path("Matchloader-up", Then.LOADER_UP, constant(270),
                pt(46.79, 118.90));
        path("Shoot2", Then.SHOOT, constant(270),
                pt(55.41, 105.67), pt(57.43, 125.18));
        path("Park", Then.PARK, linear(270, 0),
                pt(62.60, 104.75), pt(9.79, 121.26));
    }
}
