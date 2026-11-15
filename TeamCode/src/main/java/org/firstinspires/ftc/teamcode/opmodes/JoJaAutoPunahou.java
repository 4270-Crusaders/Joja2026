package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * From AutoPath/Punahou.pp.json (RED numbers; BLUE is flipped automatically). 2026-11-14.
 *   wait 15 s | Shoot1 -> shoot | Matchloader-DOWN -> match loader down, drive in, intake + indexer 3 s |
 *   Shoot1 -> match loader goes UP SLOWLY while driving, then shoot | last path (no name) -> drive
 */
@Autonomous(name="JoJa Punahou", group="Pedro")
public class JoJaAutoPunahou extends JoJaPedroAuto {
    @Override
    protected Pose startPose() {
        // The visualizer start says 90 deg, but Path 1 is drawn at 270 deg, so the robot is placed at 270.
        return pose(62.27, 133.31, 270);
    }

    @Override
    protected void buildSteps() {
        waitFor(15.0); // 2026-11-14: wait 15 s at the start, then run the auto
        path("Shoot1", Then.SHOOT, constant(270),
                pt(59.55, 127.90));
        path("Matchloader-DOWN", Then.LOADER_DOWN, constant(270),
                pt(55.09, 105.49), pt(48.94, 125.14));
        // There's no "Matchloader-up" path here: the match loader goes up SLOWLY while this Shoot1 drives away
        raiseLoaderSlowlyDuringNextPath();
        path("Shoot1", Then.SHOOT, constant(270),      // named Shoot1 again in the visualizer (the 2nd shoot)
                pt(55.41, 105.67), pt(59.94, 128.40));
        path("", Then.NOTHING, linear(270, 0),
                pt(62.60, 104.75), pt(9.79, 121.26));
    }
}
