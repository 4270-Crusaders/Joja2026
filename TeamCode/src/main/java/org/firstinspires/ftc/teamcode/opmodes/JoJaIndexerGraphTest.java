package org.firstinspires.ftc.teamcode.opmodes;

import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.utils.Battery;
import org.firstinspires.ftc.teamcode.utils.LoopTimer;

import java.util.List;

/**
 * Indexer graph test (2026-11-17): graphs the indexer's RPM, target RPM and power in Panels.
 * Same Indexer class + settings as JoJa Tele. Edit INDEXER_kS / kV / kP and the target RPMs live in
 * Panels > Configurables > RoboConstants.
 *
 *   A                 indexer ON / OFF
 *   X                 which speed: FEED (shooting) <-> INTAKE
 *   D-pad up/down     that target +/- 100 RPM     D-pad right/left   +/- 25 RPM
 *
 * Tuning: with the indexer running and NO balls, RPM should sit on the target (Error RPM near 0).
 *   RPM below target with no load: raise INDEXER_kV a little.  Above: lower it.
 *   Drops a lot when a ball goes through: raise INDEXER_kP. Wobbles / buzzes: lower INDEXER_kP.
 */
@TeleOp(name="JoJa Indexer Graph Test", group="Test")
public class JoJaIndexerGraphTest extends OpMode {
    private TelemetryManager panels;
    private Telemetry tele;
    private Indexer indexer;
    private GamepadEx driverOp;
    private List<LynxModule> hubs;
    private LoopTimer loopTimer;
    private boolean on = false, feed = true;

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        indexer = new Indexer(hardwareMap, RoboConstants.INDEXER_MOTOR_NAME, tele , null );
        driverOp = new GamepadEx(gamepad1);
        tele.addLine("JoJa Indexer Graph Test. A = on/off, X = feed/intake speed, D-pad = target. Press Play.");
        panels.update(telemetry);
    }

    @Override
    public void start() { loopTimer = new LoopTimer(); }

    @Override
    public void loop() {
        loopTimer.tick();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        driverOp.readButtons();

        if (driverOp.wasJustPressed(GamepadKeys.Button.A)) on = !on;
        if (driverOp.wasJustPressed(GamepadKeys.Button.X)) feed = !feed;
        double step = 0;
        if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_UP))    step = 100;
        if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_DOWN))  step = -100;
        if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) step = 25;
        if (driverOp.wasJustPressed(GamepadKeys.Button.DPAD_LEFT))  step = -25;
        if (feed) RoboConstants.INDEXER_FEED_RPM = clamp(RoboConstants.INDEXER_FEED_RPM + step);
        else RoboConstants.INDEXER_INTAKE_RPM = clamp(RoboConstants.INDEXER_INTAKE_RPM + step);

        indexer.setFeedScale(1.0); // full feed speed (no flywheel here)
        indexer.setState(!on ? Indexer.State.OFF : feed ? Indexer.State.FEEDING : Indexer.State.INTAKING);
        indexer.periodic();

        if (!LoopTimer.telemetryNow()) return;
        double target = indexer.getTargetRpm();
        // Panels graph: one number per line
        panels.addData("Indexer RPM", Math.round(indexer.getRpm()));
        panels.addData("Indexer Target RPM", Math.round(target));
        panels.addData("Indexer Error RPM", Math.round(on ? target - indexer.getRpm() : 0));
        panels.addData("Indexer Power", Math.round(indexer.getPower() * 1000) / 1000.0);
        panels.addData("Battery V", Math.round(Battery.volts() * 100) / 100.0);

        tele.addData("Indexer", on ? "ON" : "OFF (press A)");
        tele.addData("Speed", feed ? "FEED (shooting)" : "INTAKE");
        tele.addData("Feed / intake target RPM", "%.0f / %.0f", RoboConstants.INDEXER_FEED_RPM, RoboConstants.INDEXER_INTAKE_RPM);
        tele.addData("kS / kV / kP", "%.3f / %.6f / %.4f", RoboConstants.INDEXER_kS, RoboConstants.INDEXER_kV, RoboConstants.INDEXER_kP);
        tele.addData("Speed control", RoboConstants.INDEXER_VELOCITY_ENABLED ? "ON (target RPM)" : "OFF (fixed power)");
        tele.addData("Loop avg ms", "%.1f", loopTimer.getAverageMs());
        panels.update(telemetry);
    }

    private static double clamp(double rpm) { return Math.max(0.0, Math.min(1620.0, rpm)); }

    @Override
    public void stop() {
        indexer.setState(Indexer.State.OFF);
        indexer.periodic();
        LoopTimer.release();
    }
}
