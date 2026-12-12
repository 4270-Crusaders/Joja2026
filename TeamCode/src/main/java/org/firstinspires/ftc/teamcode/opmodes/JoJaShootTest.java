package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Indexer;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;

import java.util.List;

/**
 * Shooting test (2026-12-02): find the flywheel RPM and indexer RPM that score. The wheels never drive.
 * Shooting works like JoJa Tele: RT flywheel, R1 stopper, then the indexer + intake feed once it's fully open.
 *
 *   hold RT = flywheel on             R1 = stopper open / close        hold LT = intake (stopper closed)
 *   Y / A = flywheel target RPM + / - SHOOT_TEST_FLYWHEEL_STEP
 *   D-pad up / down = indexer feed RPM + / - SHOOT_TEST_INDEXER_STEP
 *
 * The changes only last while this test runs (back to the RoboConstants values at Stop). Copy the numbers you like
 * into RoboConstants: FLYWHEEL_TARGET_RPM (or an RPM_AT_DIST point) and INDEXER_FEED_RPM.
 */
@TeleOp(name="JoJa Shoot Test", group="Test")
public class JoJaShootTest extends OpMode {
    private static final double FLYWHEEL_STEP = 5.0; // RPM per Y / A press
    private static final double INDEXER_STEP = 5.0;  // RPM per D-pad press

    private TelemetryManager panels;
    private Telemetry tele;
    private List<LynxModule> hubs;
    private Flywheel flywheel;
    private Indexer indexer;
    private Intake intake;
    private Stopper stopper;
    private double codeFlywheelRpm, codeIndexerRpm; // RoboConstants values, put back at Stop
    private boolean pY, pA, pUp, pDown, pR1;

    @Override
    public void init() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        tele = PanelsTelemetry.INSTANCE.getFtcTelemetry();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        flywheel = new Flywheel(hardwareMap, RoboConstants.FLYWHEEL_LEFT_MOTOR_NAME, RoboConstants.FLYWHEEL_RIGHT_MOTOR_NAME, tele);
        indexer = new Indexer(hardwareMap, RoboConstants.INDEXER_MOTOR_NAME, tele , null );
        intake = new Intake(hardwareMap, RoboConstants.INTAKE_MOTOR_NAME, tele);
        stopper = new Stopper(hardwareMap, RoboConstants.STOPPER_SERVO_NAME, tele); // starts CLOSED
        codeFlywheelRpm = RoboConstants.FLYWHEEL_TARGET_RPM;
        codeIndexerRpm = RoboConstants.INDEXER_FEED_RPM;
        tele.addLine("JoJa Shoot Test. Press Play.");
        panels.update(telemetry);
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // ===== Adjust =====
        if (gamepad1.y && !pY) RoboConstants.FLYWHEEL_TARGET_RPM = Math.min(6000, RoboConstants.FLYWHEEL_TARGET_RPM + FLYWHEEL_STEP);
        if (gamepad1.a && !pA) RoboConstants.FLYWHEEL_TARGET_RPM = Math.max(0, RoboConstants.FLYWHEEL_TARGET_RPM - FLYWHEEL_STEP);
        if (gamepad1.dpad_up && !pUp) RoboConstants.INDEXER_FEED_RPM = Math.min(1620, RoboConstants.INDEXER_FEED_RPM + INDEXER_STEP);
        if (gamepad1.dpad_down && !pDown) RoboConstants.INDEXER_FEED_RPM = Math.max(0, RoboConstants.INDEXER_FEED_RPM - INDEXER_STEP);
        if (gamepad1.right_bumper && !pR1) { if (stopper.isOpen()) stopper.close(); else stopper.open(); }
        pY = gamepad1.y; pA = gamepad1.a; pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down; pR1 = gamepad1.right_bumper;

        // ===== Shoot (same order as JoJa Tele) =====
        boolean flywheelOn = gamepad1.right_trigger > 0.3;
        boolean intakeHeld = gamepad1.left_trigger > 0.3;
        if (flywheelOn) flywheel.spinUp(); else flywheel.stop();
        flywheel.setShooting(stopper.isOpen());
        indexer.setFeedScale(flywheel.getFeedScale());
        intake.setShootScale(flywheel.getFeedScale());
        if (flywheelOn && stopper.isFullyOpen()) {
            indexer.setState(flywheel.hasReachedSpeed() ? Indexer.State.FEEDING : Indexer.State.OFF);
            intake.setState(Intake.State.SHOOTING);
        } else if (!flywheelOn && intakeHeld) {
            stopper.close();
            indexer.setState(Indexer.State.INTAKING);
            intake.setState(Intake.State.INTAKING);
        } else {
            indexer.setState(Indexer.State.OFF);
            intake.setState(Intake.State.OFF);
        }
        flywheel.periodic();
        indexer.periodic();
        intake.periodic();
        stopper.periodic();

        // ===== Driver Hub =====
        tele.addData("FLYWHEEL target (Y / A)", String.format("%.0f RPM   (code %.0f)", RoboConstants.FLYWHEEL_TARGET_RPM, codeFlywheelRpm));
        tele.addData("Flywheel now L / R", String.format("%.0f / %.0f RPM", flywheel.getLeftRpm(), flywheel.getRightRpm()));
        tele.addData("INDEXER feed (D-pad up / down)", String.format("%.0f RPM   (code %.0f)", RoboConstants.INDEXER_FEED_RPM, codeIndexerRpm));
        tele.addData("Indexer now / target", String.format("%.0f / %.0f RPM", indexer.getRpm(), indexer.getTargetRpm()));
        tele.addData("Stopper (R1)", !stopper.isOpen() ? "CLOSED" : stopper.isFullyOpen() ? "OPEN" : "OPENING");
        tele.addLine("");
        tele.addLine("RT flywheel | R1 stopper | LT intake");
        tele.addLine("Y / A flywheel +/-" + (int) FLYWHEEL_STEP + " | D-pad up / down indexer +/-" + (int) INDEXER_STEP);
        tele.addLine("Back to the code values at Stop: copy the good ones into RoboConstants");
        panels.update(telemetry);
    }

    @Override
    public void stop() {
        RoboConstants.FLYWHEEL_TARGET_RPM = codeFlywheelRpm;
        RoboConstants.INDEXER_FEED_RPM = codeIndexerRpm;
        flywheel.stop();
        indexer.setState(Indexer.State.OFF);
        intake.setState(Intake.State.OFF);
    }
}
