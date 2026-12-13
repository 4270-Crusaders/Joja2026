package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.utils.Battery;
import org.firstinspires.ftc.teamcode.utils.LoopTimer;

import io.github.davidsigreat.volta.VoltageMotor;
import io.github.davidsigreat.volta.configs.NeutralMode;
import io.github.davidsigreat.volta.configs.VoltageMotorConfig;
import io.github.davidsigreat.volta.controls.DutyCycleOut;
import io.github.davidsigreat.volta.controls.VoltageOut;

/**
 * Intake: single goBILDA 5203 1150 RPM motor, plain open-loop power.
 * The OpMode sets the state every loop (see Coordination in .pm/backlog.md);
 * the hardware write happens in periodic().
 *
 * 2026-12-12 Volta (RoboConstants.VOLTA_ENABLED): the motor is a Volta VoltageMotor. Each power becomes volts
 * (power x BATTERY_NOMINAL_VOLTAGE, the same as the old battery compensation), and Volta divides by the battery.
 */
public class Intake extends SubsystemBase {
    public enum State {
        OFF,
        INTAKING,
        SHOOTING, // shooting without the left trigger: INTAKE_SHOOT_POWER
        REVERSING
    }

    Telemetry telemetry;
    private final DcMotorEx motor;
    private State state = State.OFF;
    private VoltageMotor volta; // null = plain setPower
    private final VoltageMotorConfig voltaConfig = new VoltageMotorConfig();
    private final VoltageOut volts = new VoltageOut(0);
    private final DutyCycleOut plain = new DutyCycleOut(0);
    private double shootScale = 1.0; // SHOOTING: 1 = INTAKE_SHOOT_POWER, 0 = INTAKE_SHOOT_MIN_POWER

    public Intake(final HardwareMap hMap, final String motorName, Telemetry telemetry) {
        this.telemetry = telemetry;
        motor = hMap.get(DcMotorEx.class, motorName);
        motor.setDirection(RoboConstants.INTAKE_DIRECTION);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
        Battery.init(hMap); // shared battery reading (voltage compensation)
        if (RoboConstants.VOLTA_ENABLED) {
            voltaConfig.motorOutput.neutralMode = NeutralMode.COAST; // FLOAT, like before
            volta = new VoltageMotor(Battery.shared(), voltaConfig, motor);
        }
        RobotLog.i("[Intake] Initialized.");
    }

    public void setState(State state) { this.state = state; }

    /** Proportional feed (Flywheel.getFeedScale()): backs the intake off while the flywheel recovers. */
    public void setShootScale(double scale) { shootScale = Math.max(0.0, Math.min(1.0, scale)); }
    public State getState() { return state; }

    @Override
    public void periodic() {
        // Power is looked up every loop so Panels edits to RoboConstants take effect live.
        double power;
        switch (state) {
            case INTAKING:
                power = RoboConstants.INTAKE_POWER;
                break;
            case SHOOTING:
                power = RoboConstants.INTAKE_SHOOT_MIN_POWER
                        + (RoboConstants.INTAKE_SHOOT_POWER - RoboConstants.INTAKE_SHOOT_MIN_POWER) * shootScale;
                break;
            case REVERSING:
                power = RoboConstants.INTAKE_REVERSE_POWER;
                break;
            case OFF:
            default:
                power = 0.0;
                break;
        }

        if (volta != null) {
            if (RoboConstants.BATTERY_COMP_ENABLED) volta.set(volts.withOutput(power * RoboConstants.BATTERY_NOMINAL_VOLTAGE));
            else volta.set(plain.withOutput(power));
            volta.update();
            power = volta.getPower();
        } else {
            power = Battery.comp(power); // voltage compensation: same speed at any battery level (2026-11-09)
            motor.setPower(power);
        }

        if (!LoopTimer.telemetryNow()) return; // telemetry only every TELEMETRY_PERIOD_MS
        telemetry.addLine("====== Intake ======");
        telemetry.addData("Intake/State", state);
        telemetry.addData("Intake/Power", "%.2f", power);
    }
}
