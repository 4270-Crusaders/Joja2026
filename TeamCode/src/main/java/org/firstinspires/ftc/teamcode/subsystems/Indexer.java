package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RoboConstants;
import org.firstinspires.ftc.teamcode.utils.Battery;
import org.firstinspires.ftc.teamcode.utils.CachedPower;
import org.firstinspires.ftc.teamcode.utils.LoopTimer;

import io.github.davidsigreat.volta.PIDSVAController;
import io.github.davidsigreat.volta.configs.SlotConfig;

/**
 * Dumper-style indexer: holds 4 balls, takes in everything, shoots everything at once.
 * The OpMode sets the state every loop (see Coordination in .pm/backlog.md); this class maps state -> motor power.
 *
 * 2026-11-17: target RPM. With INDEXER_VELOCITY_ENABLED, INTAKING / FEEDING hold a target RPM using the
 * encoder (read through RoboConstants.INDEXER_ENCODER_MOTOR_NAME, see there): feedforward kS + kV * target
 * plus kP * error, scaled for the battery. So the indexer keeps its speed when balls load it down or the battery
 * drops. REVERSING is always plain power. The encoder's sign is ignored (speed only), so it works whichever way
 * the encoder counts.
 *
 * 2026-12-12 Volta (RoboConstants.VOLTA_ENABLED): that feedforward + feedback is Volta's PIDSVAController, with the
 * INDEXER_VOLTA_k constants (volts, from JoJa Volta SysId), turned into power by Volta's battery reading. The ramp, jam hold and caps
 * below are unchanged. The controller is used on its own (not a VoltageMotor) because the encoder's sign is ignored.
 */
public class Indexer extends SubsystemBase {
    public enum State {
        OFF,
        INTAKING,
        FEEDING,
        FEEDING_SLOW, // shooting, but the flywheel is recovering from the last ball: keep moving slowly, don't stop
        REVERSING
    }

    Telemetry telemetry;
    private final DcMotorEx motor;
    private final DcMotorEx encoder; // null = no encoder found: open loop only
    private final CachedPower out;
    private State state = State.OFF;
    private double appliedPower = 0.0;              // ramped power actually sent to the motor
    private double feedScale = 1.0;                 // FEEDING: 1 = full feed, 0 = the slow feed
    private double rpm = 0.0, targetRpm = 0.0;
    private State controlledState = State.OFF; // the state the controller ran last loop
    private final ElapsedTime rampTimer = new ElapsedTime();

    private final Flywheel flywheel;

    // Volta (null = JoJa's own feedforward + kP)
    private final SlotConfig voltaGains = new SlotConfig();
    private final PIDSVAController volta;

    public Indexer(final HardwareMap hMap, final String motorName, Telemetry telemetry, Flywheel flywheel) {
        this.telemetry = telemetry;
        this.flywheel = flywheel;
        motor = hMap.get(DcMotorEx.class, motorName);
        motor.setDirection(RoboConstants.INDEXER_DIRECTION);
        motor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE); // keep balls from drifting into the stopper
        motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
        out = new CachedPower(motor);
        DcMotorEx enc = null;
        try {
            enc = hMap.get(DcMotorEx.class, RoboConstants.INDEXER_ENCODER_MOTOR_NAME);
        } catch (Exception e) {
            RobotLog.e("[Indexer] encoder motor '%s' not in the config: running open loop",
                    RoboConstants.INDEXER_ENCODER_MOTOR_NAME);
        }
        encoder = enc;
        Battery.init(hMap); // shared battery reading (voltage compensation)
        volta = RoboConstants.VOLTA_ENABLED ? new PIDSVAController(voltaGains) : null;
        RobotLog.i("[Indexer] Initialized.");
    }

    public void setState(State state) {
        if (state != this.state) { // new state: forget the jam, start the "how long in this state" timer
            jammed = false;
            stateTimer.reset();
        }
        this.state = state;
    }

    // 2026-11-20 jam (INTAKING with balls stacked against the closed stopper), see RoboConstants INDEXER_JAM_...
    private boolean jammed = false;
    private final ElapsedTime stateTimer = new ElapsedTime(); // since the state changed
    private final ElapsedTime slowTimer = new ElapsedTime();  // since the roller was last at INDEXER_JAM_RPM or faster
    public boolean isJammed() { return jammed; }

    /** Proportional feed (Flywheel.getFeedScale()): FEEDING goes from the slow feed (0) to the full feed (1). */
    public void setFeedScale(double scale) { feedScale = Math.max(0.0, Math.min(1.0, scale)); }
    public State getState() { return state; }

    /** Roller speed in RPM (always positive: the encoder's sign is ignored). */
    public double getRpm() { return rpm; }
    public double getTargetRpm() { return targetRpm; }
    public double getPower() { return appliedPower; }

    /** Old fixed power for a state (used when INDEXER_VELOCITY_ENABLED is off, and for REVERSING). */
    private double powerFor(State s) {
        switch (s) {
            case INTAKING:     return RoboConstants.INDEXER_INTAKE_POWER;
            case FEEDING:      return RoboConstants.INDEXER_FEED_SLOW_POWER
                    + (RoboConstants.INDEXER_FEED_POWER - RoboConstants.INDEXER_FEED_SLOW_POWER) * feedScale;
            case FEEDING_SLOW: return RoboConstants.INDEXER_FEED_SLOW_POWER;
            case REVERSING:    return RoboConstants.INDEXER_REVERSE_POWER;
            case OFF:
            default:           return 0.0;
        }
    }

    /** Maps a number from one range to another. */
    private double map(double x, double in_min, double in_max, double out_min, double out_max) {
        return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
    }

    /** Target RPM for a state (0 = not speed controlled). */
    private double rpmFor(State s) {
        switch (s) {
            case INTAKING:
                return RoboConstants.INDEXER_INTAKE_RPM;

            case FEEDING:
                if (flywheel != null) {
                    // Clamp flywheel to 2600-2700 so indexer doesn't go crazy if flywheel spikes
                    //double clampedRpm = Math.max(2600.0, Math.min(2700.0, flywheel.getRpm()));
                    // Map Flywheel (2600-2700) to Indexer (1500-1700)
                    //return map(clampedRpm, 2600.0, 2700.0, 1500.0, 1700.0);
                    return RoboConstants.INDEXER_FEED_RPM;
                }
                // Fallback if flywheel isn't connected
                return RoboConstants.INDEXER_FEED_SLOW_RPM + (RoboConstants.INDEXER_FEED_RPM - RoboConstants.INDEXER_FEED_SLOW_RPM) * feedScale;
            case FEEDING_SLOW:
                return RoboConstants.INDEXER_FEED_SLOW_RPM;
            default:
                return 0.0;
        }
    }

    @Override
    public void periodic() {
        // Speed from the encoder (bulk-cached), roller RPM, sign ignored
        if (encoder != null) {
            double motorRpm = Math.abs(encoder.getVelocity()) / RoboConstants.INDEXER_TPR * 60.0;
            rpm = motorRpm / RoboConstants.INDEXER_GEAR_RATIO;
        }

        // Read constants every loop so Panels edits take effect live.
        double dt = Math.min(rampTimer.seconds(), 0.1); // cap: a long gap between loops shouldn't skip the ramp
        rampTimer.reset();
        double target;
        State lastState = controlledState;
        controlledState = state;
        targetRpm = rpmFor(state);
        if (volta != null && RoboConstants.INDEXER_VELOCITY_ENABLED && encoder != null && targetRpm > 0.0) {
            voltaGains.kS = RoboConstants.INDEXER_VOLTA_kS;
            voltaGains.kV = RoboConstants.INDEXER_VOLTA_kV;
            voltaGains.kA = RoboConstants.INDEXER_VOLTA_kA;
            voltaGains.kP = RoboConstants.INDEXER_VOLTA_kP;
            voltaGains.kI = RoboConstants.INDEXER_VOLTA_kI;
            voltaGains.kD = RoboConstants.INDEXER_VOLTA_kD;
            volta.getClosedLoop().maxIntegralVolts = RoboConstants.INDEXER_VOLTA_I_MAX_VOLTS;
            if (state != lastState) volta.reset();
            double volts = volta.calculate(targetRpm, rpm, targetRpm, 0.0, 0.0, dt);
            target = Math.max(0.0, Battery.shared().toPower(volts)); // never reverse while feeding
        } else if (RoboConstants.INDEXER_VELOCITY_ENABLED && encoder != null && targetRpm > 0.0) {
            double ff = RoboConstants.INDEXER_kS + RoboConstants.INDEXER_kV * targetRpm;
            double fb = RoboConstants.INDEXER_kP * (targetRpm - rpm);
            double voltScale = RoboConstants.INDEXER_NOMINAL_VOLTAGE / Battery.volts();
            target = Math.max(0.0, Math.min(1.0, (ff + fb) * voltScale)); // never reverse while feeding
        } else {
            // Voltage compensation: same speed at any battery level (2026-11-09). 1.0 stays 1.0.
            target = Battery.comp(powerFor(state));
            if (!RoboConstants.INDEXER_VELOCITY_ENABLED || encoder == null) targetRpm = 0.0;
        }

        // INTAKING: don't shove the balls through the closed stopper (2026-11-20)
        if (state == State.INTAKING) {
            target = Math.min(target, RoboConstants.INDEXER_INTAKE_MAX_POWER);
            if (encoder != null) {
                if (rpm >= RoboConstants.INDEXER_JAM_RPM) slowTimer.reset();
                // 0.4 s grace after starting (it's slow while it spins up), then slow for JAM_S = full, stop pushing
                if (stateTimer.seconds() > 0.4 && slowTimer.seconds() >= RoboConstants.INDEXER_JAM_S) jammed = true;
            }
            if (jammed) target = Math.min(target, RoboConstants.INDEXER_HOLD_POWER);
        }


        // Ramp: speeding up is limited to INDEXER_RAMP_PER_SEC (no current spike); slowing down / stopping is instant.
        // Changing direction (e.g. feed -> reverse) drops to 0 first, then ramps up the other way.
        boolean sameDirection = target * appliedPower >= 0;
        if (!sameDirection) appliedPower = 0.0;
        if (Math.abs(target) <= Math.abs(appliedPower) || RoboConstants.INDEXER_RAMP_PER_SEC <= 0) {
            appliedPower = target;
        } else {
            double step = RoboConstants.INDEXER_RAMP_PER_SEC * dt;
            appliedPower += Math.signum(target) * Math.min(step, Math.abs(target - appliedPower));
        }
        out.set(appliedPower);

        if (!LoopTimer.telemetryNow()) return; // telemetry only every TELEMETRY_PERIOD_MS
        telemetry.addLine("====== Indexer ======");
        telemetry.addData("Indexer/State", state);
        telemetry.addData("Indexer/Control", volta != null ? "Volta" : "JoJa");
        telemetry.addData("Indexer/RPM", "%.0f", rpm);
        telemetry.addData("Indexer/Target RPM", "%.0f", targetRpm);
        telemetry.addData("Indexer/Power", "%.2f", appliedPower);
        if (state == State.INTAKING) telemetry.addData("Indexer/Full (against stopper)", jammed ? "YES: holding only" : "no");
        if (encoder == null) telemetry.addData("Indexer/Encoder", "NOT FOUND (open loop)");
    }

}
