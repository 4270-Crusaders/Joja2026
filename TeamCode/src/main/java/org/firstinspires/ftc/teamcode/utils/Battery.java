package org.firstinspires.ftc.teamcode.utils;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RoboConstants;

import io.github.davidsigreat.volta.BatteryVoltage;

/**
 * One shared battery reading for every subsystem (2026-11-09; 2026-12-12: it's Volta's BatteryVoltage now).
 *
 * Voltage compensation: a motor's speed depends on the VOLTS it gets, and power 0..1 is a fraction of the battery.
 * So the same power gives less speed as the battery drains (13 V fresh -> ~11.5 V late in a match).
 * comp(power) = power * BATTERY_NOMINAL_VOLTAGE / battery keeps the volts (and speed) the same at any charge.
 * It can't go above 1.0: once a battery is too low for the volts a motor needs, nothing in code can add more.
 *
 * Reading the battery is its own hub command (~1-2 ms), so it's read at most every PERIOD_S and smoothed,
 * and all subsystems (and every Volta motor, see shared()) use that one reading instead of each reading it.
 */
public final class Battery {
    private static final double PERIOD_S = 0.1;
    private static BatteryVoltage battery;
    private static HardwareMap map;

    private Battery() { }

    /** Call in each subsystem's constructor (cheap; safe to call more than once). */
    public static void init(HardwareMap hMap) {
        if (battery != null && hMap == map) return; // already set up for this OpMode
        map = hMap;
        // Volta reads the Control Hub's own sensor (the fastest one to read)
        battery = new BatteryVoltage(hMap);
        battery.readIntervalSeconds = PERIOD_S;
        battery.filter = 0.3;  // smooth out spikes (same as before)
        battery.minVolts = 6.0;
    }

    /** The shared Volta battery reading, for VoltageMotors (call init first). */
    public static BatteryVoltage shared() { return battery; }

    /** Smoothed battery voltage (re-read at most every PERIOD_S). */
    public static double volts() { return battery == null ? 12.0 : battery.get(); }

    /** Multiply a power by this to get the same volts at any battery level (1.0 at nominal). */
    public static double scale() {
        if (!RoboConstants.BATTERY_COMP_ENABLED) return 1.0;
        return RoboConstants.BATTERY_NOMINAL_VOLTAGE / volts();
    }

    /** power * scale(), clamped to -1..1. */
    public static double comp(double power) {
        return Math.max(-1.0, Math.min(1.0, power * scale()));
    }

    /** true when the battery is too low to hold full performance (shown as a warning). */
    public static boolean isLow() { return volts() < RoboConstants.BATTERY_LOW_WARNING_V; }
}
