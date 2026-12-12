package org.firstinspires.ftc.teamcode.shooter;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class ShooterConstants {
    public static double[] SHOT_DISTANCES_IN = {};
    public static double[] SHOT_RPMS = {};
    public static double DEFAULT_RPM = 2850;
    public static double SHOT_RPM_OFFSET = 40;
    public static double SHOOTER_LEFT_IN = 0;
    public static boolean MOVING_SHOTS = true;
    public static double SHOT_FLIGHT_TIME_S = 0.6;
    public static double MOVING_SHOT_MIN_SPEED = 3;
    public static double FIXED_RPM = 3000;
    public static double FIXED_RPM_STEP = 100;
    public static boolean VOLTAGE_COMPENSATION = false;
    public static double LOW_VOLTAGE_THRESHOLD = 11;
    public static double LOW_VOLTAGE_RPM_PER_VOLT = 100;
    public static double MAX_EXTRAPOLATE_IN = 8;
    public static double MIN_RPM = 1500;
    public static double MAX_RPM = 5800;
    public static double MAX_ACHIEVABLE_RPM = 6000;
    public static double TICKS_PER_REVOLUTION = 28;
    public static double SHOOTER_KV = 1.0 / 5800.0;
    public static double SHOOTER_KS = 0.02;
    public static double SHOOTER_P = 0.0006;
    public static double SHOOTER_I = 0.0003;
    public static double SHOOTER_I_MAX_POWER = 0.1;
    public static double SPINUP_BOOST_RPM = 150;
    public static double NOMINAL_VOLTAGE = 12.0;
    public static double SHOOTER_VELOCITY_TOLERANCE = 75;
    public static long READY_STABLE_MS = 60;
    public static boolean GATE_FEED_ON_SPEED = true;
    public static long FEED_GATE_TIMEOUT_MS = 1000;
    public static VelocitySource VELOCITY_SOURCE = VelocitySource.AVERAGE;
    public static double VELOCITY_FILTER = 0.3;
    public static double MAX_SLOWDOWN_POWER = 0.3;
    public static double SIDE_BALANCE_P = 0.0006;
    public static double SIDE_BALANCE_MAX_POWER = 0.1;
    public static double AUTO_RIGHT_RPM_TRIM = 0;
    public static double ENCODER_DEAD_RPM = 200;
    public static long ENCODER_DEAD_MS = 1000;
    public static double SERVO_POWER = 1.0;
    public static double VOLLEY_SERVO_POWER = 0.5;
    public static double VOLLEY_MAX_EXTRA_POWER = 0.05;
    public static double MANUAL_TRIM_STEP_RPM = 100;
    public enum VelocitySource { RIGHT, LEFT, AVERAGE }
    public static double rightGatePositionUp = 1;
    public static double rightGatePositionDown = 0;
    public static double leftGatePositionUp = 0;
    public static double leftGatePositionDown = 0.5;

    public static double SHOOTER_OVERHAND_RPM = 3000;
    public static long OVERHAND_SHOOT_TIME = 2000;

    public static double toTicksPerSec(double rpm) {
        return (rpm / 60) * TICKS_PER_REVOLUTION;
    }
    public static double toRpm(double ticksPerSec) {
        return ticksPerSec / TICKS_PER_REVOLUTION * 60;
    }
}
