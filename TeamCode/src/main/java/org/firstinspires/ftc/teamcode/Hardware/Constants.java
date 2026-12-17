package org.firstinspires.ftc.teamcode.Hardware;

public class Constants {

    // --- SHOOTER CONSTANTS (en ticks/seg) ---
    public static double SHOOTER_TARGET_TICKS_PER_SEC = 1100.0;
    public static double SHOOTER_TOLERANCE_TICKS = 10.0;   // Banda permitida alrededor del target
    public static double SHOOTER_SETTLE_TIME_MS = 150.0;   // Tiempo continuo en velocidad antes de abrir transfer
    public static double SHOOTER_RAMP_TIME_MS = 3000.0;    // Tiempo máximo de espera antes de abrir transfer por respaldo

    public static double SHOOTER_KP = 0.0002;
    public static double SHOOTER_KI = 0.000006;
    public static double SHOOTER_KD = 0.0;
    public static double SHOOTER_KF = 0.00053;

    // Shooter Timing (Milliseconds)
    public static double TIME_FOR_4_BALLS = 2000.0;
    public static double INTAKE_SWEEP_TIME_MS = 450.0;

    // --- BATTERY COMPENSATION ---
    public static double NOMINAL_VOLTAGE = 12.5;

    // --- TURRET SAFETY & PID ---
    public static double TURRET_MAX_LEFT_DEG = 90.0;
    public static double TURRET_MAX_RIGHT_DEG = -90.0;
    public static double TURRET_KP = 0.015;
    public static double TURRET_KI = 0.0;
    public static double TURRET_KD = 0.0;
    public static double TURRET_KF = 0.0;
    public static double TURRET_MAX_POWER = 0.35;
    public static double TURRET_MANUAL_POWER = 0.3;
    public static double TURRET_TOLERANCE_DEG = 1.5;
    public static double TURRET_TRIM_DEG_PER_SEC = 20.0;

    // --- ROBOT AUTO-AIM PID (Chasis) ---
    public static double ROBOT_AIM_KP = 0.02;
    public static double ROBOT_AIM_KI = 0.0;
    public static double ROBOT_AIM_KD = 0.001;
    public static double ROBOT_AIM_MAX_TURN_POWER = 0.6;
    public static double ROBOT_AIM_TOLERANCE_DEG = 2.0;
    public static double ROBOT_AIM_TRIM_DEG_PER_SEC = 20.0;

    // --- FIELD TARGETS & CALIBRATION POSES (Pedro Pathing) ---
    public static double BASKET_SPLIT_Y = 72.0;
    public static double LOW_BLUE_X = 77.0;
    public static double LOW_BLUE_Y = 55.0;
    public static double HIGH_BLUE_X = 77.0;
    public static double HIGH_BLUE_Y = 80.0;
    public static double LOW_RED_X = 64.0;
    public static double LOW_RED_Y = 56.0;
    public static double HIGH_RED_X = 64.0;
    public static double HIGH_RED_Y = 82.0;

    public static double RED_FLOWER_X = 8.0;
    public static double RED_FLOWER_Y = 34.0;
    public static double RED_FLOWER_HEADING_DEG = 0.0;
    public static double BLUE_FLOWER_X = 132.0;
    public static double BLUE_FLOWER_Y = 110.0;
    public static double BLUE_FLOWER_HEADING_DEG = 180.0;

    // --- TRANSFER CONSTANTS ---
    public static double TRANSFER_OPEN_POS = 0.35;
    public static double TRANSFER_CLOSED_POS = 0.2;

    // --- FLOWERS CONSTANTS ---
    public static double FLOWERSLEFT_UP_POS = 0.55;
    public static double FLOWERSRIGHT_UP_POS = 0.55;
    public static double FLOWERSLEFT_DOWN_POS = 0.0;
    public static double FLOWERSRIGHT_DOWN_POS = 0.0;

    // --- DEFENSE CONSTANTS ---
    public static double DEFENSELEFT_CLOSED_POS = 0.0;
    public static double DEFENSERIGHT_CLOSED_POS = 0.0;
    public static double DEFENSELEFT_OPEN_POS = 0.0;
    public static double DEFENSERIGHT_OPEN_POSE = 0.0;

    // --- ANGLE CONSTANTS ---
    public static double ANGLE_CLOSE_POS = 0.55;
    public static double ANGLE_OPEN_POS = 1.0;

    // --- INTAKE CONSTANTS ---
    public static double INTAKELEFT_POWER = 1.0;
    public static double INTAKERIGHT_POWER = 1.0;
    public static double INTAKELEFT_REVERSE_POWER = -1.0;
    public static double INTAKERIGHT_REVERSE_POWER = -1.0;
}