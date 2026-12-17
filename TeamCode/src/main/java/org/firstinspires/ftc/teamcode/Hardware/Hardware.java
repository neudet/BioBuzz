package org.firstinspires.ftc.teamcode.Hardware;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.DEFENSELEFT_CLOSED_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.DEFENSELEFT_OPEN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.DEFENSERIGHT_CLOSED_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.DEFENSERIGHT_OPEN_POSE;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSLEFT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSLEFT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSRIGHT_DOWN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSRIGHT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TRANSFER_CLOSED_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.TRANSFER_OPEN_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ANGLE_CLOSE_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ANGLE_OPEN_POS;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

public class Hardware {
    // Chassis
    public DcMotorEx leftFront, leftRear, rightFront, rightRear;

    // Motors Subsystems
    public DcMotorEx shooterMotor;
    public DcMotorEx intakeLeftMotor, intakeRightMotor;
    public DcMotorEx turretMotor;

    // Servos Subsystems
    public Servo transferServo;
    public Servo flowersLeftServo, flowersRightServo;
    public Servo defenseLeftServo, defenseRightServo;
    public Servo angleServo;

    // Hubs (For reading optimization)
    private List<LynxModule> allHubs;

    // Battery Voltage Sensor (cached periodically to avoid loop overhead)
    public VoltageSensor batteryVoltageSensor;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedBatteryVoltage = Constants.NOMINAL_VOLTAGE;
    private static final double VOLTAGE_CACHE_MS = 250.0;

    // Hardware Constants
    // Transfer
    public static final double TRANSFER_CLOSED = TRANSFER_CLOSED_POS;
    public static final double TRANSFER_OPEN = TRANSFER_OPEN_POS;

    // Flowers
    public static final double FLOWERSLEFT_UP = FLOWERSLEFT_UP_POS;
    public static final double FLOWERSRIGHT_UP = FLOWERSRIGHT_UP_POS;
    public static final double FLOWERSLEFT_DOWN = FLOWERSLEFT_DOWN_POS;
    public static final double FLOWERSRIGHT_DOWN = FLOWERSRIGHT_DOWN_POS;

    // Defense
    public static final double DEFENSELEFT_CLOSED = DEFENSELEFT_CLOSED_POS;
    public static final double DEFENSERIGHT_CLOSED = DEFENSERIGHT_CLOSED_POS;
    public static final double DEFENSELEFT_OPEN  = DEFENSELEFT_OPEN_POS;
    public static final double DEFENSERIGHT_OPEN = DEFENSERIGHT_OPEN_POSE;

    // Angulo
    public static final double ANGLE_CLOSED = ANGLE_CLOSE_POS;
    public static final double ANGLE_OPEN = ANGLE_OPEN_POS;

    // --- 2. Init method ---
    public void init(HardwareMap hwMap) {

        // A. Reading optimization (Bulk Reads)
        allHubs = hwMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // B. Chassis init
        leftFront = hwMap.get(DcMotorEx.class, "FL");
        leftRear = hwMap.get(DcMotorEx.class, "BL");
        rightFront = hwMap.get(DcMotorEx.class, "FR");
        rightRear = hwMap.get(DcMotorEx.class, "BR");

        // Motor direction setup
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftRear.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightRear.setDirection(DcMotorSimple.Direction.FORWARD);

        // Brake for the chassis
        configureDriveMotors();

        // C. Shooter init
        shooterMotor = hwMap.get(DcMotorEx.class, "flywheel");
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // D. Turret init
        turretMotor = hwMap.get(DcMotorEx.class, "turret");

        // Reset encoder for a zero relative
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // E. Intake init
        intakeLeftMotor = hwMap.get(DcMotorEx.class, "intakeLeft");
        intakeLeftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeLeftMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        intakeRightMotor = hwMap.get(DcMotorEx.class, "intakeRight");
        intakeRightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // F. Servos init
        transferServo = hwMap.get(Servo.class, "transfer");
        flowersLeftServo = hwMap.get(Servo.class, "flowersLeft");
        flowersRightServo = hwMap.get(Servo.class, "flowersRight");
        defenseLeftServo = hwMap.get(Servo.class, "defenseLeft");
        defenseRightServo = hwMap.get(Servo.class, "defenseRight");
        angleServo = hwMap.get(Servo.class, "angle");

        // Setup initial positions
        transferServo.setPosition(TRANSFER_CLOSED);

        flowersLeftServo.setPosition(FLOWERSLEFT_UP);
        flowersRightServo.setPosition(FLOWERSRIGHT_UP);

        defenseLeftServo.setPosition(DEFENSELEFT_CLOSED);
        defenseRightServo.setPosition(DEFENSERIGHT_CLOSED);

        angleServo.setPosition(ANGLE_OPEN);

        // G. Battery Voltage Sensor
        batteryVoltageSensor = null;
        for (VoltageSensor sensor : hwMap.voltageSensor) {
            if (sensor != null) {
                batteryVoltageSensor = sensor;
                break;
            }
        }
        voltageTimer.reset();
        cachedBatteryVoltage = readRawBatteryVoltage();
    }

    private double readRawBatteryVoltage() {
        if (batteryVoltageSensor == null) {
            return Constants.NOMINAL_VOLTAGE;
        }
        double v = batteryVoltageSensor.getVoltage();
        return (v > 1.0) ? v : Constants.NOMINAL_VOLTAGE;
    }

    public double getBatteryVoltage() {
        if (voltageTimer.milliseconds() >= VOLTAGE_CACHE_MS) {
            cachedBatteryVoltage = readRawBatteryVoltage();
            voltageTimer.reset();
        }
        return cachedBatteryVoltage;
    }

    private void configureDriveMotors() {
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightRear.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFront.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightRear.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}