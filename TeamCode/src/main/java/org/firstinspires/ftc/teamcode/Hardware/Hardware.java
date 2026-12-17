package org.firstinspires.ftc.teamcode.Hardware;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSLEFT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.FLOWERSRIGHT_UP_POS;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.ANG_BASE;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.List;

public class Hardware {
    // Chassis
    public DcMotorEx FL, BL, FR, BR;

    // Motors Subsystems
    public DcMotorEx shooter;
    public DcMotorEx Intake, Transfer;
    public DcMotorEx Turret;

    // Servos Subsystems
    public Servo HUDServo;
    public Servo Flower1, Flower2;


    // Hubs (For reading optimization)
    private List<LynxModule> allHubs;

    // Hardware Constants
    //Transfer
    public static final double ANGBASE = ANG_BASE;

    //Flowers
    public static final double FLOWERSLEFT_UP = FLOWERSLEFT_UP_POS;
    public static final double FLOWERSRIGHT_UP = FLOWERSRIGHT_UP_POS;

    // --- 2. Init method ---
    public void init(HardwareMap hwMap) {

        // A. Reading optimization (Bulk Reads)
        allHubs = hwMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // B. Chassis init
        FL = hwMap.get(DcMotorEx.class, "FL");
        BL = hwMap.get(DcMotorEx.class, "BL");
        FR = hwMap.get(DcMotorEx.class, "FR");
        BR = hwMap.get(DcMotorEx.class, "BR");

        // Motor direction setup
        FL.setDirection(DcMotorSimple.Direction.FORWARD);
        BL.setDirection(DcMotorSimple.Direction.FORWARD);
        FR.setDirection(DcMotorSimple.Direction.REVERSE);
        BR.setDirection(DcMotorSimple.Direction.REVERSE);

        // Brake for the chassis
        configureDriveMotors();

        // C. Shooter init
        shooter = hwMap.get(DcMotorEx.class, "Flywheel");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setDirection(DcMotorSimple.Direction.FORWARD);

        // D. Turret init
        Turret = hwMap.get(DcMotorEx.class, "Torreta");

        // Reset encoder for a zero relative
        Turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // E. Intake init
        Intake = hwMap.get(DcMotorEx.class, "Intake");
        Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Intake.setDirection(DcMotorSimple.Direction.REVERSE);

        Transfer = hwMap.get(DcMotorEx.class, "Intake2");
        Transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        // F. Servos init
        HUDServo = hwMap.get(Servo.class, "transfer");
        Flower1 = hwMap.get(Servo.class, "flowersLeft");
        Flower2 = hwMap.get(Servo.class, "flowersRight");

        // Setup initial positions
        HUDServo.setPosition(ANGBASE);

        Flower1.setPosition(FLOWERSLEFT_UP);
        Flower2.setPosition(FLOWERSRIGHT_UP);
    }

    private void configureDriveMotors() {
        FL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        FL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}