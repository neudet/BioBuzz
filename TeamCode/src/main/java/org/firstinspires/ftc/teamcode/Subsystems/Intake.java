package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.INTAKELEFT_REVERSE_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.INTAKERIGHT_REVERSE_POWER;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;

public class Intake {
    private DcMotor intakeLeftMotor, intakeRightMotor;

    public enum IntakeState {
        OFF,
        REVERSE,
        ON
    }

    public IntakeState intakeState = IntakeState.OFF;

    public void init(Hardware hmap) {
        intakeLeftMotor = hmap.intakeLeftMotor;
        intakeRightMotor = hmap.intakeRightMotor;
        intakeLeftMotor.setPower(0);
        intakeRightMotor.setPower(0);
    }

    public void update() {
        switch (intakeState) {
            case OFF:
                intakeLeftMotor.setPower(0);
                intakeRightMotor.setPower(0);
                break;
            case ON:
                intakeLeftMotor.setPower(1.0);
                intakeRightMotor.setPower(0);
                break;
            case REVERSE:
                intakeLeftMotor.setPower(INTAKELEFT_REVERSE_POWER);
                intakeRightMotor.setPower(INTAKERIGHT_REVERSE_POWER);
                break;
        }
    }

    public void setIntakeState(IntakeState state) {
        this.intakeState = state;
    }

    public Command EstadoIntake(IntakeState state){
        return Commands.instant(() -> setIntakeState(state));
    }

    public boolean isBusy() {
        return intakeState != IntakeState.OFF;
    }
}