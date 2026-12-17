package org.firstinspires.ftc.teamcode.Subsystems;

import static org.firstinspires.ftc.teamcode.Hardware.Constants.INTAKELEFT_POWER;
import static org.firstinspires.ftc.teamcode.Hardware.Constants.INTAKELEFT_REVERSE_POWER;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.Hardware.Hardware;
public class Intake {
    private DcMotor Intake;

    public enum IntakeState{
        OFF,
        REVERSE,
        ON
    }

    public IntakeState intakeState = IntakeState.OFF;

    public void init(Hardware hmap){
        Intake = hmap.Intake;
        Intake.setPower(0);
    }
    public void update(){
        switch (intakeState){
            case OFF:
                Intake.setPower(0);
                break;
            case ON:
                Intake.setPower(INTAKELEFT_POWER);
                break;
            case REVERSE:
                Intake.setPower(INTAKELEFT_REVERSE_POWER);
                break;
        }
    }

    public void setIntakeState(IntakeState state){
        this.intakeState = state;
    }

    public boolean isBusy(){
        return intakeState != IntakeState.OFF;
    }
}