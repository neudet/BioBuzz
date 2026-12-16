package org.firstinspires.ftc.teamcode.Utils;

import com.qualcomm.robotcore.util.ElapsedTime;

public class PID {
    private double kp;
    private double ki;
    private double kd;
    private double kf;
    private final double minOutput;
    private final double maxOutput;

    private double lastError = 0.0;
    private double integralSum = 0.0;
    private boolean hasLastError = false;
    private final ElapsedTime timer = new ElapsedTime();

    public PID(double kp, double ki, double kd, double kf) {
        this(kp, ki, kd, kf, -1.0, 1.0);
    }

    public PID(double kp, double ki, double kd, double kf, double maxOutput) {
        this(kp, ki, kd, kf, -Math.abs(maxOutput), Math.abs(maxOutput));
    }

    public PID(double kp, double ki, double kd, double kf, double minOutput, double maxOutput) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
        this.minOutput = minOutput;
        this.maxOutput = maxOutput;
        timer.reset();
    }

    public void setCoefficients(double kp, double ki, double kd, double kf) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kf = kf;
    }

    public void reset() {
        this.integralSum = 0.0;
        this.lastError = 0.0;
        this.hasLastError = false;
        timer.reset();
    }

    public double update(double target, double current) {
        double error = target - current;

        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0.0) {
            dt = 0.001;
        }

        double derivative = 0.0;
        if (hasLastError) {
            derivative = (error - lastError) / dt;
        }
        hasLastError = true;
        lastError = error;

        double integralBand = Math.abs(target) * 0.1;
        if (Math.abs(error) <= integralBand) {
            integralSum += error * dt;
            double maxIntegral = (ki != 0.0) ? (Math.abs(maxOutput) / ki) : 0.0;
            if (maxIntegral > 0.0) {
                integralSum = Math.max(-maxIntegral, Math.min(maxIntegral, integralSum));
            }
        } else {
            integralSum = 0.0;
        }

        double pTerm = kp * error;
        double iTerm = ki * integralSum;
        double dTerm = kd * derivative;
        double fTerm = kf * target;

        double power = pTerm + iTerm + dTerm + fTerm;
        return Math.max(minOutput, Math.min(maxOutput, power));
    }
}