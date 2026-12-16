package org.firstinspires.ftc.teamcode.Utils;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Hardware.Constants;

public enum AimTarget {
    LOW_BLUE(Constants.LOW_BLUE_X, Constants.LOW_BLUE_Y),
    HIGH_BLUE(Constants.HIGH_BLUE_X, Constants.HIGH_BLUE_Y),
    LOW_RED(Constants.LOW_RED_X, Constants.LOW_RED_Y),
    HIGH_RED(Constants.HIGH_RED_X, Constants.HIGH_RED_Y);

    public enum Alliance {
        RED, BLUE;

        public Pose getFlowerCalibrationPose() {
            if (this == BLUE) {
                return new Pose(
                        Constants.BLUE_FLOWER_X,
                        Constants.BLUE_FLOWER_Y,
                        Math.toRadians(Constants.BLUE_FLOWER_HEADING_DEG)
                );
            }
            return new Pose(
                    Constants.RED_FLOWER_X,
                    Constants.RED_FLOWER_Y,
                    Math.toRadians(Constants.RED_FLOWER_HEADING_DEG)
            );
        }

        public AimTarget getBasketForY(double robotY) {
            boolean high = robotY >= Constants.BASKET_SPLIT_Y;
            if (this == BLUE) {
                return high ? HIGH_BLUE : LOW_BLUE;
            }
            return high ? HIGH_RED : LOW_RED;
        }
    }

    private final double x;
    private final double y;

    AimTarget(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public double getX() { return x; }
    public double getY() { return y; }
}