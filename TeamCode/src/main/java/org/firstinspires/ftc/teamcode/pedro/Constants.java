package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FL");
        c.frontRightName.set("FR");
        c.backLeftName.set("BL");
        c.backRightName.set("BR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-0.6814969693619368);
        c.yPodOffset.set(-6.537735775961433);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.36821203459016427);
                Controller secondaryTranslationalForward = Controller.proportional(0.13604450797429754);
                Controller primaryTranslationalLateral = Controller.proportional(0.8203515751846355);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3030979868329238);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016098140047953496));
                c.brake.set(Controller.proportionalFeedforward(0.01368341904076047));

                c.headingFeedback.set(Controller.proportional(1.9964990825626043));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.053281353254384343, 0.004613994106714371));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07875498276168146, 0.05766622392589846));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001830660530146837, 0.0021292814057196604));

                c.maxAchievableForwardVelocity.set(70.10880680162057);
                c.maxAchievableStrafeVelocity.set(55.599688747868505);
                c.naturalForwardDeceleration.set(56.10974823662086);
                c.naturalStrafeDeceleration.set(96.40833824705305);
            }
    );
    //---------------pasos para llegar directo a tunear---------------

    //5.  hecho lo anterior copiar/sustituir la linea de hasta abajo de tuning por esta "@Tuner
    //    public static Procedure tests() {
    //        return new Tests(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig), (hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig)), null);
    //    }"

    //6.  una vez hecho el paso 5 abrir este link "http://192.168.43.1:10158" elegir la seccion de "test" y la de "localization"

    //7.  Observa los movimientos, asegúrate de que avanzar aumenta y desplazarte a la izquierda aumenta.xy,  esto es al realizar el paso 6


    //---------------aqui terminan los pasos para tunear---------------




    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return null;
    }
}