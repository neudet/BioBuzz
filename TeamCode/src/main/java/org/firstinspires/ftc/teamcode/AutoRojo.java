package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

@Autonomous
public class AutoRojo extends OpMode {
    private static final double SHOOTER_TARGET_TICKS = Constants.SHOOTER_TARGET_TICKS_PER_SEC;
    private static final double SHOOT_TIMEOUT_SEC = 8.0;

    private Follower follower;
    private Hardware robot;
    private Intake intake;
    private Shooter shooter;
    private Constants constants;
    private Command activeRoutine;

    private final ElapsedTime shootTimer = new ElapsedTime();
    private boolean shootCycleStarted = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(53.6, 9, 90);
    private final Pose point1 = poseFactory.of(53.6, 9, 90);
    private final Pose path1Start = poseFactory.of(53.6, 9, 90);
    private final Pose path1 = poseFactory.of(8, 16.5, 270);
    private final Pose path1Control1 = poseFactory.of(54.2403, 14.0089, 0);
    private final Pose path1Control2 = poseFactory.of(42.5901, 35.8842, 0);
    private final Pose point3Start = poseFactory.of(8, 16.5, 270);
    private final Pose point3 = poseFactory.of(6.8, 9.2252, 270);
    private final Pose point4Start = poseFactory.of(6.8, 9.2252, 270);
    private final Pose point4 = poseFactory.of(63.8, 131.8, 270);
    private final Pose point4Control1 = poseFactory.of(27.3583, 35.619, 0);
    private final Pose point4Control2 = poseFactory.of(16.679, 76.545, 0);
    private final Pose point4Control3 = poseFactory.of(17.1857, 128.695, 0);
    private final Pose point4Control4 = poseFactory.of(57.271, 121.3384, 0);
    private final Pose point5Start = poseFactory.of(63.8, 131.8, 270);
    private final Pose point5 = poseFactory.of(47, 120, 90);
    private final Pose point5Control1 = poseFactory.of(58.6089, 111.1105, 0);
    private final Pose point6Start = poseFactory.of(47, 120, 90);
    private final Pose point6 = poseFactory.of(46.5, 128.59, 90);
    private final Pose point7Start = poseFactory.of(46.5, 128.59, 90);
    private final Pose point7 = poseFactory.of(63.8, 131.8, 270);
    private final Pose point7Control1 = poseFactory.of(58.4186, 111.1358, 0);
    private final Pose point8Start = poseFactory.of(63.8, 131.8, 270);
    private final Pose point8 = poseFactory.of(12.2754, 106.3417, 0);
    private final Pose point8Control1 = poseFactory.of(38.8497, 103.8425, 0);

    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path path1_2() {
        return Paths.curve(path1Start, path1Control1, path1Control2, path1).linear(path1Start, path1);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2, point4Control3, point4Control4, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
    }

    private Command intakeOn() {
        return intake.EstadoIntake(Intake.IntakeState.ON);
    }

    private Command waitMs(long millis) {
        return Commands.waitMs(millis);
    }

    private Command wait3s() {
        return waitMs(3000L);
    }

    private Command shootAndWait() {
        return sequential(
                intake.EstadoIntake(Intake.IntakeState.OFF),
                shooter.Disparo()
        );
    }
    private Command flowerUp() {
        return Commands.instant(() -> {
            robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_UP_POS);
            robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_UP_POS);
        });
    }

    private Command flowerDown() {
        return Commands.instant(() -> {
            robot.flowersLeftServo.setPosition(Constants.FLOWERSLEFT_DOWN_POS);
            robot.flowersRightServo.setPosition(Constants.FLOWERSRIGHT_DOWN_POS);
        });
    }

    private Command autoRoutine() {
        return sequential(
                shootAndWait(),
                wait3s(),
                follow(follower, path1_2()),
                parallel(follow(follower, path3()), intakeOn()),
                follow(follower, path4()),
                shootAndWait(),
                wait3s(),
                follow(follower, path5()),
                flowerDown(),
                follow(follower, path6()),
                follow(follower, path7()),
                shootAndWait(),
                wait3s(),
                flowerUp(),
                follow(follower, path8())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();
        shootCycleStarted = false;

        robot = new Hardware();
        robot.init(hardwareMap);

        intake = new Intake();
        intake.init(robot);

        shooter = new Shooter();
        shooter.init(robot);

        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
    }

    @Override
    public void start() {
        shootCycleStarted = false;
        activeRoutine = autoRoutine();
        Scheduler.schedule(activeRoutine);
    }

    @Override
    public void loop() {
        boolean busy = shooter.isBusy();

        if (busy) {
            if (!shootCycleStarted) {
                shootCycleStarted = true;
                shootTimer.reset();
            }

            shooter.update(shooter.shooterTargetTicksPerSec > 0
                    ? shooter.shooterTargetTicksPerSec
                    : SHOOTER_TARGET_TICKS);

            // Salida de seguridad si el shooter se queda atascado en busy
            if (shootTimer.seconds() > SHOOT_TIMEOUT_SEC) {
                shootCycleStarted = false;
                Scheduler.execute();
            }
        } else {
            shootCycleStarted = false;
            shooter.update(SHOOTER_TARGET_TICKS);
            intake.update();
            Scheduler.execute();
        }

        follower.update();

        telemetry.addData("Shooter State", shooter.shooterState);
        telemetry.addData("Shooter Busy", busy);
        telemetry.addData("Ticks/s", shooter.currentTicksPerSec);
        telemetry.update();
    }

    @Override
    public void stop() {
        shootCycleStarted = false;
        shooter.stop();
        Scheduler.reset();
    }
}