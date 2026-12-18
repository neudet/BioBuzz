package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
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

import org.firstinspires.ftc.teamcode.Hardware.Constants;
import org.firstinspires.ftc.teamcode.Hardware.Hardware;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter;

@Autonomous(name = "AutoRojo", group = "Auto")
public class AutoRojo extends OpMode {
    // Velocidad objetivo por defecto del shooter (ticks por segundo)
    private static final double SHOOTER_TARGET_TICKS = Constants.SHOOTER_TARGET_TICKS_PER_SEC;
    // Tiempo máximo de seguridad esperando a que termine un ciclo de disparo (ms)
    private static final long SHOOT_TIMEOUT_MS = 3000L;

    private Follower follower;
    private Hardware robot;
    private Intake intake;
    private Shooter shooter;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // --- Poses y Puntos de Control (Pedro Pathing) ---
    // Posición inicial del robot
    private final Pose start = poseFactory.of(53.6, 9, 90);

    // Trayectoria 1_2: Del inicio hacia la zona de intake
    private final Pose path1Start = poseFactory.of(53.6, 9, 90);
    private final Pose path1Control1 = poseFactory.of(54.2403, 14.0089, 0);
    private final Pose path1Control2 = poseFactory.of(42.5901, 35.8842, 0);
    private final Pose path1End = poseFactory.of(8, 16.5, 270);

    // Trayectoria 3: Acercamiento recto para recoger con el intake encendido
    private final Pose point3Start = poseFactory.of(8, 16.5, 270);
    private final Pose point3End = poseFactory.of(6.8, 9.2252, 270);

    // Trayectoria 4: Curva larga hacia la zona de disparo
    private final Pose point4Start = poseFactory.of(6.8, 9.2252, 270);
    private final Pose point4Control1 = poseFactory.of(27.3583, 35.619, 0);
    private final Pose point4Control2 = poseFactory.of(16.679, 76.545, 0);
    private final Pose point4Control3 = poseFactory.of(17.1857, 128.695, 0);
    private final Pose point4Control4 = poseFactory.of(57.271, 121.3384, 0);
    private final Pose point4End = poseFactory.of(63.8, 131.8, 270);

    // Trayectoria 5: Ir a posición para bajar los servos "flowers"
    private final Pose point5Start = poseFactory.of(63.8, 131.8, 270);
    private final Pose point5Control1 = poseFactory.of(58.6089, 111.1105, 0);
    private final Pose point5End = poseFactory.of(47, 120, 90);

    // Trayectoria 6: Avance corto recto con servos abajo
    private final Pose point6Start = poseFactory.of(47, 120, 90);
    private final Pose point6End = poseFactory.of(46.5, 128.59, 90);

    // Trayectoria 7: Regreso a la zona de disparo
    private final Pose point7Start = poseFactory.of(46.5, 128.59, 90);
    private final Pose point7Control1 = poseFactory.of(58.4186, 111.1358, 0);
    private final Pose point7End = poseFactory.of(63.8, 131.8, 270);

    // Trayectoria 8: Estacionamiento / salida final
    private final Pose point8Start = poseFactory.of(63.8, 131.8, 270);
    private final Pose point8Control1 = poseFactory.of(38.8497, 103.8425, 0);
    private final Pose point8End = poseFactory.of(12.2754, 106.3417, 0);

    // --- Definición de Rutas (Paths) ---
    public Path path1_2() {
        return Paths.curve(path1Start, path1Control1, path1Control2, path1End)
                .linear(path1Start, path1End);
    }

    public Path path3() {
        return Paths.line(point3Start, point3End)
                .linear(point3Start, point3End);
    }

    public Path path4() {
        // Nota: start y end tienen 270°, por lo que mantendrá 270° constante en la curva
        return Paths.curve(point4Start, point4Control1, point4Control2, point4Control3, point4Control4, point4End)
                .linear(point4Start, point4End);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5End)
                .linear(point5Start, point5End);
    }

    public Path path6() {
        return Paths.line(point6Start, point6End)
                .linear(point6Start, point6End);
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7End)
                .linear(point7Start, point7End);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8End)
                .linear(point8Start, point8End);
    }

    // --- Comandos de Subsistemas ---
    // Para absorber solo se enciende intakeRight (la lógica de estados vive en Intake.java)
    private Command intakeOn() {
        return intake.EstadoIntake(Intake.IntakeState.ON);
    }

    private Command intakeOff() {
        return intake.EstadoIntake(Intake.IntakeState.OFF);
    }

    /**
     * Apaga el intake, inicia la secuencia de disparo (donde se encienden ambos motores del intake
     * según tu lógica en Shooter/Intake) y espera hasta que el shooter termine o venza el timeout.
     */
    private Command shootAndWait() {
        return sequential(
                intakeOff(),
                shooter.Disparo(),
                // Pequeña pausa para asegurar que el estado interno cambie a busy antes de evaluar
                Commands.waitMs(50L),
                // Termina en cuanto el shooter se desocupe O pasen 3 segundos (lo que ocurra primero)
                race(
                        Commands.waitUntil(() -> !shooter.isBusy()),
                        Commands.waitMs(SHOOT_TIMEOUT_MS)
                )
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

    // --- Rutina Principal del Autónomo ---
    private Command autoRoutine() {
        return sequential(
                // 1. Primer disparo desde la posición inicial
                shootAndWait(),

                // 2. Ir hacia el área de recolección
                follow(follower, path1_2()),

                // 3. Avanzar recogiendo piezas con el intake encendido (solo intakeRight)
                parallel(
                        follow(follower, path3()),
                        intakeOn()
                ),

                // 4. Regresar a la zona de disparo
                follow(follower, path4()),

                // 5. Segundo disparo
                shootAndWait(),

                // 6. Moverse al punto de recogida / interacción con flowers
                follow(follower, path5()),
                flowerDown(),
                Commands.waitMs(250L), // Breve pausa para dar tiempo a que bajen los servos

                // 7. Avanzar y regresar a la zona de disparo
                follow(follower, path6()),
                follow(follower, path7()),

                // 8. Tercer disparo
                shootAndWait(),

                // 9. Subir servos y estacionarse
                flowerUp(),
                follow(follower, path8())
        );
    }

    // --- Ciclo de Vida del OpMode ---
    @Override
    public void init() {
        Scheduler.reset();

        robot = new Hardware();
        robot.init(hardwareMap);

        intake = new Intake();
        intake.init(robot);

        shooter = new Shooter();
        shooter.init(robot);

        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        telemetry.addLine("AutoRojo inicializado y listo.");
        telemetry.update();
    }

    @Override
    public void start() {
        Scheduler.schedule(autoRoutine());
    }

    @Override
    public void loop() {
        // Mantiene el flywheel a velocidad objetivo constantemente (pre-spin)
        double targetSpeed = shooter.shooterTargetTicksPerSec > 0
                ? shooter.shooterTargetTicksPerSec
                : SHOOTER_TARGET_TICKS;

        // Todos los sistemas y el scheduler se actualizan en CADA ciclo sin bloquearse
        shooter.update(targetSpeed);
        intake.update();
        Scheduler.execute();
        follower.update();

        // Telemetría útil para pruebas (API de Pose en Pedro Pathing 3)
        telemetry.addData("Shooter State", shooter.shooterState);
        telemetry.addData("Shooter Busy", shooter.isBusy());
        telemetry.addData("Target Ticks/s", targetSpeed);
        telemetry.addData("Current Ticks/s", shooter.currentTicksPerSec);
        telemetry.addData("Pose X / Y / H", "%.1f / %.1f / %.1f°",
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void stop() {
        // Apagado seguro de subsistemas y limpieza del scheduler
        shooter.stop();
        if (robot != null) {
            robot.intakeLeftMotor.setPower(0);
            robot.intakeRightMotor.setPower(0);
        }
        Scheduler.reset();
    }
}