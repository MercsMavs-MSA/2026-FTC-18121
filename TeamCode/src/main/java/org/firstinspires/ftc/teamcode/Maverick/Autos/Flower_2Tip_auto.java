package org.firstinspires.ftc.teamcode.Maverick.Autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Maverick.FieldConstants;
import org.firstinspires.ftc.teamcode.Maverick.Robot;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Vision.Vision;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Start:      rev 1 s, shoot 4 preloads (3 s).
 * Path 1, then flower DOWN + intake on, path 2, intake 3 s, flower UP, intake off.
 * Paths 3-5 (flower up), rev 1 s, shoot 4 (3 s).
 * Flower DOWN + intake on, path 6 (move back), intake 3 s, flower UP, intake off.
 * Paths 7-8, rev 1 s, shoot 4 (3 s).
 * Paths 9-10: park.
 */
@Autonomous(name = "Flower_2Tip_auto", group = "Autonomous", preselectTeleOp = "18121 Maverick TeleOp")
public class Flower_2Tip_auto extends LinearOpMode {

    // ===== Timings (seconds) =====
    public static double REV_S = 1.0;      // flywheel spin-up before each volley
    public static double SHOOT_S = 3.0;    // gate open + transfer on: all 4 balls
    public static double INTAKE_S = 3.0;   // intake time at the flower

    public static boolean USE_FAR_RPM = false;
    public static boolean FLOWER_DOWN_IS_OPEN = false;   // flip if the flower moves the wrong way

    private static final FieldConstants.Alliance ALLIANCE = FieldConstants.Alliance.RED;

    private Follower follower;
    private List<LynxModule> hubs;
    private Drive drive;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Vision vision;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55.1767, 8.2058, 90);
    private final Pose path1 = poseFactory.of(18.5411, 46.7025, 90);
    private final Pose point2 = poseFactory.of(14.6321, 46.5972, 180);
    private final Pose point3 = poseFactory.of(28.6094, 46.941, -178.5912);
    private final Pose point4 = poseFactory.of(29.4968, 118.8584, -90.707);
    private final Pose point5 = poseFactory.of(58.0776, 127.4289, 270);
    private final Pose point6 = poseFactory.of(47.3612, 126.5736, 90);
    private final Pose point7 = poseFactory.of(47.2702, 128.695, 90);
    private final Pose point8 = poseFactory.of(52.5847, 122.3472, 90);
    private final Pose point9 = poseFactory.of(51.6117, 102.3754, -92.7892);
    private final Pose point10 = poseFactory.of(8.9417, 99.973, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // ---- Preloads: rev, shoot 4 ----
                revAndShoot(),

                // ---- Path 1, flower down + intake, path 2, intake 3 s ----
                follow(follower, path1()),
                instant(this::flowerDown),
                instant(this::startIntaking),
                follow(follower, path2()),
                waitMs(ms(INTAKE_S)),
                instant(this::flowerUp),
                instant(this::ballPathOff),

                // ---- Paths 3-5 with flower up, rev, shoot 4 ----
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                revAndShoot(),

                // ---- Move back with flower down, intake 3 s ----
                instant(this::flowerDown),
                instant(this::startIntaking),
                follow(follower, path6()),
                waitMs(ms(INTAKE_S)),
                instant(this::flowerUp),
                instant(this::ballPathOff),

                // ---- Paths 7-8, rev, shoot 4 ----
                follow(follower, path7()),
                follow(follower, path8()),
                revAndShoot(),

                // ---- Park ----
                follow(follower, path9()),
                follow(follower, path10())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        drive = new Drive(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap, drive);
        if (Robot.USE_VISION) vision = new Vision(hardwareMap);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        drive.setPose(new Pose2D(DistanceUnit.INCH, start.x(), start.y(), AngleUnit.RADIANS, start.heading()));
        syncPose();

        waitForStart();

        shooter.farShot = USE_FAR_RPM;
        shooter.getTurret().zeroAt(0.0);
        intake.start();
        transfer.start();
        flowerUp();

        schedule(autoRoutine());

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            follower.update();
            syncPose();
            updateAim();

            Scheduler.execute();

            shooter.update();
            intake.update();
            transfer.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            shooter.addTelemetry(telemetry);
            intake.addTelemetry(telemetry);
            transfer.addTelemetry(telemetry);
            telemetry.update();
        }

        drive.saveForTeleop();
        shooter.getTurret().saveForTeleop();
        shooter.stop();
        intake.stop();
        transfer.stop();
        if (vision != null) vision.stop();
    }

    // ===== Mechanism actions =====

    /** Rev the flywheel REV_S, then open the gate + run transfer/intake for SHOOT_S, then stop. */
    private Command revAndShoot() {
        return sequential(
                instant(shooter::startShooter),
                waitMs(ms(REV_S)),
                instant(this::feed),
                waitMs(ms(SHOOT_S)),
                instant(this::ballPathOff),
                instant(shooter::idleShooter)
        );
    }

    private void feed() {
        intake.setState(Intake.State.INTAKING);
        transfer.setState(Transfer.State.FEEDING);   // opens the gate itself
    }

    private void startIntaking() {
        intake.setState(Intake.State.INTAKING);
        transfer.setState(Transfer.State.INTAKING);
    }

    private void ballPathOff() {
        intake.setState(Intake.State.OFF);
        transfer.setState(Transfer.State.OFF);   // gate closes
    }

    private void flowerDown() {
        intake.setFlowerOpen(FLOWER_DOWN_IS_OPEN);
    }

    private void flowerUp() {
        intake.setFlowerOpen(!FLOWER_DOWN_IS_OPEN);
    }

    private static long ms(double seconds) {
        return Math.round(seconds * 1000.0);
    }

    private void syncPose() {
        drive.setCachedPose(follower.pose().x(), follower.pose().y(), follower.pose().heading());
    }

    private void updateAim() {
        FieldConstants.HiveState cell = drive.getY() < FieldConstants.FIELD_CENTER
                ? FieldConstants.HiveState.A : FieldConstants.HiveState.B;
        double aimX = FieldConstants.aimX(ALLIANCE, cell);
        double aimY = FieldConstants.aimY(ALLIANCE, cell);
        shooter.setTarget(aimX, aimY);

        if (vision != null && Robot.USE_VISION) {
            vision.update(drive.getX(), drive.getY(), drive.getHeadingRad(),
                    shooter.getTurret().getAngleRad(), shooter.getTurret().getVelocityRadPerSec(),
                    aimX, aimY, FieldConstants.aimTagFirstId(ALLIANCE, cell));
            shooter.setAimCorrection(vision.getCorrectionRad());
        } else {
            shooter.setAimCorrection(0.0);
        }
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.line(path1, point2).constant(point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).reverseTangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).constant(point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).constant(point8);
    }

    public Path path9() {
        return Paths.line(point8, point9).tangent();
    }

    public Path path10() {
        return Paths.line(point9, point10).constant(point10);
    }
}
