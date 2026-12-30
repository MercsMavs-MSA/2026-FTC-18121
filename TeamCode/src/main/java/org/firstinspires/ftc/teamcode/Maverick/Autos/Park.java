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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Maverick.FieldConstants;
import org.firstinspires.ftc.teamcode.Maverick.Robot;
import org.firstinspires.ftc.teamcode.Maverick.StartPose;
import org.firstinspires.ftc.teamcode.Maverick.PoseHandoff;
import org.firstinspires.ftc.teamcode.Maverick.RobotSize;
import org.firstinspires.ftc.teamcode.Maverick.BatteryTracker;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Park_ENTROPY", group = "Autonomous", preselectTeleOp = "18121 Maverick TeleOp")
public class Park extends LinearOpMode {

    private Follower follower;
    private StartPose startPoseSetter;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // RED poses. BLUE is the field mirror, picked in INIT (X = blue, B = red), same as the other autos.
    private static final double[] RED_START = {9.0735, 79.2131, 90};
    private static final double[] RED_PATH1 = {10.9258, 101.4502, 90};

    private FieldConstants.Alliance alliance = Robot.ALLIANCE;   // last alliance picked (RED after an app restart)
    private Pose start, path1;

    /** RED uses the pose as-is; BLUE uses the field mirror (x, y, h) -> (144 - x, 144 - y, h + 180). */
    private Pose allianceAware(double[] p) {
        if (alliance == FieldConstants.Alliance.RED) return poseFactory.of(p[0], p[1], p[2]);
        return poseFactory.of(2 * FieldConstants.FIELD_CENTER - p[0], 2 * FieldConstants.FIELD_CENTER - p[1], p[2] + 180.0);
    }

    private void buildPoses() {
        // TESTING (RobotSize.SIZE_BASED_POSES): the robot's side is against the red wall, so x comes from
        // the robot's real size; y (where along the wall) is still the typed-in number.
        double startX = RobotSize.SIZE_BASED_POSES
                ? RobotSize.againstWall(RobotSize.Wall.X_MIN, RED_START[2]) : RED_START[0];
        start = allianceAware(new double[]{startX, RED_START[1], RED_START[2]});
        path1 = allianceAware(RED_PATH1);
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        startPoseSetter = new StartPose(hardwareMap, follower);
        BatteryTracker battery = new BatteryTracker(hardwareMap, "Park");   // TESTING: battery log

        // ===== INIT: pick alliance (X = blue, B = red); the start pose is set and checked here =====
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) alliance = FieldConstants.Alliance.BLUE;
            if (gamepad1.bWasPressed()) alliance = FieldConstants.Alliance.RED;
            Robot.ALLIANCE = alliance;   // TeleOp keeps the same alliance
            buildPoses();
            startPoseSetter.apply(start, false);
            telemetry.addData("Alliance", "%s   (X = blue, B = red)", alliance);
            telemetry.addData("Start pose", "(%.1f, %.1f, %.0f deg)", start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addData("Odometry", startPoseSetter.status());
            battery.initLoop(gamepad1);   // D-pad left / right = battery number
            battery.addInitTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) return;

        buildPoses();
        startPoseSetter.apply(start, true);   // normally already SET in INIT; writes now if it isn't
        saveHandoff(true);   // a fresh handoff from START on
        // If START came before the Pinpoint took the pose, keep trying (up to 1.5 s) before driving.
        com.qualcomm.robotcore.util.ElapsedTime wait = new com.qualcomm.robotcore.util.ElapsedTime();
        while (opModeIsActive() && !startPoseSetter.isSet() && wait.seconds() < 1.5) {
            startPoseSetter.apply(start, false);
            telemetry.addData("Odometry", startPoseSetter.status());
            telemetry.update();
        }
        battery.start();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            saveHandoff(false);   // every loop: TeleOp gets the latest pose even if this auto is cut off
            Scheduler.execute();

            telemetry.addData("Alliance", alliance);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            battery.update(Double.NaN);
            battery.addTelemetry(telemetry);
            telemetry.update();
        }
        battery.stop();
        saveHandoff(true);   // final save, written to the file now
    }

    /**
     * The auto -> TeleOp handoff (PoseHandoff): Pedro's pose exactly as it is now, and the alliance picked in
     * INIT. This auto never moves the turret, so it's at home (0).
     * now = true writes the file at once; false writes it at most every PoseHandoff.FILE_WRITE_MS.
     */
    private void saveHandoff(boolean now) {
        Pose p = follower.pose();
        if (now) PoseHandoff.saveNow(p.x(), p.y(), p.heading(), 0.0, alliance);
        else PoseHandoff.save(p.x(), p.y(), p.heading(), 0.0, alliance);
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }
}
