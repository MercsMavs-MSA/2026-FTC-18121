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
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Maverick.FieldConstants;
import org.firstinspires.ftc.teamcode.Maverick.PoseHandoff;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Park_ENTROPY", group = "Autonomous")
public class Park extends LinearOpMode {

    private Follower follower;
    private GoBildaPinpointDriver pinpoint;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(9.0735, 79.2131, 90);
    private final Pose path1 = poseFactory.of(10.9258, 101.4502, 90);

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
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");   // same device Pedro uses (telemetry only)
        follower.setPose(start);
        follower.update();

        // INIT: show what the Pinpoint reads (should be the start pose, 9.1, 79.2, 90 deg)
        while (opModeInInit()) {
            pinpoint.update();
            telemetry.addData("Pinpoint", "%s | x %.1f in  y %.1f in  h %.1f deg | loop %d us",
                    pinpoint.getDeviceStatus(), pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                    pinpoint.getHeading(AngleUnit.DEGREES), pinpoint.getLoopTime());
            telemetry.addData("Status", "Ready - press START (Pinpoint should read the start pose)");
            telemetry.update();
        }
        if (isStopRequested()) return;
        follower.setPose(start);   // again at START (like the Flower autos), in case the INIT write didn't stick
        follower.update();
        saveHandoff(true);   // a fresh handoff from START on
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            saveHandoff(false);   // every loop: TeleOp gets the latest pose even if this auto is cut off
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            // Diagnostics for the TeleOp handoff: what the Pinpoint itself reports, and what was saved
            telemetry.addData("Pinpoint", "%s | x %.1f in  y %.1f in  h %.1f deg | loop %d us",
                    pinpoint.getDeviceStatus(), pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                    pinpoint.getHeading(AngleUnit.DEGREES), pinpoint.getLoopTime());
            PoseHandoff.Record saved = PoseHandoff.load();
            telemetry.addData("Handoff saved", saved == null ? "none"
                    : String.format("x %.1f  y %.1f  h %.1f deg", saved.xIn, saved.yIn, Math.toDegrees(saved.headingRad)));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        saveHandoff(true);   // final save, written to the file now
    }

    /**
     * The auto -> TeleOp handoff (PoseHandoff): Pedro's pose exactly as it is now. This auto never moves the
     * turret, so it's at home (0). The poses are on the red side (x ~ 9-11), so the alliance is RED.
     * now = true writes the file at once; false writes it at most every PoseHandoff.FILE_WRITE_MS.
     */
    private void saveHandoff(boolean now) {
        Pose p = follower.pose();
        if (now) PoseHandoff.saveNow(p.x(), p.y(), p.heading(), 0.0, FieldConstants.Alliance.RED);
        else PoseHandoff.save(p.x(), p.y(), p.heading(), 0.0, FieldConstants.Alliance.RED);
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }
}
