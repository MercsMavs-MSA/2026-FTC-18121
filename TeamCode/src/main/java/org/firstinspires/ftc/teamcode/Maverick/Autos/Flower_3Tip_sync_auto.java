package org.firstinspires.ftc.teamcode.Maverick.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Maverick.FieldConstants;
import org.firstinspires.ftc.teamcode.Maverick.PanelsDrawing;
import org.firstinspires.ftc.teamcode.Maverick.PoseHandoff;
import org.firstinspires.ftc.teamcode.Maverick.Robot;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.ShooterCalculator;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Vision.Vision;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * 3-tip SYNC auto. Starts against the TOP wall, intake facing the wall. It pulls off the wall right away,
 * then waits for the alliance partner to tip the far CELL (the one next to us: red tags 30-33, blue 38-41)
 * up before it feeds anything.
 *
 *  START   Path 1 forward off the wall at once. The flower stays at its INIT zero (it isn't powered) until
 *          then, so it can't hit the wall.
 *  1       At point 1: the flower goes UP. Nothing else runs for FLOWER_CLEAR_S. Then the turret aims at the
 *          far CELL (flywheel only rolls) so the Limelight can watch it.
 *  WAIT    At REV_START_S (from START; never before the flower is clear) the flywheel revs to the shot speed,
 *          tip or no tip, so it's ready when the tip comes.
 *          TIP: the Limelight sees TIP_MIN_TAGS of the far CELL's tags for TIP_CONFIRM_S. If it never does,
 *          it goes anyway at TIP_TIMEOUT_S.
 *  SHOOT   The 4 preloads, from point 1. The flywheel stays revved after.
 *  2-3     Path 2 rams diagonally into the TOP flower, intaking. Path 3 slides left a little so every ball
 *          gets in.
 *  4       Path 4 back to the shooting spot (the 2-tip's point 5), shoot 4.
 *  5-6     Park, turning to the park heading on path 5. At PARK_AT_S, anything still running is dropped
 *          and it parks directly.
 *
 * Everything below is live-tunable in Panels (this class is @Configurable).
 */
@Configurable
@Autonomous(name = "Flower_3Tip_sync_auto", group = "Autonomous", preselectTeleOp = "18121 Maverick TeleOp")
public class Flower_3Tip_sync_auto extends LinearOpMode {

    // =============================================================================================
    // START + waiting for the tip (all times are seconds from START)
    // =============================================================================================
    public static double FLOWER_CLEAR_S = 1.63;        // after the flower goes up at point 1: nothing else runs until this
    public static boolean FLOWER_DOWN_IS_OPEN = false; // same as the 2-tip: "up" = OPEN
    public static double REV_START_S = 3.0;            // flywheel revs to the shot speed now, even with no tip yet
                                                       // (from START; waits for the flower if it isn't clear yet)
    public static double TIP_TIMEOUT_S = 12.0;         // no tip seen by now: go anyway
    public static int TIP_MIN_TAGS = 2;                // far-CELL tags in one frame that count as "tipped up"
    public static double TIP_CONFIRM_S = 0.2;          // ...seen for this long in a row (no false starts)
    public static double TIP_GAP_S = 0.15;             // a gap in sightings shorter than this doesn't restart the count
    public static double TIP_MAX_FRAME_AGE_MS = 150.0; // older Limelight frames are ignored
    public static boolean USE_FAR_RPM = false;         // only used when Shooter.USE_SHOT_MAP is false

    // =============================================================================================
    // Volley 1: preloads, end of path 1
    // =============================================================================================
    public static double READY_RPM = 40.0;             // feed once the flywheel is within this of the shot rpm
    public static double UNJAM_S = 0;                  // transfer backwards this long first, so the gate can open
    public static double PRELOAD_SETTLE_S = 0.0;       // extra hold before feeding (unjam runs during it). 0: it has
                                                       // been sitting at point 1 since path 1
    // Rev time counts from when the flywheel started revving (REV_START_S, or the tip if that came first):
    // feed once ready AND at least PRELOAD_REV_MIN_S in, or at PRELOAD_REV_MAX_S no matter what.
    public static double PRELOAD_REV_MIN_S = 1.78;     // (2-tip values)
    public static double PRELOAD_REV_MAX_S = 2.2;
    public static double PRELOAD_SHOOT_S = 2.85;       // gate open + feeding
    public static double PRELOAD_FEED_POWER = 0.9;
    public static double PRELOAD_INTAKE_SCALE = 1.0;
    public static double PRELOAD_RPM_TRIM = 0.0;       // new spot, not tuned yet
    public static double PRELOAD_TURRET_TRIM_DEG = 0.0;// (negative = more RIGHT, + = left)

    // =============================================================================================
    // TOP flower (paths 2-3): intake only
    // =============================================================================================
    public static boolean RAM_FLOWER = true;           // path 2 doesn't brake at its end: hits the flower at speed
    public static double FLOWER_INTAKE_S = 1.3;        // intaking at point 2, before the slide left
    public static double AFTER_SLIDE_INTAKE_S = 0.6;   // intaking at point 3, after the slide left
    public static double FLOWER_INTAKE_SCALE = 1.0;    // intake roller (1.0 = full)
    public static double FLOWER_TRANSFER_POWER = 0.75; // transfer while intaking (0.75 = the normal intaking power)
    public static boolean HOLD_ROLLER_AFTER_PICKUP = true;   // roller stays on driving away (pulls in a half-in
                                                             // ball); the transfer stops so nothing jams the gate

    // =============================================================================================
    // Volley 2: the shooting spot (end of path 4). Same spot + trims as the 2-tip's point 5.
    // =============================================================================================
    public static double SPOT_SETTLE_S = 0.3;
    public static double SPOT_REV_MAX_S = 1.05;        // counted from the start of path 4 (normally already revved)
    public static double SPOT_SHOOT_S = 3.2;
    public static double SPOT_FEED_POWER = 1.0;
    public static double SPOT_INTAKE_SCALE = 1.0;
    public static double SPOT_RPM_TRIM = -17.6769;     // (2-tip POINT5 trims)
    public static double SPOT_TURRET_TRIM_DEG = -5.3;

    // =============================================================================================
    // RED poses (Pedro, inches / degrees). BLUE is mirrored automatically. Changes made in INIT show on
    // the Panels field right away; they're used from the next START.
    // =============================================================================================
    public static double START_X = 58.6351, START_Y = 133.6563, START_H = 90;  // against the top wall
    public static double P1_X = 58.6756, P1_Y = 120.7971, P1_H = 90;          // preloads: shoot here
    // Flower: the 2-tip's top-flower point (its point 6). The drawn (47.08, 133.83) is 3 in deeper than that,
    // past where the start pose puts the wall, so the robot couldn't get there.
    public static double P2_X = 46.6527, P2_Y = 130.8124, P2_H = 90;          // TOP flower
    public static double P3_X = 43.5527, P3_Y = 130.8124, P3_H = 90;          // 3.1 in left, same depth
    public static double P4_X = 46.8295, P4_Y = 125.3387, P4_H = 90;          // shooting spot (2-tip point 5)
    public static double P5_X = 30.8892, P5_Y = 97.5952;                       // on the way to park (heading turns)
    // Park: x from the 2-tip's park. The drawn 7.7 would put the robot's back past the wall (it backs in).
    public static double P6_X = 10.3638, P6_Y = 93.1735, P6_H = 10.7932;      // park

    // =============================================================================================
    // Safety
    // =============================================================================================
    // At this many seconds after START, whatever is still running is dropped and the robot drives
    // straight from where it is to the park spot (point 6). Auto is 30 s; leave time for the drive.
    public static double PARK_AT_S = 28.0;
    // If the robot doesn't move more than STUCK_MOVE_IN (or turn STUCK_TURN_DEG) for PATH_STUCK_S while
    // following a path, that path is ended and the routine moves on.
    public static double PATH_STUCK_S = 0.60;
    public static double STUCK_MOVE_IN = 0.5;
    public static double STUCK_TURN_DEG = 5.0;

    // Picked in INIT: X = blue, B = red (same as TeleOp). Starts on whatever was last picked.
    private FieldConstants.Alliance ALLIANCE = Robot.ALLIANCE;

    private Follower follower;
    private List<LynxModule> hubs;
    private Drive drive;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Vision vision;
    private boolean parking = false;       // true once parking has started (normally or by PARK_AT_S)
    private boolean flowerClear = false;   // true once the flower has had FLOWER_CLEAR_S
    private double flowerMovedAtS = Double.NaN;   // when the flower was sent up (end of path 1)
    private boolean revving = false;       // true once the flywheel was sent to the shot speed
    private boolean routineStarted = false;
    private double baseFlywheelBias, baseTurretBias;   // the shooter's own biases; trims are added to these

    // Tip detection
    private int farCellTags = 0;
    private double tipSeenSinceS = Double.NaN, tipLastSeenS = Double.NaN;
    private String tipResult = "waiting";

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Pose start, point1, point2, point3, point4, point5, point6;

    /** RED uses the pose as-is; BLUE uses the field mirror (x, y, h) -> (144 - x, 144 - y, h + 180). */
    private Pose allianceAware(double x, double y, double h) {
        if (ALLIANCE == FieldConstants.Alliance.RED) return poseFactory.of(x, y, h);
        return poseFactory.of(2 * FieldConstants.FIELD_CENTER - x, 2 * FieldConstants.FIELD_CENTER - y, h + 180.0);
    }

    /** Reads the pose settings above, so Panels changes are picked up (called every INIT loop and at START). */
    private void buildPoses() {
        start  = allianceAware(START_X, START_Y, START_H);
        point1 = allianceAware(P1_X, P1_Y, P1_H);
        point2 = allianceAware(P2_X, P2_Y, P2_H);
        point3 = allianceAware(P3_X, P3_Y, P3_H);
        point4 = allianceAware(P4_X, P4_Y, P4_H);
        point5 = allianceAware(P5_X, P5_Y, P6_H);   // its heading isn't used: path 5 turns toward P6_H
        point6 = allianceAware(P6_X, P6_Y, P6_H);
    }

    /** Scheduled at START: path 1 off the wall, then the flower goes up (it waits at its INIT zero until then). */
    public Command opening() {
        return sequential(
                instant(() -> {
                    mark("path 1");
                    volleyStep = "path 1: off the wall";
                }),
                followOrTimeout(path1()),
                instant(() -> {
                    mark("flower up");
                    follower.hold(point1);
                    intake.start();                            // the flower servo only moves from here on
                    intake.setFlowerOpen(!FLOWER_DOWN_IS_OPEN);
                    flowerMovedAtS = matchTimer.seconds();
                    volleyStep = "flower going up";
                })
        );
    }

    // Autonomous routine: scheduled once the tip is seen (or TIP_TIMEOUT_S). The robot is holding point 1
    // and the flywheel is already revving.
    public Command autoRoutine() {
        return sequential(
                // ---- The preloads, from point 1 ----
                instant(() -> {
                    mark("preloads");
                    follower.hold(follower.pose());
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.REVERSING);
                    volleyStep = "settling at point 1";
                }),
                waitMs(ms(Math.min(UNJAM_S, PRELOAD_SETTLE_S))),
                instant(() -> transfer.setState(Transfer.State.OFF)),
                waitMs(ms(Math.max(0.0, PRELOAD_SETTLE_S - UNJAM_S))),
                instant(() -> volleyStep = "preloads: waiting for the flywheel"),
                waitUntil(() -> (flywheelReady() && revTimer.seconds() >= PRELOAD_REV_MIN_S)
                        || revTimer.seconds() >= PRELOAD_REV_MAX_S),
                instant(() -> {
                    transfer.setFeedPower(PRELOAD_FEED_POWER);
                    intake.setIntakeScale(PRELOAD_INTAKE_SCALE);
                    feed();
                    volleyStep = flywheelReady() ? "SHOOTING preloads" : "SHOOTING preloads (rev timed out)";
                }),
                waitMs(ms(PRELOAD_SHOOT_S)),
                // Feeding stops; the flywheel keeps revving and the turret keeps aiming.
                instant(() -> {
                    stopFeeding();
                    transfer.clearFeedPower();
                    intake.clearIntakeScale();
                    clearTrims();
                }),

                // ---- Path 2 rams into the TOP flower, intaking. Path 3 slides left so every ball gets in. ----
                instant(() -> {
                    mark("path 2 / flower");
                    intake.setIntakeScale(FLOWER_INTAKE_SCALE);
                    transfer.setIntakePower(FLOWER_TRANSFER_POWER);
                    startIntaking();
                    volleyStep = "intaking at the top flower";
                }),
                followOrTimeout(path2()),
                instant(() -> follower.hold(point2)),   // keep pushing into the flower
                waitMs(ms(FLOWER_INTAKE_S)),
                instant(() -> {
                    mark("path 3 / slide");
                    volleyStep = "intaking, sliding left";
                }),
                followOrTimeout(path3()),
                instant(() -> follower.hold(point3)),   // same depth: still pushing into the flower
                waitMs(ms(AFTER_SLIDE_INTAKE_S)),
                instant(() -> {
                    holdBalls();
                    transfer.clearIntakePower();
                    intake.clearIntakeScale();
                }),

                // ---- Path 4 to the shooting spot, shoot 4 ----
                instant(() -> {
                    mark("path 4");
                    applyTrims(SPOT_RPM_TRIM, SPOT_TURRET_TRIM_DEG);   // on now, so it's aimed on arrival
                    shooter.startShooter();
                    revTimer.reset();
                    volleyStep = "driving to the shooting spot (revved)";
                }),
                followOrTimeout(path4()),
                instant(() -> {
                    mark("volley 2");
                    follower.hold(follower.pose());
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.REVERSING);
                    volleyStep = "settling at the shooting spot";
                }),
                waitMs(ms(Math.min(UNJAM_S, SPOT_SETTLE_S))),
                instant(() -> transfer.setState(Transfer.State.OFF)),
                waitMs(ms(Math.max(0.0, SPOT_SETTLE_S - UNJAM_S))),
                waitUntil(() -> flywheelReady() || revTimer.seconds() >= SPOT_REV_MAX_S),
                instant(() -> {
                    transfer.setFeedPower(SPOT_FEED_POWER);
                    intake.setIntakeScale(SPOT_INTAKE_SCALE);
                    feed();
                    volleyStep = flywheelReady() ? "SHOOTING at the shooting spot" : "SHOOTING (rev timed out)";
                }),
                waitMs(ms(SPOT_SHOOT_S)),
                instant(() -> {
                    stopFeeding();
                    transfer.clearFeedPower();
                    intake.clearIntakeScale();
                    clearTrims();
                    shooter.idleShooter();
                    volleyStep = "-";
                }),

                // ---- Park ----
                instant(() -> {
                    mark("park");
                    parking = true;
                }),
                followOrTimeout(path5()),
                followOrTimeout(path6()),
                instant(() -> mark("done"))
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        // Same as TeleOp: every telemetry line also goes to FTC Dashboard and Panels.
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry(), PanelsTelemetry.INSTANCE.getFtcTelemetry());
        PanelsDrawing.init();   // robot pose on the Panels Field widget

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        drive = new Drive(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap, drive);
        if (Robot.USE_VISION) vision = new Vision(hardwareMap);

        follower = Constants.create(hardwareMap);

        // ===== INIT: pick alliance (X = blue, B = red), same as TeleOp =====
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) ALLIANCE = FieldConstants.Alliance.BLUE;
            if (gamepad1.bWasPressed()) ALLIANCE = FieldConstants.Alliance.RED;
            Robot.ALLIANCE = ALLIANCE;   // TeleOp keeps the same alliance

            buildPoses();
            telemetry.addData("Alliance", "%s   (X = blue, B = red)", ALLIANCE);
            telemetry.addData("Start pose", "(%.1f, %.1f, %.0f deg)  against the TOP wall",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addData("Tip detection", vision != null
                    ? String.format("Limelight, far CELL tags %d-%d, timeout %.1f s",
                        farCellFirstTag(), farCellFirstTag() + Vision.TAGS_PER_CELL - 1, TIP_TIMEOUT_S)
                    : String.format("NO CAMERA (Robot.USE_VISION off): waits until %.1f s", TIP_TIMEOUT_S));
            telemetry.addData("Status", "Ready - press START");
            PanelsDrawing.draw(start.x(), start.y(), start.heading(), Double.NaN, Double.NaN, Double.NaN);
            telemetry.update();
        }
        if (isStopRequested()) return;
        PanelsDrawing.init();   // clear the INIT drawing's trail (alliance switching moved the start pose)

        buildPoses();
        follower.setPose(start);
        follower.update();
        drive.setPose(new Pose2D(DistanceUnit.INCH, start.x(), start.y(), AngleUnit.RADIANS, start.heading()));
        syncPose();
        PoseHandoff.saveNow(start.x(), start.y(), start.heading(), 0.0, ALLIANCE);   // a fresh handoff from START on

        shooter.farShot = USE_FAR_RPM;
        shooter.getTurret().zeroAt(0.0);
        baseFlywheelBias = shooter.flywheelBias;
        baseTurretBias = shooter.turretBias;
        transfer.start();
        // intake.start() is NOT called here: the flower stays at its INIT zero until path 1 is done (opening()).

        // Path 1 off the wall right away. No aiming or flywheel until the flower is up and clear.
        matchTimer.reset();
        schedule(opening());

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            double t = matchTimer.seconds();

            // Running out of time: drop whatever is running and drive straight to the park spot.
            if (!parking && t >= PARK_AT_S) {
                parking = true;
                routineStarted = true;   // never start the routine after this
                mark("PARK_AT_S");
                Scheduler.reset();
                stopFeeding();
                transfer.clearFeedPower();
                transfer.clearIntakePower();
                intake.clearIntakeScale();
                shooter.unlockShotRpm();
                clearTrims();
                shooter.aimWhileIdle = false;
                shooter.idleShooter();
                schedule(followOrTimeout(Paths.line(follower.pose(), point6).constant(point6)));
            }

            // Flower is clear: the turret aims at the far CELL (flywheel only rolls) so the camera can watch it.
            if (!flowerClear && !parking && !Double.isNaN(flowerMovedAtS) && t - flowerMovedAtS >= FLOWER_CLEAR_S) {
                flowerClear = true;
                shooter.aimWhileIdle = true;
                shooter.idleShooter();
            }
            // Rev up ahead of the tip, so we don't wait for it and then wait again for the flywheel.
            if (flowerClear && !revving && !parking && t >= REV_START_S) startRevving();

            follower.update();
            syncPose();
            saveHandoff();   // every loop: TeleOp gets the latest pose even if this auto is cut off
            updateAim();

            // Waiting for the tip: go once it's seen (or at TIP_TIMEOUT_S).
            if (flowerClear && !routineStarted) {
                updateTipDetection(t);
                boolean tipped = tipResult.startsWith("TIPPED");
                if (!tipped && t >= TIP_TIMEOUT_S) {
                    tipResult = String.format("TIMED OUT at %.1f s (no tip seen)", t);
                    tipped = true;
                }
                if (tipped) {
                    routineStarted = true;
                    mark("go");
                    if (!revving) startRevving();   // tip came before REV_START_S: rev while driving path 1
                    shooter.aimWhileIdle = false;
                    schedule(autoRoutine());
                }
            }

            Scheduler.execute();

            intake.update();
            if (flowerClear) shooter.update();   // turret + flywheel do nothing until the flower has moved
            transfer.update();

            telemetry.addData("Alliance", ALLIANCE);
            telemetry.addData("Time", "%.1f s", t);
            telemetry.addData("Tip", "%s | far CELL tags in view %d (need %d)%s", tipResult, farCellTags,
                    TIP_MIN_TAGS, vision == null ? " | NO CAMERA" : "");
            telemetry.addData("Volley", "%s   flywheel %.0f / shot %.0f rpm", volleyStep,
                    shooter.getFlywheel().getRpm(), shooter.shotRpm() + shooter.flywheelBias);
            telemetry.addData("Timeline", timeline.length() == 0 ? "-" : timeline.toString());
            telemetry.addData("Path timeouts", "%d%s", pathTimeouts,
                    lastTimedOutPath.isEmpty() ? "" : "  (last: " + lastTimedOutPath + ")");
            if (!flowerClear) {
                telemetry.addData("Flower", Double.isNaN(flowerMovedAtS)
                        ? "at its INIT zero until path 1 is done"
                        : String.format("going UP: %.1f / %.1f s, shooter locked", t - flowerMovedAtS, FLOWER_CLEAR_S));
            }
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            }
            if (flowerClear) shooter.addTelemetry(telemetry);
            if (vision != null) vision.addTelemetry(telemetry);
            intake.addTelemetry(telemetry);
            transfer.addTelemetry(telemetry);
            PanelsDrawing.draw(follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                    flowerClear ? follower.pose().heading() + shooter.getTurret().getAngleRad()
                            + ShooterCalculator.TURRET_ZERO_OFFSET_RAD : Double.NaN,
                    lastAimX, lastAimY);
            telemetry.update();
        }

        PoseHandoff.saveNow(follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                shooter.getTurret().getAngleRad(), ALLIANCE);   // final save, written to the file now
        shooter.stop();
        intake.stop();
        transfer.stop();
        if (vision != null) vision.stop();
    }

    // ===== Tip detection =====

    /** First tag ID of the far CELL: the one that is DOWN at the start and tips up (red 30, blue 38). */
    private int farCellFirstTag() {
        return FieldConstants.aimTagFirstId(ALLIANCE, FieldConstants.HiveState.B);
    }

    /**
     * Tipped = at least TIP_MIN_TAGS of the far CELL's tags in view for TIP_CONFIRM_S in a row (gaps shorter
     * than TIP_GAP_S don't restart the count). The tags are only expected to be visible once that CELL is up.
     */
    private void updateTipDetection(double t) {
        if (vision == null) {
            farCellTags = 0;
            tipResult = String.format("waiting (no camera): goes at %.1f s", TIP_TIMEOUT_S);
            return;
        }
        farCellTags = vision.cellTagsInView(farCellFirstTag(), TIP_MAX_FRAME_AGE_MS);
        if (farCellTags >= TIP_MIN_TAGS) {
            if (Double.isNaN(tipSeenSinceS) || t - tipLastSeenS > TIP_GAP_S) tipSeenSinceS = t;
            tipLastSeenS = t;
        } else if (!Double.isNaN(tipLastSeenS) && t - tipLastSeenS > TIP_GAP_S) {
            tipSeenSinceS = Double.NaN;
        }
        if (!Double.isNaN(tipSeenSinceS) && t - tipSeenSinceS >= TIP_CONFIRM_S) {
            tipResult = String.format("TIPPED: seen at %.1f s", t);
        } else {
            tipResult = String.format("waiting %.1f / %.1f s%s", t, TIP_TIMEOUT_S,
                    Double.isNaN(tipSeenSinceS) ? "" : " (tags seen, confirming)");
        }
    }

    /** Flywheel to the shot speed (preload trims on). The turret aims in SHOOT too. */
    private void startRevving() {
        revving = true;
        applyTrims(PRELOAD_RPM_TRIM, PRELOAD_TURRET_TRIM_DEG);
        shooter.startShooter();
        revTimer.reset();
        mark("rev");
        volleyStep = routineStarted ? "revving" : "revved, waiting for the tip";
    }

    // ===== Timeline (when each step started), for timing against the alliance partner =====

    private final ElapsedTime matchTimer = new ElapsedTime();
    private final StringBuilder timeline = new StringBuilder();

    private void mark(String step) {
        if (timeline.length() > 0) timeline.append(" | ");
        timeline.append(String.format("%s %.1f", step, matchTimer.seconds()));
    }

    // ===== Path following with a stuck timeout =====

    private final ElapsedTime stuckTimer = new ElapsedTime();
    private double refX, refY, refHeading;
    private int pathTimeouts = 0;
    private String lastTimedOutPath = "";
    private int pathCounter = 0;

    /**
     * Same as Pedro's follow(follower, path), but if the robot stops making progress (moves less than
     * STUCK_MOVE_IN and turns less than STUCK_TURN_DEG) for PATH_STUCK_S, the path counts as done.
     */
    private CommandBuilder followOrTimeout(Path path) {
        final int number = ++pathCounter;
        return new CommandBuilder()
                .setStart(() -> {
                    follower.follow(path);
                    resetStuck();
                })
                .setExecute(() -> {
                    double dx = follower.pose().x() - refX;
                    double dy = follower.pose().y() - refY;
                    double dh = Math.abs(AngleUtil.wrap(follower.pose().heading() - refHeading));
                    if (Math.hypot(dx, dy) > STUCK_MOVE_IN || dh > Math.toRadians(STUCK_TURN_DEG)) {
                        resetStuck();   // still making progress
                    }
                })
                .setDone(() -> {
                    if (follower.atParametricEnd()) return true;
                    if (stuckTimer.seconds() >= PATH_STUCK_S) {
                        pathTimeouts++;
                        lastTimedOutPath = "path " + number;
                        return true;
                    }
                    return false;
                });
    }

    private void resetStuck() {
        refX = follower.pose().x();
        refY = follower.pose().y();
        refHeading = follower.pose().heading();
        stuckTimer.reset();
    }

    /** Angle helper: wrap to (-PI, PI]. */
    private static final class AngleUtil {
        static double wrap(double a) {
            while (a > Math.PI) a -= 2 * Math.PI;
            while (a <= -Math.PI) a += 2 * Math.PI;
            return a;
        }
    }

    // ===== Mechanism actions =====

    private final ElapsedTime revTimer = new ElapsedTime();
    private String volleyStep = "-";

    /**
     * Within READY_RPM of the SHOT speed. Compared to the shot rpm itself (not the flywheel's current
     * target), so it can't be fooled on the first loop, before the target has switched from idle.
     */
    private boolean flywheelReady() {
        double shotRpm = shooter.shotRpm() + shooter.flywheelBias;
        return shooter.isShooting()
                && Math.abs(shotRpm - shooter.getFlywheel().getRpm()) <= READY_RPM;
    }

    /** Trims are added to the shooter's own biases, never stacked on another volley's trims. */
    private void applyTrims(double rpmTrim, double turretTrimDeg) {
        shooter.flywheelBias = baseFlywheelBias + rpmTrim;
        shooter.turretBias = baseTurretBias + Math.toRadians(turretTrimDeg);
    }

    private void clearTrims() {
        shooter.flywheelBias = baseFlywheelBias;
        shooter.turretBias = baseTurretBias;
    }

    private void feed() {
        intake.setState(Intake.State.INTAKING);
        transfer.setState(Transfer.State.FEEDING);   // opens the gate itself
    }

    private void startIntaking() {
        intake.setState(Intake.State.INTAKING);
        transfer.setState(Transfer.State.INTAKING);
    }

    /** After a pickup: roller keeps pulling (HOLD_ROLLER_AFTER_PICKUP), transfer stopped so nothing presses on the gate. */
    private void holdBalls() {
        intake.setState(HOLD_ROLLER_AFTER_PICKUP ? Intake.State.INTAKING : Intake.State.OFF);
        transfer.setState(Transfer.State.OFF);
    }

    /** Gate closes (after Transfer's release delay), transfer and intake off. The shooter is not touched. */
    private void stopFeeding() {
        intake.setState(Intake.State.OFF);
        transfer.setState(Transfer.State.OFF);
    }

    private static long ms(double seconds) {
        return Math.round(seconds * 1000.0);
    }

    private void syncPose() {
        drive.setCachedPose(follower.pose().x(), follower.pose().y(), follower.pose().heading());
    }

    /** The auto -> TeleOp handoff (PoseHandoff): pose, turret angle and alliance, saved every loop. */
    private void saveHandoff() {
        PoseHandoff.save(follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                shooter.getTurret().getAngleRad(), ALLIANCE);
    }

    private FieldConstants.HiveState lastAimCell = null;
    private double lastAimX = Double.NaN, lastAimY = Double.NaN;

    /** The CELL on the robot's half of the field, picked the same way as TeleOp (Robot.cellForHalf). This
     *  whole auto stays on the top half, so it's the far CELL (B) the whole time, on either alliance. */
    private FieldConstants.HiveState cellForHalf(double robotY) {
        double yA = FieldConstants.aimY(ALLIANCE, FieldConstants.HiveState.A);
        double yB = FieldConstants.aimY(ALLIANCE, FieldConstants.HiveState.B);
        double middle = (yA + yB) / 2.0;
        FieldConstants.HiveState low = yA < yB ? FieldConstants.HiveState.A : FieldConstants.HiveState.B;
        FieldConstants.HiveState high = low == FieldConstants.HiveState.A ? FieldConstants.HiveState.B : FieldConstants.HiveState.A;
        if (robotY < middle - Robot.CELL_SWITCH_DEADBAND_IN) return low;
        if (robotY > middle + Robot.CELL_SWITCH_DEADBAND_IN) return high;
        if (lastAimCell != null) return lastAimCell;
        return robotY < middle ? low : high;   // first aim, right on the middle line
    }

    private void updateAim() {
        FieldConstants.HiveState cell = cellForHalf(drive.getY());
        if (cell != lastAimCell) {
            if (lastAimCell != null && vision != null) vision.reset();
            lastAimCell = cell;
        }
        double aimX = FieldConstants.aimX(ALLIANCE, cell);
        double aimY = FieldConstants.aimY(ALLIANCE, cell);
        shooter.setTarget(aimX, aimY);
        lastAimX = aimX;   // for the Panels field drawing
        lastAimY = aimY;

        if (vision != null && Robot.USE_VISION) {
            vision.update(drive.getX(), drive.getY(), drive.getHeadingRad(),
                    shooter.getTurret().getAngleRad(), shooter.getTurret().getVelocityRadPerSec(),
                    aimX, aimY, FieldConstants.aimTagFirstId(ALLIANCE, cell));
            shooter.setAimCorrection(vision.getCorrectionRad());
        } else {
            shooter.setAimCorrection(0.0);
        }
    }

    // ===== Paths =====

    private static Path noBrake(Path p) {
        return p.with(Constants.foresightConfig.brakeAtEnd.at(false));
    }

    /** Forward off the wall to the preload spot. */
    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    /** Diagonally into the TOP flower. */
    public Path path2() {
        Path p = Paths.line(point1, point2).constant(point2);
        return RAM_FLOWER ? noBrake(p) : p;
    }

    /** Slide left along the flower, same depth, so every ball gets in. */
    public Path path3() {
        return Paths.line(point2, point3).constant(point3);
    }

    /** Back to the shooting spot. */
    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    /** Toward park, turning from the shooting heading to the park heading on the way. */
    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point6);
    }

    /** Backs into the park spot already facing the park heading. */
    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }
}
