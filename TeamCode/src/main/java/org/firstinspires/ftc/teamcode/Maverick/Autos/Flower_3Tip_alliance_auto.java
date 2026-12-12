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
import org.firstinspires.ftc.teamcode.Maverick.PoseHandoff;
import org.firstinspires.ftc.teamcode.Maverick.PanelsDrawing;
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
 * Alliance 3-tip auto: we do 2 flower tips, the partner does the GARDEN (PedroPathing_Paths/3_Tip_Us.pp.json).
 * Starts at the TOP of the field.
 *
 *  START   Flower moves. Nothing else runs for FLOWER_CLEAR_S. Then rev and shoot the 4 preloads.
 *          The shooter stays ON (aiming + revved) afterwards.
 *  1-2     Path 1, then path 2 into the TOP flower. Intake + shoot from the flower (balls go straight
 *          through), then the optional half-and-half finish. Shooter idles after.
 *  3-4     Path 3 down to the SIDE flower, path 4 rams in, intake SIDE_INTAKE_S.
 *  5-6     Path 5 backs out. Path 6 to the shooting spot, the shooter revs + aims from the START of path 6.
 *          Shoot 4 at the end of path 6.
 *  7       Park. At PARK_AT_S, anything still running is dropped and it parks directly.
 *
 * Every volley has its own trims, rev / ready / unjam / settle times, shoot time, feed power and intake
 * power, so each can be tuned on its own (live in Panels: this class is @Configurable).
 */
@Configurable
@Autonomous(name = "Flower_3Tip_alliance_auto", group = "Autonomous", preselectTeleOp = "18121 Maverick TeleOp")
public class Flower_3Tip_alliance_auto extends LinearOpMode {

    // =============================================================================================
    // START
    // =============================================================================================
    public static double FLOWER_CLEAR_S = 1.63;       // at START: move flower, wait this long before ANYTHING else runs
    public static boolean START_FLOWER_OPEN = true;   // flower position for the whole auto (true = same as the 2-tip)
    public static boolean USE_FAR_RPM = false;        // only used when Shooter.USE_SHOT_MAP is false

    // ===== Volley 1: preloads, at the start pose =====
    public static double PRELOAD_RPM_TRIM = 0.0;         // rpm added to the shot speed (negative = lower)
    public static double PRELOAD_TURRET_TRIM_DEG = 0.0;  // turret aim (negative = more RIGHT, + = left)
    public static double PRELOAD_UNJAM_S = 0.08;         // transfer backwards first, so the gate can open
    public static double PRELOAD_READY_RPM = 40.0;       // feed once the flywheel is within this of the shot rpm
    public static double PRELOAD_REV_MAX_S = 1.3;        // safety: feed anyway after this long
    public static double PRELOAD_SHOOT_S = 3.93;         // gate open + feeding
    public static double PRELOAD_FEED_POWER = 0.6;       // transfer power while feeding (1.0 = max)
    public static double PRELOAD_INTAKE_SCALE = 1.0;     // intake roller while feeding (1.0 = full)

    // =============================================================================================
    // TOP FLOWER (end of path 2): intake + shoot from the flower
    // =============================================================================================
    public static boolean RAM_TOP_FLOWER = true;         // path 2 doesn't brake at its end: hits the flower at speed
    public static boolean TOP_FEED_DURING_PATH2 = true;  // true: intake + feed from the START of path 2
                                                         // false: intake only on path 2, feeding starts on arrival
    public static double TOP_RPM_TRIM = -74.67;          // (2-tip value for this flower: it shot high and left)
    public static double TOP_TURRET_TRIM_DEG = -7.0;
    public static double TOP_READY_RPM = 40.0;           // before feeding starts (shooter is already revved)
    public static double TOP_REV_MAX_S = 1.3;
    public static double TOP_INTAKE_SHOOT_S = 4.0;       // at the flower: intaking AND feeding
    public static double TOP_FEED_POWER = 0.6;           // transfer power while feeding here
    public static double TOP_INTAKE_SCALE = 1.0;         // intake roller here (1.0 = full)
    // Half-and-half finish (from the 2-tip): feed, pause + side step, feed the rest. Off = skip it.
    public static boolean TOP_HALF_AND_HALF = true;
    public static double TOP_FIRST_HALF_S = 0.5;         // feeding before the side step
    public static double TOP_MID_MOVE_RIGHT_IN = 3.0;    // side step to the robot's RIGHT (negative = left).
                                                         // 3.0 is the same move the 2-tip makes
    public static double TOP_MID_MOVE_S = 0.23;          // time allowed for the side step
    public static double TOP_SECOND_HALF_S = 0.5;        // feeding after the side step
    public static double TOP_SECOND_HALF_FEED_POWER = 0.75;
    public static boolean TOP_IDLE_SHOOTER_AFTER = true; // true: flywheel idles on paths 3-5 (revs again on path 6)

    // =============================================================================================
    // SIDE FLOWER (end of path 4): intake only
    // =============================================================================================
    public static boolean RAM_SIDE_FLOWER = true;        // path 4 doesn't brake at its end
    public static boolean SIDE_INTAKE_FROM_PATH3 = false;// true: intake on from the start of path 3, false: path 4
    public static double SIDE_INTAKE_S = 2.10;           // intake time at the flower
    public static double SIDE_INTAKE_SCALE = 1.0;        // intake roller (1.0 = full)
    public static double SIDE_TRANSFER_POWER = 0.75;     // transfer while intaking (0.75 = the normal intaking power)
    public static boolean SIDE_HOLD_ROLLER_AFTER = true; // keep the roller on while driving away (pulls in a half-in
                                                         // ball); the transfer always stops so nothing jams the gate

    // =============================================================================================
    // Volley 3: end of path 6 (revs + aims from the START of path 6)
    // =============================================================================================
    public static double FINAL_RPM_TRIM = 0.0;
    public static double FINAL_TURRET_TRIM_DEG = 0.0;
    public static double FINAL_SETTLE_S = 0.3;           // hold still this long after stopping (unjam runs during it)
    public static double FINAL_UNJAM_S = 0.08;
    public static double FINAL_READY_RPM = 40.0;
    public static double FINAL_REV_MAX_S = 1.3;          // counted from the start of path 6
    public static double FINAL_SHOOT_S = 4.06;
    public static double FINAL_FEED_POWER = 0.6;
    public static double FINAL_INTAKE_SCALE = 1.0;

    // =============================================================================================
    // Safety
    // =============================================================================================
    // At this many seconds after START, whatever is still running is dropped and the robot drives
    // straight from where it is to the park spot (point 7). Auto is 30 s; leave time for the drive.
    public static double PARK_AT_S = 28.85;
    // If the robot doesn't move more than STUCK_MOVE_IN (or turn STUCK_TURN_DEG) for PATH_STUCK_S while
    // following a path, that path is ended and the routine moves on.
    public static double PATH_STUCK_S = 0.60;
    public static double STUCK_MOVE_IN = 1.0;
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
    private double baseFlywheelBias, baseTurretBias;   // the shooter's own biases; trims are added to these

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // RED poses (from 3_Tip_Us in Pedro). For BLUE, they're mirrored in buildPoses() after INIT.
    private static final double[][] RED_POSES = {
            {62.5657, 133.4499, 180},       // start   (top of the field)
            {60.0551, 120.8429, 90},        // point1
            {46.5452, 129.4188, 90},        // point2  TOP flower: intake + shoot
            {17.1487, 47.2043, 180},        // point3
            {12.0765, 47.2149, 180},        // point4  SIDE flower: intake
            {25.3667, 47.3675, -179.3424},  // point5  backed out
            {40.4353, 17.5693, 90},         // point6  shoot here
            {9.8174, 96.2661, 0},           // point7  park
    };

    private Pose start, point1, point2, point3, point4, point5, point6, point7;

    /** RED uses the poses as-is; BLUE uses the field mirror (x, y, h) -> (144 - x, 144 - y, h + 180). */
    private Pose allianceAware(double[] p) {
        if (ALLIANCE == FieldConstants.Alliance.RED) return poseFactory.of(p[0], p[1], p[2]);
        return poseFactory.of(2 * FieldConstants.FIELD_CENTER - p[0], 2 * FieldConstants.FIELD_CENTER - p[1], p[2] + 180.0);
    }

    private void buildPoses() {
        start  = allianceAware(RED_POSES[0]);
        point1 = allianceAware(RED_POSES[1]);
        point2 = allianceAware(RED_POSES[2]);
        point3 = allianceAware(RED_POSES[3]);
        point4 = allianceAware(RED_POSES[4]);
        point5 = allianceAware(RED_POSES[5]);
        point6 = allianceAware(RED_POSES[6]);
        point7 = allianceAware(RED_POSES[7]);
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // (This routine isn't scheduled until the flower has had FLOWER_CLEAR_S: see runOpMode.)

                // ---- Volley 1: preloads. The shooter stays ON afterwards (aiming + revved). ----
                instant(() -> mark("preloads")),
                revAndShoot(PRELOAD_RPM_TRIM, PRELOAD_TURRET_TRIM_DEG, PRELOAD_UNJAM_S, PRELOAD_READY_RPM,
                        PRELOAD_REV_MAX_S, PRELOAD_SHOOT_S, PRELOAD_FEED_POWER, PRELOAD_INTAKE_SCALE),
                instant(() -> {
                    stopFeeding();               // gate closes, transfer + intake off
                    shooter.startShooter();      // flywheel + turret stay on
                    volleyStep = "shooter on, driving to the top flower";
                }),

                // ---- Path 1, then path 2 into the TOP flower ----
                instant(() -> mark("path 1")),
                followOrTimeout(path1()),
                instant(() -> {
                    mark("path 2 / top flower");
                    applyTrims(TOP_RPM_TRIM, TOP_TURRET_TRIM_DEG);
                    intake.setIntakeScale(TOP_INTAKE_SCALE);
                    transfer.setFeedPower(TOP_FEED_POWER);
                    revTimer.reset();
                    if (TOP_FEED_DURING_PATH2) {
                        feed();
                        volleyStep = "SHOOTING while driving into the top flower";
                    } else {
                        startIntaking();
                        volleyStep = "intaking on the way to the top flower";
                    }
                }),
                followOrTimeout(path2()),
                instant(() -> follower.hold(point2)),   // keep pushing into the flower
                // Feeding only starts once the flywheel is ready (already revved, so normally instant)
                waitUntil(() -> flywheelReady(TOP_READY_RPM) || revTimer.seconds() >= TOP_REV_MAX_S),
                instant(() -> {
                    feed();
                    volleyStep = "SHOOTING while intaking at the top flower";
                }),
                waitMs(ms(TOP_INTAKE_SHOOT_S)),
                // ---- Optional half-and-half finish, from wherever the robot is now (not inside the flower) ----
                instant(() -> follower.hold(follower.pose())),
                TOP_HALF_AND_HALF ? topHalfAndHalf() : (Command) instant(() -> { }),
                instant(() -> {
                    stopFeeding();
                    transfer.clearFeedPower();
                    intake.clearIntakeScale();
                    shooter.unlockShotRpm();
                    clearTrims();
                    if (TOP_IDLE_SHOOTER_AFTER) shooter.idleShooter();
                    volleyStep = "-";
                }),

                // ---- Path 3, path 4 into the SIDE flower, intake ----
                instant(() -> {
                    mark("path 3");
                    if (SIDE_INTAKE_FROM_PATH3) startSideIntake();
                }),
                followOrTimeout(path3()),
                instant(() -> {
                    mark("path 4 / side flower");
                    startSideIntake();
                }),
                followOrTimeout(path4()),
                instant(() -> follower.hold(point4)),   // keep pushing into the flower
                waitMs(ms(SIDE_INTAKE_S)),
                instant(() -> {
                    // transfer stops so the balls don't jam against the gate
                    intake.setState(SIDE_HOLD_ROLLER_AFTER ? Intake.State.INTAKING : Intake.State.OFF);
                    transfer.setState(Transfer.State.OFF);
                    transfer.clearIntakePower();
                    volleyStep = "-";
                }),

                // ---- Path 5 backs out. Path 6: shooter revs + aims from its START ----
                instant(() -> mark("path 5")),
                followOrTimeout(path5()),
                instant(() -> {
                    mark("path 6 (revving)");
                    intake.clearIntakeScale();
                    applyTrims(FINAL_RPM_TRIM, FINAL_TURRET_TRIM_DEG);
                    shooter.startShooter();
                    revTimer.reset();
                    volleyStep = "revving + aiming while driving path 6";
                }),
                followOrTimeout(path6()),

                // ---- Volley 3: hold, settle (unjam runs during it), wait for speed, shoot ----
                instant(() -> {
                    mark("final volley");
                    follower.hold(follower.pose());
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.REVERSING);
                    volleyStep = "settling";
                }),
                waitMs(ms(Math.min(FINAL_UNJAM_S, FINAL_SETTLE_S))),
                instant(() -> transfer.setState(Transfer.State.OFF)),
                waitMs(ms(Math.max(0.0, FINAL_SETTLE_S - FINAL_UNJAM_S))),
                waitUntil(() -> flywheelReady(FINAL_READY_RPM) || revTimer.seconds() >= FINAL_REV_MAX_S),
                instant(() -> {
                    intake.setIntakeScale(FINAL_INTAKE_SCALE);
                    transfer.setFeedPower(FINAL_FEED_POWER);
                    feed();
                    volleyStep = flywheelReady(FINAL_READY_RPM) ? "SHOOTING" : "SHOOTING (rev timed out)";
                }),
                waitMs(ms(FINAL_SHOOT_S)),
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
                followOrTimeout(path7()),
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
            telemetry.addData("Start pose", "(%.1f, %.1f, %.0f deg)  TOP of the field",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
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
        intake.start();
        transfer.start();
        intake.setFlowerOpen(START_FLOWER_OPEN);   // flower moves first, before the turret may aim

        // Nothing else runs until the flower is in position: no driving, no aiming, no flywheel.
        matchTimer.reset();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            // Running out of time: drop whatever is running and drive straight to the park spot.
            if (!parking && matchTimer.seconds() >= PARK_AT_S) {
                parking = true;
                mark("PARK_AT_S");
                Scheduler.reset();
                stopFeeding();
                transfer.clearFeedPower();
                transfer.clearIntakePower();
                intake.clearIntakeScale();
                shooter.unlockShotRpm();
                clearTrims();
                shooter.idleShooter();
                schedule(followOrTimeout(Paths.line(follower.pose(), point7).constant(point7)));
            }

            if (!flowerClear && matchTimer.seconds() >= FLOWER_CLEAR_S) {
                flowerClear = true;
                schedule(autoRoutine());
            }

            follower.update();
            syncPose();
            saveHandoff();   // every loop: TeleOp gets the latest pose even if this auto is cut off
            updateAim();

            Scheduler.execute();

            intake.update();
            if (flowerClear) shooter.update();   // turret + flywheel do nothing until the flower has moved
            transfer.update();

            telemetry.addData("Alliance", ALLIANCE);
            telemetry.addData("Time", "%.1f s", matchTimer.seconds());
            telemetry.addData("Volley", "%s   flywheel %.0f / shot %.0f rpm", volleyStep,
                    shooter.getFlywheel().getRpm(), shooter.shotRpm() + shooter.flywheelBias);
            telemetry.addData("Timeline", timeline.length() == 0 ? "-" : timeline.toString());
            telemetry.addData("Path timeouts", "%d%s", pathTimeouts,
                    lastTimedOutPath.isEmpty() ? "" : "  (last: " + lastTimedOutPath + ")");
            if (!flowerClear) {
                telemetry.addData("Flower", "WAITING %.1f / %.1f s, everything locked",
                        matchTimer.seconds(), FLOWER_CLEAR_S);
            }
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            }
            if (flowerClear) shooter.addTelemetry(telemetry);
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
     * One full volley from a standstill:
     *  1. Trims on, flywheel on, transfer backwards unjamS (intake off) so the balls stop pressing on the gate.
     *  2. Wait until the flywheel is within readyRpm of the shot rpm (revMaxS at most, counted from step 1).
     *  3. Gate open + transfer / intake feed for shootS at feedPower / intakeScale.
     * Nothing is turned off at the end: the caller decides what stays on.
     */
    private Command revAndShoot(double rpmTrim, double turretTrimDeg, double unjamS, double readyRpm,
                                double revMaxS, double shootS, double feedPower, double intakeScale) {
        return sequential(
                instant(() -> {
                    applyTrims(rpmTrim, turretTrimDeg);
                    shooter.startShooter();
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.REVERSING);
                    revTimer.reset();
                    volleyStep = "unjam + rev";
                }),
                waitMs(ms(unjamS)),
                instant(() -> {
                    transfer.setState(Transfer.State.OFF);
                    volleyStep = "rev: waiting for flywheel";
                }),
                waitUntil(() -> flywheelReady(readyRpm) || revTimer.seconds() >= revMaxS),
                instant(() -> {
                    intake.setIntakeScale(intakeScale);
                    transfer.setFeedPower(feedPower);
                    feed();
                    volleyStep = flywheelReady(readyRpm) ? "SHOOTING" : "SHOOTING (rev timed out)";
                }),
                waitMs(ms(shootS)),
                instant(() -> {
                    transfer.clearFeedPower();
                    intake.clearIntakeScale();
                    clearTrims();
                })
        );
    }

    /**
     * Top-flower finish (same as the 2-tip's half-and-half). Already feeding, so no unjam or re-rev:
     * feed TOP_FIRST_HALF_S, pause the transfer (gate stays open, flywheel stays at the locked speed),
     * side step TOP_MID_MOVE_RIGHT_IN, then feed TOP_SECOND_HALF_S at TOP_SECOND_HALF_FEED_POWER.
     */
    private Command topHalfAndHalf() {
        return sequential(
                instant(() -> {
                    shooter.startShooter();
                    shooter.lockShotRpm();   // keep this exact speed for the whole finish, even after the move
                    feed();
                    volleyStep = "SHOOTING (1st half)";
                }),
                waitMs(ms(TOP_FIRST_HALF_S)),
                instant(() -> {
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.HOLD_OPEN);
                    follower.hold(sideStepPose(follower.pose(), TOP_MID_MOVE_RIGHT_IN));
                    volleyStep = "paused: side step";
                }),
                waitMs(ms(TOP_MID_MOVE_S)),
                instant(() -> {
                    transfer.setFeedPower(TOP_SECOND_HALF_FEED_POWER);
                    feed();
                    volleyStep = "SHOOTING (2nd half)";
                }),
                waitMs(ms(TOP_SECOND_HALF_S))
        );
    }

    private void startSideIntake() {
        intake.setIntakeScale(SIDE_INTAKE_SCALE);
        transfer.setIntakePower(SIDE_TRANSFER_POWER);
        startIntaking();
        volleyStep = "intaking (side flower)";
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

    /**
     * Within readyRpm of the SHOT speed. Compared to the shot rpm itself (not the flywheel's current
     * target), so it can't be fooled on the first loop, before the target has switched from idle.
     */
    private boolean flywheelReady(double readyRpm) {
        double shotRpm = shooter.shotRpm() + shooter.flywheelBias;
        return shooter.isShooting()
                && Math.abs(shotRpm - shooter.getFlywheel().getRpm()) <= readyRpm;
    }

    private void feed() {
        intake.setState(Intake.State.INTAKING);
        transfer.setState(Transfer.State.FEEDING);   // opens the gate itself
    }

    private void startIntaking() {
        intake.setState(Intake.State.INTAKING);
        transfer.setState(Transfer.State.INTAKING);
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

    /** The CELL on the robot's half of the field, picked the same way as TeleOp (Robot.cellForHalf): it looks up
     *  where CELL A and CELL B are for THIS alliance, so it's right on BLUE too (there CELL A is the high one).
     *  Inside Robot.CELL_SWITCH_DEADBAND_IN of the middle it keeps the CELL it already had. */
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
        // New target CELL: forget the vision correction learned on the old one.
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

    /** The pose `inches` to the robot's right of p (same heading). Right of heading h = (sin h, -cos h). */
    private static Pose sideStepPose(Pose p, double inches) {
        double h = p.heading();
        return new Pose(p.x() + inches * Math.sin(h), p.y() - inches * Math.cos(h), h);
    }

    private static Path noBrake(Path p) {
        return p.with(Constants.foresightConfig.brakeAtEnd.at(false));
    }

    // ===== Paths (from 3_Tip_Us.pp.json) =====

    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path path2() {   // into the TOP flower
        Path p = Paths.line(point1, point2).constant(point2);
        return RAM_TOP_FLOWER ? noBrake(p) : p;
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path path4() {   // into the SIDE flower
        Path p = Paths.line(point3, point4).constant(point4);
        return RAM_SIDE_FLOWER ? noBrake(p) : p;
    }

    public Path path5() {   // back out
        return Paths.line(point4, point5).reverseTangent();
    }

    public Path path6() {   // to the shooting spot
        return Paths.line(point5, point6).constant(point6);
    }

    public Path path7() {   // park
        return Paths.line(point6, point7).constant(point7);
    }
}
