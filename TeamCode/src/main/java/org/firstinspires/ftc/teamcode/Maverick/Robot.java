package org.firstinspires.ftc.teamcode.Maverick;

import com.bylazar.configurables.annotations.Configurable;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.ShootingSpotDrive;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.BrownoutGuard;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.WallOdometryFix;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.ShooterCalculator;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Turret;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Vision.Vision;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Vision.LimelightPoseCorrection;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import java.util.List;

/**
 * Controls: TWO_DRIVER picks the scheme.
 * Both schemes: Circle (B) on either gamepad toggles the flower up / down.
 * Both schemes: D-pad right on either gamepad puts the flower arm in BLOCKER (Intake.FLOWER_BLOCKER_POSITION,
 *               a little below up, to block other robots' shots); press again to go back to up / down.
 *               B while in BLOCKER leaves it and flips up / down as usual.
 * Both schemes: AUTO SHOOT (Robot.AUTO_SHOOT): hold RT (or RB = fixed shot) to shoot. It revs the flywheel
 *               and aims; once the flywheel is within AUTO_SHOOT_RPM (40) of target and the turret is aimed,
 *               it feeds by itself until RT / RB is let go. The controller vibrates while balls are actually
 *               being shot. RT alone shoots while driving; RT + A shoots locked in place.
 *               AUTO_SHOOT = false: rev with RT, it vibrates when at speed, A feeds at once (the old way).
 * Both schemes: while A (Cross) is held, Pedro holds the robot in place (no driving). With AUTO_SHOOT on,
 *               that's all A does.
 * Both schemes: RB (hold) = FIXED SHOT: like RT, but the flywheel runs at the shot map's speed for
 *               Shooter.FIXED_SHOT_DISTANCE_IN (48 in), whatever odometry says. Auto shoots like RT.
 *               The turret stays where it was when RB was pressed (no tracking) until RB is released
 *               (Shooter.FIXED_SHOT_HOLDS_TURRET).

 * Both schemes (TESTING, ShootingSpots / ShootingSpotDrive, all editable in Panels):
 *               X (hold) = Pedro drives to the best shooting spot on our side and holds it while X is held.
 *               Tap X once, then hold = the double-tap spot. Right stick press = this trip goes to the OTHER
 *               side (robot is on the side where the HIVE is tipped down). Let go of X or move a stick = cancel.
 *               While driving it revs to the spot's own rpm (ShootingSpots.*_RPM) and the turret aims; once it
 *               holds the spot it feeds until X is let go (ShootingSpots.SHOOT_AT_SPOT).

 * Both schemes (TESTING): the PS4 / PS5 light bar shows the state (ControllerLights): purple = auto-driving,
 *               green = at speed and aimed, yellow = revving, alliance color = anything else.
 *               Push the robot flat into a wall (left stick into it, no turning) and the odometry fixes the
 *               distance from that wall and the heading by itself (WallOdometryFix, RobotSize).
 *               Battery at 9 V: the drive is turned down for a moment (BrownoutGuard).

 * TWO_DRIVER = true (driver + operator)
 *   DRIVER (gamepad 1):   sticks drive, LT intake, LB outtake, D-pad down reset odometry (in the GARDEN corner),
 *                         right stick press switch CELL (only when AUTO_CELL is false).
 *                         INIT: X = blue, B = red, Y = start from the auto's pose / the test pose
 *                         (the start pose is set during INIT; see PoseHandoff for when the auto's pose is used).
 *   OPERATOR (gamepad 2): RT (hold) shoot: revs + turret aims, then feeds by itself once at speed (AUTO SHOOT),
 *                         Y toggle the gate open / closed,
 *                         A (hold) hold the robot in place (AUTO_SHOOT off: A also feeds),
 *                         Back switch CLOSE / FAR speed (1 rumble = CLOSE, 2 = FAR).
 * The gate opens only on the operator's Y. Driver intake / outtake closes it (and it stays closed), so
 * In-taking always stacks balls against the gate. While it's feeding the intake runs too, and the
 * driver's LT / LB don't change anything (the gate stays open).

 * TWO_DRIVER = false (old one-driver scheme, everything on gamepad 1)
 *   sticks drive, LT intake, LB outtake, RT (hold) shoot: revs, then once at speed opens the gate and feeds
 *   (same sequence as the autos) until RT is let go, A (hold) hold the robot in place, D-pad up manual gate toggle, Back CLOSE / FAR, D-pad down reset odometry (GARDEN corner),
 *   right stick press switch CELL (only when AUTO_CELL is false).
 */
@TeleOp(name = "18121 Maverick TeleOp", group = "Robot")
@Configurable   // Panels: settings editable live
public class Robot extends OpMode {

    // CONTROL SCHEME: true = driver (gamepad 1) + operator (gamepad 2), false = the old one-driver scheme.
    public static boolean TWO_DRIVER = false;

    public enum RobotState {   // one-driver scheme only
        IDLE,
        INTAKING,
        OUTTAKING,
        SPIN_UP,    // RT: flywheel and turret only; intake and transfer carry on as if RT were not pressed
        FEEDING     // A: gate open, transfer and intake push balls into the flywheel
    }
    public static FieldConstants.Alliance ALLIANCE = FieldConstants.Alliance.RED;   // pick in INIT: X = blue, B = red
    public static boolean USE_FIELD_TARGET = true;   // false: aim at TARGET_X / TARGET_Y as set (testing)

    // At START the flower moves first; the turret and flywheel do nothing until it has had this long, so the
    // turret can't aim into it. Same as the autos (Flower_2Tip_auto.FLOWER_CLEAR_S).
    public static double FLOWER_CLEAR_S = 1.63;
    private final ElapsedTime flowerTimer = new ElapsedTime();

    // AUTO CELL: aim at the CELL on our half of the field (split at y = 72, between the two CELLs).
    // false = manual: right stick press switches the CELL.
    public static boolean AUTO_CELL = true;
    public static double CELL_SWITCH_DEADBAND_IN = 6.0;   // must be this far past the middle line before it switches

    // VISION KILL SWITCH: false = odometry-only aiming. If false at INIT the Limelight isn't even opened,
    // so the robot also runs with the camera unplugged or missing from the configuration.
    public static boolean USE_VISION = true;

    // Pedro frame: field center is (72, 72). Overwritten every loop while USE_FIELD_TARGET is true.
    public static double TARGET_X = FieldConstants.FIELD_CENTER;
    public static double TARGET_Y = FieldConstants.FIELD_CENTER;

    private List<LynxModule> hubs;

    private Drive drive;
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Vision vision;   // null when USE_VISION was false at INIT
    private LimelightPoseCorrection llPose;   // TESTING: on / off with LimelightPoseCorrection.ENABLED (Panels)

    private boolean holdingPosition = false;
    private Pose holdPose = new Pose(0, 0, 0);
    private final ShootingSpotDrive spotDrive = new ShootingSpotDrive();   // TESTING: X = drive to a shooting spot
    private boolean spotDriving = false;
    private boolean spotShoot = false, spotFeed = false;   // auto-drive revs / feeds this loop
    private BrownoutGuard brownout;                                         // TESTING: drive turned down at 9 V
    private BatteryTracker battery;                                         // TESTING: battery log + live graph
    private final WallOdometryFix wallFix = new WallOdometryFix();          // TESTING: odometry fix on wall touches
    private final ControllerLights lights = new ControllerLights();         // TESTING: PS4 / PS5 light bar colors

    // ===== Start pose (set during INIT, see init_loop) =====
    private PoseHandoff.Record handoff;      // the auto's saved pose; null = no auto has ever saved one
    private boolean useAutoPose = false;     // INIT choice: the auto's pose (true) or the test start pose
    private boolean poseIsLive = false;      // the Pinpoint kept counting from the auto: its live pose is used as is
    private boolean wroteSavedPose = false;  // the Pinpoint had been reset, so the auto's saved pose was written in
    private boolean startPoseSet = false;    // the Pinpoint reads back the chosen start pose
    private final ElapsedTime poseWriteTimer = new ElapsedTime();
    // MATCH TIMER: TeleOp stops itself this long after START (2:00 match + 1 s), like the FTC timer would.
    // stop() still runs, so the pose is saved and every motor is turned off. AUTO_END = false: runs forever.
    public static boolean AUTO_END = true;
    public static double MATCH_END_S = 121.0;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private static final double POSE_SET_TOL_IN = 0.5, POSE_SET_TOL_DEG = 1.0;

    private RobotState robotState = RobotState.IDLE;   // one-driver scheme only
    private FieldConstants.HiveState hiveState = FieldConstants.HiveState.A;   // picked by field half (AUTO_CELL) or Back

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry(), PanelsTelemetry.INSTANCE.getFtcTelemetry());
        PanelsDrawing.init();   // robot pose on the Panels Field widget
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        // Auto -> TeleOp handoff (PoseHandoff): if an AUTO saved a pose recently, DON'T reset the Pinpoint: it
        // keeps the live odometry count from the auto. Read from the file if the app restarted since the auto
        // (statics wiped). Anything else (a pose saved by an earlier TeleOp run) is ignored: TeleOp starts
        // from the test start pose, with the turret at home.
        handoff = PoseHandoff.load();
        if (handoff != null && handoff.source != PoseHandoff.Source.AUTO) handoff = null;
        useAutoPose = handoff != null && handoff.isFresh();
        if (useAutoPose) ALLIANCE = handoff.alliance;   // same alliance as the auto (X / B still change it)

        drive = new Drive(hardwareMap, useAutoPose);
        follower = Constants.create(hardwareMap, useAutoPose);
        drive.usePedroLocalizer(follower.localizer);   // PedroLocalization.PedroPathing_Localization picks Pedro or the Pinpoint
        setDriveMotorDirections();
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap, drive);
        shooter.useTeleopAngleBias = true;   // TeleOp only: ShooterCalculator.Angle*ShotMap turret biases
        if (USE_VISION) vision = Vision.create(hardwareMap);   // null if there's no Limelight in the configuration
        llPose = new LimelightPoseCorrection(hardwareMap);   // does nothing to the pose while ENABLED is false
        brownout = new BrownoutGuard(hardwareMap);
        battery = new BatteryTracker(hardwareMap, "TeleOp");

        poseWriteTimer.reset();

        spotDrive.setTakeOver(this::giveDriveToPedro);
        ShootingSpotDrive.warmUp();   // so the first X press plans its route quickly

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) ALLIANCE = FieldConstants.Alliance.BLUE;
        if (gamepad1.bWasPressed()) ALLIANCE = FieldConstants.Alliance.RED;
        if (gamepad1.yWasPressed() && handoff != null) useAutoPose = !useAutoPose;   // driver override

        // The start pose is set HERE, during INIT, and kept set until START (re-written if it doesn't read back).
        startPoseSet = applyStartPose(false);

        telemetry.addData("Alliance", "%s   (X = blue, B = red)", ALLIANCE);
        if (useAutoPose) {
            telemetry.addData("Start pose", "FROM %s (saved %.0f s ago%s)   Y = use the test start instead",
                    handoff.source, handoff.ageS(), handoff.isFresh() ? "" : ", " + handoff.staleReason() + ", forced with Y");
            telemetry.addData("Odometry source", poseIsLive && !wroteSavedPose
                    ? "LIVE: the Pinpoint kept counting from the auto"
                    : "SAVED: the Pinpoint was reset, the auto's last live pose was written in");
            if (handoff.alliance != ALLIANCE) {
                telemetry.addData("WARNING", "the auto ran as %s, TeleOp is set to %s", handoff.alliance, ALLIANCE);
            }
        } else {
            telemetry.addData("Start pose", "TEST START%s",
                    handoff == null ? " (no auto pose saved)"
                            : handoff.isFresh() ? " (auto pose turned off with Y)   Y = use the auto's pose"
                            : " (auto pose not used: " + handoff.staleReason() + ")   Y = use it anyway");
        }
        telemetry.addData("Odometry", startPoseSet ? "SET"
                : drive.isOdometryReady() ? "setting..." : "Pinpoint " + drive.odometryStatus() + ": waiting");
        drive.addTelemetry(telemetry);
        battery.initLoop(gamepad1);            // TESTING: D-pad left / right = battery number
        battery.addInitTelemetry(telemetry);
        if (vision != null) vision.checkCamera();   // INIT only: this request can stall the loop
        else if (USE_VISION) telemetry.addData("WARNING", "no Limelight in the robot configuration: aiming on odometry only");
        telemetry.update();
    }

    /** The start pose picked in INIT: the auto's saved pose, or the test start pose for ALLIANCE. */
    private Pose2D chosenStartPose() {
        if (useAutoPose) {
            return new Pose2D(DistanceUnit.INCH, handoff.xIn, handoff.yIn, AngleUnit.RADIANS, handoff.headingRad);
        }
        return new Pose2D(DistanceUnit.INCH, FieldConstants.testStartX(ALLIANCE), FieldConstants.testStartY(ALLIANCE),
                AngleUnit.DEGREES, FieldConstants.testStartDeg(ALLIANCE));
    }

    /**
     * Reads the Pinpoint and, if it isn't at the chosen start pose, writes the pose to it (and to Pedro).
     * Writes only once the Pinpoint has finished calibrating (a write during calibration is lost) and at most
     * every 100 ms, unless force. Returns true when the Pinpoint reads back the chosen pose.
     */
    private boolean applyStartPose(boolean force) {
        Pose2D want = chosenStartPose();
        drive.updatePose();
        // From the auto: if the Pinpoint is still counting (its pose is near the auto's last saved one), keep
        // its live pose exactly as it is. Only if it was reset / lost power is the saved pose written in.
        poseIsLive = useAutoPose && drive.isOdometryReady()
                && handoff.matches(drive.getX(), drive.getY(), drive.getHeadingRad());
        if (poseIsLive) return true;
        double errIn = Math.hypot(drive.getX() - want.getX(DistanceUnit.INCH), drive.getY() - want.getY(DistanceUnit.INCH));
        double errDeg = Math.abs(Math.toDegrees(AngleUnit.normalizeRadians(
                drive.getHeadingRad() - want.getHeading(AngleUnit.RADIANS))));
        boolean ready = drive.isOdometryReady();
        boolean matches = ready && errIn <= POSE_SET_TOL_IN && errDeg <= POSE_SET_TOL_DEG;
        if (!matches && (force || (ready && poseWriteTimer.milliseconds() >= 100))) {
            if (useAutoPose) wroteSavedPose = true;
            drive.setPose(want);
            follower.setPose(new Pose(want.getX(DistanceUnit.INCH), want.getY(DistanceUnit.INCH),
                    want.getHeading(AngleUnit.RADIANS)));
            poseWriteTimer.reset();
        }
        return matches;
    }

    @Override
    public void start() {
        // Normally already set in INIT; this only writes if START came before it read back.
        applyStartPose(true);
        battery.start();
        matchTimer.reset();   // the 2:01 clock starts at START
        drive.setDriverForward(FieldConstants.driverForwardRad(ALLIANCE));
        follower.setPose(new Pose(drive.getX(), drive.getY(), drive.getHeadingRad()));
        shooter.getTurret().zeroAt(useAutoPose ? handoff.turretRad : 0.0);   // test start: turret at home
        intake.start();
        flowerTimer.reset();   // the flower starts moving now; the shooter waits FLOWER_CLEAR_S
        transfer.start();
        gamepad1.bWasPressed();   // discard the INIT "B = red" press so it doesn't toggle the flower
        gamepad2.bWasPressed();
        gamepad1.aWasPressed();   // discard the A press from connecting the gamepad (Start + A) so it doesn't reset heading
        gamepad1.dpadRightWasPressed();   // discard INIT battery-number presses so they don't toggle the flower blocker
        gamepad1.dpadLeftWasPressed();
        gamepad1.dpadDownWasPressed();    // ...and any other INIT press: D-pad down would reset the pose to the corner
        gamepad1.dpadUpWasPressed();
        gamepad1.backWasPressed();
        gamepad1.rightStickButtonWasPressed();
        gamepad2.dpadRightWasPressed();
        gamepad2.yWasPressed();
        gamepad2.backWasPressed();
    }

    @Override
    public void loop() {
        if (AUTO_END && matchTimer.seconds() >= MATCH_END_S) {
            requestOpModeStop();   // 2:01 is up: end the OpMode (stop() turns everything off)
            return;
        }
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        drive.updatePose();
        brownout.update();   // TESTING: battery at BrownoutGuard.BROWNOUT_VOLTS -> drive turned down
        battery.update(brownout.getVolts());   // TESTING: battery log (same reading as the guard)

        // shared driver buttons (both schemes)
        // D-pad down: FULL odometry reset. The robot must be sitting in the bottom corner of our alliance's
        // GARDEN (OdometryReset, editable in Panels); x, y and heading are all set to that pose.
        if (gamepad1.dpadDownWasPressed()) {
            double x = OdometryReset.x(ALLIANCE);
            double y = OdometryReset.y(ALLIANCE);
            double deg = OdometryReset.headingDeg(ALLIANCE);
            drive.setPose(new Pose2D(DistanceUnit.INCH, x, y, AngleUnit.DEGREES, deg));
            if (follower != null) follower.setPose(new Pose(x, y, Math.toRadians(deg)));
            if (holdingPosition) {   // don't let Hold drag the robot back to a pose from the old odometry
                holdPose = new Pose(x, y, Math.toRadians(deg));
                follower.hold(holdPose);
            }
            if (vision != null) vision.reset();   // the old correction was for the old pose
            spotDrive.cancelNow(follower);        // a trip planned from the old pose is wrong now
            llPose.reset();                       // the jump isn't real motion
            wallFix.reset();
            wallFix.resetDrift();                 // x, y and heading are exact again: drift budgets from 0
            gamepad1.rumbleBlips(1);
        }
        // Circle (B) on either gamepad toggles the flower
        if (gamepad1.bWasPressed() || gamepad2.bWasPressed()) intake.toggleFlower();
        // D-pad right on either gamepad: flower arm into BLOCKER (a little below up, blocks other robots'
        // shots), or back to where it was
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) intake.toggleFlowerBlocker();
        if (gamepad1.rightStickButtonWasPressed() && !AUTO_CELL) {
            setCell(hiveState == FieldConstants.HiveState.A ? FieldConstants.HiveState.B : FieldConstants.HiveState.A);
        }

        // TESTING: X = auto-drive to a shooting spot (ShootingSpotDrive). While it drives / holds the spot it
        // owns the drivetrain, revs the flywheel to the spot's rpm, and feeds once it holds the spot.
        boolean wasSpotDriving = spotDriving;
        spotDriving = spotDrive.update(gamepad1, drive, follower, ALLIANCE, shooter.getFlywheel().getBatteryVolts());
        if (spotDrive.tookNoRoute()) {   // X found no route and stopped Pedro: take the motors back (A re-grabs its hold)
            holdingPosition = false;
            setDriveMotorDirections();
        }
        spotShoot = spotDriving && spotDrive.wantsShooter();
        spotFeed = spotShoot && spotDrive.wantsFeed(shooter.isFlywheelAtThreshold(), shooter.isTurretAimed());
        shooter.overrideRpm = spotShoot ? spotDrive.spotRpm() : Double.NaN;
        if (spotShoot) setCell(cellForHalf(spotDrive.goalY()));   // aim at the CELL on the spot's side

        // AUTO SHOOT: holding RT / RB revs, then feeds by itself once the flywheel is at speed (and aimed)
        updateAutoShoot();

        // intake / transfer / shooter; returns true while shooting
        boolean shooting = TWO_DRIVER ? twoDriverControls() : oneDriverControls();

        // Position Hold using PedroPathing while A (Cross) is held, so the robot can't be pushed (or drift) off
        // its spot while shooting. Gamepad 1 A in the one-driver scheme, either gamepad's A in the two-driver
        // scheme. With AUTO_SHOOT on, A ONLY holds (RT shoots); with it off, A also feeds (the old way).
        boolean holdRequested = gamepad1.a || (TWO_DRIVER && gamepad2.a);
        if (spotDriving) {
            if (!wasSpotDriving) {
                holdingPosition = false;   // the auto-drive replaces any A hold (it already took the motors)
            }
        } else if (holdRequested) {
            if (!holdingPosition) {
                holdingPosition = true;
                holdPose = new Pose(drive.getX(), drive.getY(), drive.getHeadingRad());
                // Pedro only needs the pose copied in when it isn't already the localizer
                if (!drive.usingPedroLocalizer()) follower.setPose(holdPose);
                follower.hold(holdPose);
                giveDriveToPedro();
            }
            follower.update();
        } else {
            if (holdingPosition || wasSpotDriving) {
                holdingPosition = false;
                follower.stop();
                setDriveMotorDirections();
            }
            drive.teleopDrive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, false, false);
        }

        // TESTING: Limelight position correction (LimelightPoseCorrection.ENABLED). Paused while Pedro holds
        // position, so moving the pose can't make the hold drive the robot.
        llPose.update(drive, shooter.getTurret().getAngleRad(), shooter.getTurret().getVelocityRadPerSec(),
                !holdingPosition && !spotDriving);

        // TESTING: wall-touch odometry fix (WallOdometryFix). Pushed flat against a wall: the distance from
        // that wall (RobotSize) and the heading are known, so those are corrected. Paused while Pedro drives.
        WallOdometryFix.Fix fix = wallFix.update(gamepad1, drive, ALLIANCE,
                intake.isFlowerOpen() && !intake.isFlowerBlocking(), !holdingPosition && !spotDriving);
        if (fix != null) {
            drive.setPose(new Pose2D(DistanceUnit.INCH, fix.x, fix.y, AngleUnit.DEGREES, fix.headingDeg));
            follower.setPose(new Pose(fix.x, fix.y, Math.toRadians(fix.headingDeg)));
            if (vision != null && (fix.movedIn > 1.0 || fix.turnedDeg > 2.0)) vision.reset();   // re-learn the aim
            llPose.reset();    // the jump isn't real motion
            wallFix.reset();
        }

        // Pick the CELL for our half of the field, but never in the middle of a shot.
        if (AUTO_CELL && !shooting) setCell(cellForHalf(drive.getY()));

        if (USE_FIELD_TARGET) {
            TARGET_X = FieldConstants.aimX(ALLIANCE, hiveState);
            TARGET_Y = FieldConstants.aimY(ALLIANCE, hiveState);
        }
        shooter.setTarget(TARGET_X, TARGET_Y);
        shooter.teleopTopCell = hiveState == FieldConstants.HiveState.B;   // top CELL: top-close rpm trim on
        shooter.teleopMovingComp = MOVING_SHOT_COMP_TELEOP;                 // shoot while moving: lead the aim + rpm
        shooter.aimWhileIdle = ALWAYS_AIM_TELEOP;                           // keep aiming between shots
        shooter.getTurret().aimProfile = SLOW_AIM_TELEOP;                   // smooth, speed-limited aiming

        // Odometry aims; vision (if on) nudges the aim onto the up CELL's tags.
        if (USE_VISION && vision != null) {
            vision.update(drive.getX(), drive.getY(), drive.getHeadingRad(),
                    shooter.getTurret().getAngleRad(), shooter.getTurret().getVelocityRadPerSec(),
                    TARGET_X, TARGET_Y, FieldConstants.aimTagFirstId(ALLIANCE, hiveState));
            shooter.setAimCorrection(vision.getCorrectionRad());
            shooter.visionAiming = vision.hasCorrection();   // centered on the tags: skip the distance angle biases
        } else {
            shooter.setAimCorrection(0.0);
            shooter.visionAiming = false;
        }
        boolean flowerClear = flowerTimer.seconds() >= FLOWER_CLEAR_S;
        if (flowerClear) shooter.update();   // turret + flywheel do nothing until the flower has moved
        else telemetry.addData("Flower", "moving: shooter locked %.1f / %.1f s", flowerTimer.seconds(), FLOWER_CLEAR_S);
        updateReadyRumble();
        // TESTING: light bar (ControllerLights): purple auto-driving, green ready, yellow revving, else alliance
        lights.update(gamepad1, gamepad2, ALLIANCE, spotDrive.isDriving(), shooter.isShooting(),
                shooter.isFlywheelAtThreshold() && (shooter.isTurretAimed() || shooter.fixedShot));
        intake.update();
        transfer.update();

        telemetry.addData("Alliance / CELL", "%s / cell %s (%s)", ALLIANCE, hiveState,
                AUTO_CELL ? "auto: by field half" : "manual: right stick switches");
        telemetry.addData("Controls", TWO_DRIVER ? "driver + operator" : "one driver");
        telemetry.addData("Status", controlStatus);
        telemetry.addData("Auto shoot", autoShootStatus);
        telemetry.addData("Flywheel ready", autoFeed ? "AUTO SHOOTING (let go of RT / RB to stop)"
                : shooter.readyToFire() ? (AUTO_SHOOT ? "YES: auto shoot starting" : "YES: hold A to feed")
                : AUTO_SHOOT ? "no (hold RT: revs, then shoots by itself once at speed)" : "no");
        drive.addTelemetry(telemetry);
        // Corner reset setup: in the corner with good odometry, these are the numbers to type into OdometryReset
        telemetry.addData("Corner reset: copy these", OdometryReset.copyLine(ALLIANCE,
                drive.getX(), drive.getY(), drive.getHeadingRad()));
        if (AUTO_END) {
            double left = Math.max(0.0, MATCH_END_S - matchTimer.seconds());
            telemetry.addData("Match time left", "%d:%02d", (int) left / 60, (int) left % 60);
        }
        shooter.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
        transfer.addTelemetry(telemetry);
        if (USE_VISION && vision != null) vision.addTelemetry(telemetry);
        else telemetry.addData("Vision", USE_VISION ? "no Limelight in the robot configuration" : "OFF (Robot.USE_VISION)");
        llPose.addTelemetry(telemetry);
        brownout.addTelemetry(telemetry);
        battery.addTelemetry(telemetry);   // "Battery V" / "Battery lowest V": graph them in Panels
        wallFix.addTelemetry(telemetry);
        spotDrive.addTelemetry(telemetry, drive, ALLIANCE);
        if (spotShoot) telemetry.addData("Auto-drive flywheel", "%.0f / %.0f rpm %s", shooter.getFlywheel().getRpm(),
                shooter.getFlywheel().getTargetRpm(), shooter.isFlywheelAtThreshold() ? "AT SPEED" : "REVVING");
        // Panels Field widget: robot, turret aim line, aim target, trail
        // Save the live pose every loop: a TeleOp restarted mid-match carries on from here (PoseHandoff)
        PoseHandoff.saveTeleop(drive.getX(), drive.getY(), drive.getHeadingRad(),
                shooter.getTurret().getAngleRad(), ALLIANCE, false);
        PanelsDrawing.draw(drive.getX(), drive.getY(), drive.getHeadingRad(),
                drive.getHeadingRad() + shooter.getTurret().getAngleRad() + ShooterCalculator.turretZeroOffsetRad(),
                TARGET_X, TARGET_Y);
        telemetry.update();
    }

    private String controlStatus = "";

    // ===== AUTO SHOOT =====
    // Hold RT to shoot (RB = fixed shot): the flywheel revs and the turret aims. Once the flywheel has been
    // within AUTO_SHOOT_RPM of its target (and the turret aimed, unless it's a fixed shot) for
    // AUTO_SHOOT_SETTLE_MS, it feeds by itself: gate opens, transfer + intake push. It keeps feeding for the
    // rest of that hold (the rpm dips with every ball, so it doesn't stop between balls). Let go of RT / RB =
    // feeding stops at once. A only holds the robot in place (Pedro): RT alone shoots while driving,
    // RT + A shoots locked in place. AUTO_SHOOT = false: back to the old way (RT revs, A feeds + holds).
    public static boolean AUTO_SHOOT = true;
    // SHOOT WHILE MOVING (TeleOp only; the autos keep Shooter.MOVING_SHOT_COMP, off): the ball carries the
    // robot's speed, so the turret aims at the goal shifted against the motion, and the shot map rpm comes
    // from that shifted goal's distance. Live every loop: follows the robot while it drives, goes back onto
    // the real goal as it stops, and keeps updating after. Tune with Shooter.BALL_SPEED_IN_PER_S / LEAD_GAIN.
    public static boolean MOVING_SHOT_COMP_TELEOP = true;
    public static double AUTO_SHOOT_RPM = 40.0;           // same band the autos wait for (Flower_2Tip_auto.READY_RPM)
    public static double AUTO_SHOOT_SETTLE_MS = 50.0;     // must stay in the band this long, so one noisy reading can't fire it
    // GATE PRE-OPEN: the gate's FEED_DELAY_MS wait (gate opening) used to start only once the flywheel was at
    // speed. Now, while RT / RB is held, the gate opens once the flywheel is within GATE_PREOPEN_RPM of its
    // target, with the transfer and intake STOPPED (Transfer HOLD_OPEN) so no ball goes in early. By the time
    // the flywheel is ready the gate is already open, so feeding starts at once. Let go = gate closes.
    public static boolean GATE_PREOPEN = true;
    public static double GATE_PREOPEN_RPM = 300.0;
    // ALWAYS AIM (TeleOp): the turret keeps aiming at the goal while not shooting (instead of parking home),
    // so it's already on target when RT is pulled. SLOW_AIM: it moves there smoothly at Turret.AIM_MAX_SPEED_DEG_S
    // (speeding up / slowing down at Turret.AIM_ACCEL_DEG_S2) instead of snapping. TeleOp only: the autos keep
    // their own (fast, park home) aiming.
    public static boolean ALWAYS_AIM_TELEOP = true;
    public static boolean SLOW_AIM_TELEOP = true;
    public static boolean AUTO_SHOOT_NEEDS_AIM = true;    // also wait for the turret to be aimed (fixed shot never waits)
    private boolean autoFeed = false;                     // AUTO SHOOT is feeding this loop
    private boolean gatePreopen = false;                  // RT held, flywheel nearly there: gate open, transfer stopped
    private final ElapsedTime autoReadyTimer = new ElapsedTime();   // time the flywheel has been in the band

    // "Auto shoot" telemetry line: what auto shoot is doing / waiting for right now, so a driver holding RT
    // that isn't firing can see why at a glance.
    private String autoShootStatus = "";

    public static double PAUSE_FEED_OFF_DEG = 30.0;       // shooting pauses while the turret is further off than this

    private boolean turretSwinging() {
        ShooterCalculator.ShotSolution shot = shooter.getShot();
        return shooter.getTurret().isSideSwitching() || (shot != null
                && Math.abs(shooter.getTurret().getAngleRad() - shot.turretAngleRad) > Math.toRadians(PAUSE_FEED_OFF_DEG));
    }

    private void updateAutoShoot() {
        boolean revHeld = gamepad1.right_trigger > 0.5 || gamepad1.right_bumper
                || (TWO_DRIVER && (gamepad2.right_trigger > 0.5 || gamepad2.right_bumper));
        if (!AUTO_SHOOT || !revHeld || spotDriving) {
            autoFeed = false;          // let go (or the X auto-drive owns feeding): stop at once
            gatePreopen = false;
            autoReadyTimer.reset();
            autoShootStatus = !AUTO_SHOOT ? "OFF (Robot.AUTO_SHOOT)"
                    : spotDriving ? "X auto-drive is shooting" : "idle (hold RT to shoot)";
            return;
        }
        // The turret is swinging the long way round (wire limit) or is way off the goal: stop feeding until it's
        // aimed again, then it starts again by itself (flywheel keeps revving, gate stays open).
        if (autoFeed && AUTO_SHOOT_NEEDS_AIM && !shooter.fixedShot && turretSwinging()) {
            autoFeed = false;
            autoReadyTimer.reset();
        }
        if (autoFeed) {                // already shooting: keep going until RT / RB is let go
            autoShootStatus = "SHOOTING (let go of RT / RB to stop)";
            return;
        }

        // isShooting(): the shooter was already told to rev last loop, so the target is the shot rpm,
        // not the idle roll (the flywheel sitting at the idle speed must not count as "at speed")
        double target = shooter.getFlywheel().getTargetRpm();
        double rpm = shooter.getFlywheel().getRpm();
        boolean inBand = shooter.isShooting() && target > 0
                && Math.abs(target - rpm) <= AUTO_SHOOT_RPM;
        // gate pre-open: once nearly at speed, open the gate (transfer stopped) and keep it open for this hold
        if (GATE_PREOPEN && shooter.isShooting() && target > 0 && rpm >= target - GATE_PREOPEN_RPM) gatePreopen = true;
        boolean aimed = !AUTO_SHOOT_NEEDS_AIM || shooter.fixedShot || shooter.isTurretAimed();
        if (!(inBand && aimed)) {
            autoReadyTimer.reset();
            if (!inBand) {
                autoShootStatus = String.format("waiting: rpm %.0f / %.0f (needs within %.0f)%s",
                        rpm, target, AUTO_SHOOT_RPM, gatePreopen ? ", gate pre-opened" : "");
            } else {
                ShooterCalculator.ShotSolution shot = shooter.getShot();
                if (shot != null && !shot.reachable) {
                    autoShootStatus = "waiting: aim, goal is outside the turret's limits";
                } else if (shot != null) {
                    double offDeg = Math.toDegrees(Math.abs(
                            shooter.getTurret().getAngleRad() - shot.turretAngleRad));
                    autoShootStatus = String.format("waiting: aim, turret %.1f deg off (needs within %.1f)",
                            offDeg, Math.toDegrees(shot.aimToleranceRad));
                } else {
                    autoShootStatus = "waiting: aim";
                }
            }
            return;
        }
        autoShootStatus = String.format("waiting: settling (%.0f / %.0f ms)",
                autoReadyTimer.milliseconds(), AUTO_SHOOT_SETTLE_MS);
        if (autoReadyTimer.milliseconds() >= AUTO_SHOOT_SETTLE_MS) {
            autoFeed = true;
            autoShootStatus = "SHOOTING (let go of RT / RB to stop)";
        }
    }

    // ===== RUMBLE =====
    // The controller vibrates while balls are actually being pushed into the flywheel (gate open, transfer
    // feeding), whether it was AUTO SHOOT, A or the X auto-drive. With AUTO_SHOOT off, it also vibrates once
    // the flywheel is within READY_RUMBLE_RPM while RT is held, until A is pressed (the old "ready" buzz).
    public static double READY_RUMBLE_RPM = 40.0;
    private boolean rumbleDone = false;   // fed (or rumbled and fed) during this RT hold
    private boolean rumbling1 = false, rumbling2 = false;

    private void updateReadyRumble() {
        boolean rt1 = gamepad1.right_trigger > 0.5 || gamepad1.right_bumper;           // RB = fixed-shot rev up
        boolean rt2 = TWO_DRIVER && (gamepad2.right_trigger > 0.5 || gamepad2.right_bumper);
        boolean feed = gamepad1.a || (TWO_DRIVER && gamepad2.a);

        if (!rt1 && !rt2) rumbleDone = false;   // RT released: re-arm for the next rev up
        if (feed) rumbleDone = true;

        // actually shooting: the gate is open and the transfer is past its wait, pushing balls in
        Transfer.State ts = transfer.getState();
        boolean shootingNow = (ts == Transfer.State.FEEDING || ts == Transfer.State.TAP_FEED)
                && transfer.isFeedReady();
        if (shootingNow) rumbleDone = true;   // fed this hold: no ready buzz after the shooting stops

        double target = shooter.getFlywheel().getTargetRpm();
        boolean nearSpeed = target > 0
                && Math.abs(target - shooter.getFlywheel().getRpm()) <= READY_RUMBLE_RPM;
        // old ready buzz (AUTO_SHOOT off only): once started, keep rumbling until feed
        boolean ready1 = !AUTO_SHOOT && rt1 && !rumbleDone && (nearSpeed || rumbling1);
        boolean ready2 = !AUTO_SHOOT && rt2 && !rumbleDone && (nearSpeed || rumbling2);
        boolean want1 = shootingNow || ready1;
        boolean want2 = TWO_DRIVER && (shootingNow || ready2);

        if (want1 != rumbling1) {
            if (want1) gamepad1.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
            else gamepad1.stopRumble();
            rumbling1 = want1;
        }
        if (want2 != rumbling2) {
            if (want2) gamepad2.rumble(1.0, 1.0, Gamepad.RUMBLE_DURATION_CONTINUOUS);
            else gamepad2.stopRumble();
            rumbling2 = want2;
        }
    }

    /** Driver + operator scheme (with single-gamepad fallback). Returns true while shooting. */
    private boolean twoDriverControls() {
        // ===== OPERATOR (gamepad 2) + DRIVER (gamepad 1) =====
        if (gamepad2.yWasPressed() || gamepad1.dpadUpWasPressed()) transfer.toggleGate();
        if (gamepad2.backWasPressed() || gamepad1.backWasPressed()) {
            shooter.toggleShotSpeed();                           // CLOSE_RPM <-> FAR_RPM (starts on CLOSE)
            gamepad2.rumbleBlips(shooter.farShot ? 2 : 1);
            gamepad1.rumbleBlips(shooter.farShot ? 2 : 1);      // 2 blips = FAR, 1 = CLOSE
        }
        boolean fixedShot = gamepad2.right_bumper || gamepad1.right_bumper;   // RB: fixed 48 in speed, no odometry
        shooter.fixedShot = fixedShot;
        // AUTO SHOOT: RT / RB revs, then feeds by itself once at speed; A only holds position.
        // AUTO_SHOOT off: the old way, A feeds at once.
        boolean revUp = gamepad2.right_trigger > 0.5 || gamepad1.right_trigger > 0.5 || fixedShot || spotShoot;
        boolean feedHeld = spotFeed || autoFeed || (!AUTO_SHOOT && (gamepad2.a || gamepad1.a));

        // ===== DRIVER & OPERATOR INTAKE / OUTTAKE =====
        boolean intakeHeld = gamepad1.left_trigger > 0.5 || gamepad2.left_trigger > 0.5;
        boolean outtakeHeld = gamepad1.left_bumper || gamepad2.left_bumper;

        // gate pre-open (nearly at speed): gate open, transfer AND intake stopped, so no ball goes in early
        boolean preopen = !feedHeld && !outtakeHeld && gatePreopen;

        // Intake: runs with feed (pushes the balls up), otherwise LT / LB
        if (feedHeld) intake.setState(Intake.State.INTAKING);
        else if (outtakeHeld) intake.setState(Intake.State.REVERSING);
        else if (preopen) intake.setState(Intake.State.OFF);
        else if (intakeHeld) intake.setState(Intake.State.INTAKING);
        else intake.setState(Intake.State.OFF);

        // Transfer: feed wins (opens gate & feeds), then outtake, gate pre-open, intake
        if (feedHeld) transfer.setState(Transfer.State.FEEDING);
        else if (outtakeHeld) transfer.setState(Transfer.State.REVERSING);
        else if (preopen) transfer.setState(Transfer.State.HOLD_OPEN);
        else if (intakeHeld) transfer.setState(Transfer.State.INTAKING);
        else transfer.setState(Transfer.State.OFF);

        // Shooter: revUp OR feedHeld starts shooter (aims turret + spins flywheel)
        if (revUp || feedHeld) shooter.startShooter();
        else shooter.idleShooter();

        controlStatus = String.format("driver %s | operator %s%s | gate %s",
                outtakeHeld ? "OUTTAKING" : intakeHeld ? "INTAKING" : "-",
                revUp ? (fixedShot ? "REV UP (FIXED)" : "REV UP") : "idle",
                feedHeld ? (autoFeed ? " + AUTO SHOOT" : " + FEEDING") : preopen ? " + GATE PRE-OPEN" : "",
                transfer.isGateOpen() ? "OPEN" : "CLOSED");
        return revUp || feedHeld;
    }

    /** The old one-driver scheme, all on gamepad 1. Returns true while spinning up or feeding. */
    private boolean oneDriverControls() {
        if (gamepad1.dpadUpWasPressed()) transfer.toggleGate();
        if (gamepad1.backWasPressed()) {
            shooter.toggleShotSpeed();                           // CLOSE_RPM <-> FAR_RPM (starts on CLOSE)
            gamepad1.rumbleBlips(shooter.farShot ? 2 : 1);      // 2 blips = FAR, 1 = CLOSE
        }

        boolean intakeHeld = gamepad1.left_trigger > 0.5;
        boolean fixedShot = gamepad1.right_bumper;   // RB: fixed 48 in speed, no odometry
        shooter.fixedShot = fixedShot;

        if (spotFeed) {
            robotState = RobotState.FEEDING;     // auto-drive: holding the spot, feed until X is let go
        } else if (spotShoot) {
            robotState = RobotState.SPIN_UP;     // auto-drive: rev to the spot rpm on the way
        } else if (gamepad1.left_bumper) {
            robotState = RobotState.OUTTAKING;
        } else if (autoFeed || (!AUTO_SHOOT && gamepad1.a)) {
            robotState = RobotState.FEEDING;     // AUTO SHOOT: RT / RB held and at speed (AUTO_SHOOT off: A feeds at once)
        } else if (gamepad1.right_trigger > 0.5 || fixedShot) {
            robotState = RobotState.SPIN_UP;     // RT / RB held, not at speed yet: rev up and wait
        } else if (intakeHeld) {
            robotState = RobotState.INTAKING;
        } else {
            robotState = RobotState.IDLE;
        }

        switch (robotState) {
            case INTAKING:
                intake.setState(Intake.State.INTAKING);
                transfer.setState(Transfer.State.INTAKING);
                shooter.idleShooter();
                break;
            case OUTTAKING:
                intake.setState(Intake.State.REVERSING);
                transfer.setState(Transfer.State.REVERSING);
                shooter.idleShooter();
                break;
            case SPIN_UP:
                if (gatePreopen) {   // nearly at speed: gate open, transfer AND intake stopped (no ball goes in early)
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.HOLD_OPEN);
                } else {
                    intake.setState(intakeHeld ? Intake.State.INTAKING : Intake.State.OFF);
                    transfer.setState(intakeHeld ? Transfer.State.INTAKING : Transfer.State.OFF);
                }
                shooter.startShooter();
                break;
            case FEEDING:
                intake.setState(Intake.State.INTAKING);
                transfer.setState(Transfer.State.FEEDING);
                shooter.startShooter();
                break;
            default:
                intake.setState(Intake.State.OFF);
                transfer.setState(Transfer.State.OFF);
                shooter.idleShooter();
                break;
        }

        controlStatus = robotState + (spotShoot ? " (AUTO-DRIVE SPOT)" : fixedShot ? " (FIXED SHOT)" : "")
                + (autoFeed ? " (AUTO SHOOT)" : robotState == RobotState.SPIN_UP && gatePreopen ? " (GATE PRE-OPEN)" : "");
        return robotState == RobotState.SPIN_UP || robotState == RobotState.FEEDING;
    }

    private FieldConstants.HiveState cellForHalf(double robotY) {
        double yA = FieldConstants.aimY(ALLIANCE, FieldConstants.HiveState.A);
        double yB = FieldConstants.aimY(ALLIANCE, FieldConstants.HiveState.B);
        double middle = (yA + yB) / 2.0;
        FieldConstants.HiveState low = yA < yB ? FieldConstants.HiveState.A : FieldConstants.HiveState.B;
        FieldConstants.HiveState high = low == FieldConstants.HiveState.A ? FieldConstants.HiveState.B : FieldConstants.HiveState.A;
        if (robotY < middle - CELL_SWITCH_DEADBAND_IN) return low;
        if (robotY > middle + CELL_SWITCH_DEADBAND_IN) return high;
        return hiveState;
    }

    private void setCell(FieldConstants.HiveState cell) {
        if (cell == hiveState) return;
        hiveState = cell;
        if (vision != null) vision.reset();   // different CELL, different tags: relearn the correction
    }

    private void setDriveMotorDirections() {
        hardwareMap.get(DcMotor.class, "frontLeftDrive").setDirection(DcMotor.Direction.FORWARD);
        hardwareMap.get(DcMotor.class, "frontRightDrive").setDirection(DcMotor.Direction.REVERSE);
        hardwareMap.get(DcMotor.class, "backLeftDrive").setDirection(DcMotor.Direction.FORWARD);
        hardwareMap.get(DcMotor.class, "backRightDrive").setDirection(DcMotor.Direction.REVERSE);
        // Pedro sets the motors to coast (when it's created and whenever it drives): back to brake for the sticks
        for (String name : new String[]{"frontLeftDrive", "frontRightDrive", "backLeftDrive", "backRightDrive"}) {
            hardwareMap.get(DcMotor.class, name).setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /**
     * Hands the drive motors to Pedro. Call BEFORE Pedro's first update. Pedro remembers the last power it sent
     * to each wheel and doesn't send the same one again, but the sticks write to the motors behind its back. So
     * without this, a wheel that Pedro last ran at (say) full power and wants at full power again was never
     * switched on: the robot sat still or spun. Zero the motors, and Pedro's memory with them.
     */
    private void giveDriveToPedro() {
        drive.stop();
        setPedroMotorDirections();
        ((Mecanum) follower.drivetrain).stop(false);   // false = coast, as Pedro drives
    }

    private void setPedroMotorDirections() {
        hardwareMap.get(DcMotor.class, "frontLeftDrive").setDirection(DcMotor.Direction.REVERSE);
        hardwareMap.get(DcMotor.class, "frontRightDrive").setDirection(DcMotor.Direction.FORWARD);
        hardwareMap.get(DcMotor.class, "backLeftDrive").setDirection(DcMotor.Direction.REVERSE);
        hardwareMap.get(DcMotor.class, "backRightDrive").setDirection(DcMotor.Direction.FORWARD);
    }

    @Override
    public void stop() {
        battery.stop();   // TESTING: appends this run to battery_log.csv
        PoseHandoff.saveTeleop(drive.getX(), drive.getY(), drive.getHeadingRad(),
                shooter.getTurret().getAngleRad(), ALLIANCE, true);   // written to the file now
        shooter.stop();
        intake.stop();
        transfer.stop();
        drive.stop();
        if (vision != null) vision.stop();
    }
}