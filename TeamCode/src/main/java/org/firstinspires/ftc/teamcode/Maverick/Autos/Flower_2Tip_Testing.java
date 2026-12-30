package org.firstinspires.ftc.teamcode.Maverick.Autos;

import com.acmerobotics.dashboard.config.Config;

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
import com.pedropathing.ivy.CommandBuilder;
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
import org.firstinspires.ftc.teamcode.Maverick.RobotSize;
import org.firstinspires.ftc.teamcode.Maverick.BatteryTracker;
import org.firstinspires.ftc.teamcode.Maverick.Robot;
import org.firstinspires.ftc.teamcode.Maverick.StartPose;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.ShooterCalculator;
import org.firstinspires.ftc.teamcode.Maverick.PanelsDrawing;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Vision.Vision;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * TESTING copy of Flower_2Tip_auto that COUNTS THE BALLS: every ball slows the flywheel for a moment, so each
 * rpm dip = one ball out (BallCounter below). Once BALLS_PER_VOLLEY are out it goes straight to the next step
 * instead of waiting out the shoot time. The shoot times are now the LONGEST it will wait: if it misses a
 * dip, or there are fewer balls, it runs exactly like Flower_2Tip_auto. This file has its own copy of every
 * setting, so a change in one auto does not change the other.
 *
 * The flower goes DOWN at START and stays down the whole auto. The shooter / turret is not updated at
 * all until the flower has had FLOWER_CLEAR_S to come down, so nothing can aim into it.
 * Start:      flower moves, wait FLOWER_CLEAR_S (nothing runs), rev PRELOAD_REV_MIN_S-MAX_S, shoot 4 preloads.
 * Path 1, intake on, path 2, intake INTAKE_S (intake stays on).
 * Paths 3-5, flywheel charging during paths 4-5, hold + settle POINT5_SETTLE_S, shoot 4. Feeding stops but the
 * flywheel keeps revving. Path 6 rams into the top flower and intakes (NOT shooting), then the robot stops
 * (holds still until it has stopped moving), shoots, and does the half-and-half (pause, move left, feed the rest).
 * Paths 7-8: park. At PARK_AT_S, anything still running is dropped and it parks directly.
 */
@Config         // FTC Dashboard: same values
@Configurable   // Panels: every tuning value below (trims, shoot times, ...) is editable live
@Autonomous(name = "Flower_2Tip_Testing", group = "Autonomous", preselectTeleOp = "18121 Maverick TeleOp")
public class Flower_2Tip_Testing extends LinearOpMode {

    // ===== BALL COUNTING (flywheel rpm dips) =====
    // Tune with the "Balls out" telemetry line, which shows how deep each counted dip was.
    public static boolean COUNT_BALLS = true;       // false = same as Flower_2Tip_auto (times only)
    public static int BALLS_PER_VOLLEY = 4;
    // A ball = the rpm falls this far. Balls missed -> lower it. Counts too many (leaves balls behind) -> raise it.
    // The motor's speed reading moves in steps of about 43 rpm, so keep this above about 90.
    public static double BALL_DIP_RPM = 120.0;
    public static double BALL_RISE_RPM = 60.0;      // the rpm must climb back this far before the next ball can count
    public static double BALL_MIN_GAP_S = 0.08;     // two dips closer together than this are the same ball
    public static double LAST_BALL_S = 0.10;        // after the last dip: wait this long so that ball is clear

    // ===== Timings (seconds) =====
    public static double READY_RPM = 40.0;   // start feeding once the flywheel is within this of the shot rpm
    public static double REV_MAX_S = 1.05;    // safety: feed anyway after this long, so it can never hang
    // Preloads only (the first shots): rev at least PRELOAD_REV_MIN_S before feeding, even if the flywheel is
    // already within READY_RPM, and feed anyway at PRELOAD_REV_MAX_S. The other volleys use REV_MAX_S above.
    public static double PRELOAD_REV_MIN_S = 1.78;
    public static double PRELOAD_REV_MAX_S = 2.2;
    public static double UNJAM_S = 0;       // transfer runs backwards this long before feeding, to take the
                                              // balls' pressure off the gate so it can open
    // ===== Shoot times: one per shooting period (gate open + transfer feeding), each tuned on its own =====
    public static double PRELOAD_SHOOT_S = 2.85;      // 1. start: the 4 preloads
    public static double POINT5_SETTLE_S = 0.3;      //    end of path 5: wait this long after stopping, then shoot
    public static double POINT5_SHOOT_S = 3.2;     // 2. end of path 5: the 4 first-flower balls > then it
                                                     //    stays on and keeps feeding into the flower
    // Top flower: ram in and intake (NOT shooting), stop, then shoot. The flywheel revs the whole time.
    public static double TOP_INTAKE_S = 2;          //    intake time at the top flower (not shooting)
    // Top flower back-out + re-ram (replaces the side shimmy there): after ramming in, back straight out
    // TOP_BACKOUT_IN, then ram straight back in. All inside TOP_INTAKE_S.
    public static boolean TOP_BACKOUT = true;          // false = just stay in the flower
    public static double TOP_BACKOUT_IN = 3.4;         // how far to back out (inches)
    public static double TOP_BACKOUT_AFTER_S = 0.4;    // intake this long after the first ram before backing out
    public static double TOP_BACKOUT_S = 0.225;         // time allowed to back out before ramming back in
    public static double TOP_SETTLE_S = 0.3;          //    after intaking: hold still at least this long before shooting
    public static double TOP_STOPPED_SPEED_IN_S = 1.0;//    ...and until the robot is slower than this (in/s)
    public static double TOP_SETTLE_MAX_S = 1;      //    ...but never wait longer than this
    public static double TOP_SHOOT_S = 1.5;           // 3. at the top flower, stopped: feeding (was 6 s shooting
                                                      //    WHILE intaking; the 2.1 s of intaking is now separate)
    public static double TOP_FIRST_HALF_S = 0.5;     // 4. half-and-half: before the move left
    public static double TOP_SECOND_HALF_S = 0.5;    // 5. half-and-half: after the move left
    public static double TOP_SECOND_HALF_FEED_POWER = 1;   // transfer power for period 5 only (1.0 = max)
    public static double INTAKE_S = 2.10;  // intake time at the flower
    public static double FLOWER_CLEAR_S = 1.63;  // at START: move flower, wait this long before ANYTHING else runs
    // ===== Shimmy at both flowers: ONE switch. Off = no shimmy anywhere, and no time spent on it. =====
    public static boolean SHIMMY = false;   // first flower only now (the top flower uses TOP_BACKOUT)
    public static double SHIMMY_IN = 3.3;       // (no longer used: the top flower backs out instead) slide this far to the robot's RIGHT and back while intaking
                                              // (negative = left first)
    // Top-flower volley only (it was shooting high and left):
    public static double MID_VOLLEY_LEFT_IN = -3;   // top-flower volley: halfway through, move this far LEFT
    public static double MID_VOLLEY_MOVE_S = 0.23;    // time allowed for that move; feeding resumes after it
    public static double TOP_FLOWER_RPM_TRIM = -6.67;        // rpm added to the shot speed (negative = lower)
    public static double TOP_FLOWER_TURRET_TRIM_DEG = -1 ;   // turret aim (negative = more RIGHT, + = left)
    // Point 5 volley only (it was aiming too far LEFT and missed the first 2 balls):
    public static double POINT5_TURRET_TRIM_DEG = -5.3;   // turret aim (negative = more RIGHT, + = left)
    public static double POINT5_RPM_TRIM = -17.6769;           // rpm added to the shot speed (negative = lower)
    // Preload volley trims (0 = none):
    public static double PRELOAD_RPM_TRIM = 15.0;             // rpm added to the shot speed (negative = lower)
    public static double PRELOAD_TURRET_TRIM_DEG = 0.0;      // turret aim (negative = more RIGHT, + = left)

    // ===== Transfer feed power for each shooting period (1.0 = max; 0.6 = Transfer.FEED_POWER) =====
    public static double PRELOAD_FEED_POWER = 0.9;           // 1. preloads
    public static double POINT5_FEED_POWER = 1;            // 2. point 5 (and while driving into the top flower)
    public static double TOP_FEED_POWER = 1;               // 3. top flower, shooting while intaking
    public static double TOP_FIRST_HALF_FEED_POWER = 1;    // 4. half-and-half, before the move
    // (5. half-and-half after the move: TOP_SECOND_HALF_FEED_POWER above)

    // ===== Intake roller power for each period (fraction of Intake.INTAKE_MAX_POWER: 1.0 = full) =====
    public static double PRELOAD_INTAKE_SCALE = 1.0;
    public static double FIRST_FLOWER_INTAKE_SCALE = 1.0;    // intaking at the first flower
    public static double POINT5_INTAKE_SCALE = 1.0;
    public static double TOP_INTAKE_SCALE = 1.0;             // top flower (intaking + shooting) and the half-and-half
    // Transfer speed while intaking at the first flower (0.75 = the normal intaking power)
    public static double FIRST_FLOWER_TRANSFER_POWER = 0.75;
    // After the first-flower pickup: keep the roller on while driving (pulls in a half-in ball). The transfer
    // always stops so the balls don't jam against the gate.
    public static boolean HOLD_ROLLER_AFTER_PICKUP = true;

    // ===== RED poses (Pedro, inches / degrees). BLUE is mirrored automatically. Changes made in INIT
    //       show on the Panels field right away; they're used from the next START. =====
    public static double START_X = 55.1767, START_Y = 8.2058, START_H = 180;     // robot placed facing left
    public static double P1_X = 18.5411, P1_Y = 46.7025, P1_H = 180;             // end of path 1
    public static double P2_X = 10.8896, P2_Y = 46.7025, P2_H = 180;             // first flower
    public static double P3_X = 28.6094, P3_Y = 46.941, P3_H = -178.7859;
    public static double P4_X = 29.4968, P4_Y = 118.8584, P4_H = 89.293;
    public static double P5_X = 46.8295, P5_Y = 125.3387, P5_H = 90;             // point 5: shoot here
    public static double P6_X = 46.6527, P6_Y = 130.8124, P6_H = 90;             // top flower
    // Park: the corner end of the parking zone (zone is about x 1.3-12.9, y 95.9-118.6). Was y 101.3 / 100.9,
    // the inner end; 113.62 is the same distance in from the far edge. Turns to P8_H while driving to point 7.
    public static double P7_X = 17.6517, P7_Y = 113.62, P7_H = 90;               // park, step 1 (P7_H unused)
    public static double P8_X = 10.3638, P8_Y = 123.62, P8_H = 3.5626;           // park

    private double normalFlywheelBias, normalTurretBias;   // the shooter's own biases; trims are added to these
    public static double SHIMMY_LEG_S = 0.3;   // time spent on the shimmied-over side before coming back
    public static double FIRST_SHIMMY_IN = 2.0;     // slide this far to the robot's RIGHT and back (negative = left)
    public static double FIRST_SHIMMY_LEG_S = 0.225;  // time spent on the shimmied-over side before coming back

    // ===== Park safety =====
    // At this many seconds after START, whatever is still running is dropped and the robot drives
    // straight from where it is to the park spot (point 10). Auto is 30 s; leave time for the drive.
    public static double PARK_AT_S = 28;

    // ===== Stuck-path timeout =====
    // If the robot doesn't move more than STUCK_MOVE_IN inches (or turn STUCK_TURN_DEG) for PATH_STUCK_S
    // seconds while following a path, that path is ended and the routine moves on to the next step.
    public static double PATH_STUCK_S = 0.60;
    public static double STUCK_MOVE_IN = 0.5;
    public static double STUCK_TURN_DEG = 5.0;

    public static boolean USE_FAR_RPM = false;
    public static boolean FLOWER_DOWN_IS_OPEN = false;   // flip if the flower moves the wrong way

    // Picked in INIT: X = blue, B = red (same as TeleOp). Starts on whatever was last picked.
    private FieldConstants.Alliance ALLIANCE = Robot.ALLIANCE;

    private Follower follower;
    private List<LynxModule> hubs;
    private StartPose startPoseSetter;   // puts the start pose into the Pinpoint and checks it stuck
    private BatteryTracker battery;      // TESTING: battery log
    private Drive drive;
    private Intake intake;
    private Transfer transfer;
    private Shooter shooter;
    private Vision vision;
    private boolean parking = false;       // true once parking has started (normally or by PARK_AT_S)
    private boolean flowerClear = false;   // true once the flower has had FLOWER_CLEAR_S to come down

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private Pose start, path1, point2, point3, point4, point5, point6, point7, point8;

    /** RED uses the pose as-is; BLUE uses the field mirror (x, y, h) -> (144 - x, 144 - y, h + 180). */
    private Pose allianceAware(double x, double y, double h) {
        if (ALLIANCE == FieldConstants.Alliance.RED) return poseFactory.of(x, y, h);
        return poseFactory.of(2 * FieldConstants.FIELD_CENTER - x, 2 * FieldConstants.FIELD_CENTER - y, h + 180.0);
    }

    /** Reads the pose settings above, so Panels changes are picked up (called every INIT loop and at START). */
    private void buildPoses() {
        // TESTING (RobotSize.SIZE_BASED_POSES): the robot's side is against the audience wall, so START_Y
        // comes from the robot's real size; START_X (where along the wall) is still the typed-in number.
        double startY = RobotSize.SIZE_BASED_POSES ? RobotSize.againstWall(RobotSize.Wall.Y_MIN, START_H) : START_Y;
        start   = allianceAware(START_X, startY, START_H);
        path1   = allianceAware(P1_X, P1_Y, P1_H);
        point2  = allianceAware(P2_X, P2_Y, P2_H);
        point3  = allianceAware(P3_X, P3_Y, P3_H);
        point4  = allianceAware(P4_X, P4_Y, P4_H);
        point5  = allianceAware(P5_X, P5_Y, P5_H);
        point6  = allianceAware(P6_X, P6_Y, P6_H);
        point7  = allianceAware(P7_X, P7_Y, P7_H);
        point8  = allianceAware(P8_X, P8_Y, P8_H);
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                // (This routine isn't scheduled until the flower has had FLOWER_CLEAR_S: see runOpMode.)

                // ---- Preloads: rev until within READY_RPM, shoot 4 (longer feed: it was leaving 1) ----
                instant(() -> {
                    applyTrims(PRELOAD_RPM_TRIM, PRELOAD_TURRET_TRIM_DEG);
                    transfer.setFeedPower(PRELOAD_FEED_POWER);
                    intake.setIntakeScale(PRELOAD_INTAKE_SCALE);
                }),
                revAndShoot(PRELOAD_SHOOT_S, false, true),
                instant(() -> {
                    clearTrims();
                    transfer.clearFeedPower();
                }),

                // ---- Path 1, intake on, path 2, intake INTAKE_S at the flower ----
                followOrTimeout(path1()),
                instant(() -> {
                    intake.setIntakeScale(FIRST_FLOWER_INTAKE_SCALE);
                    transfer.setIntakePower(FIRST_FLOWER_TRANSFER_POWER);
                    startIntaking();
                }),
                followOrTimeout(path2()),
                // Shimmy (only if SHIMMY): FIRST_SHIMMY_IN to the robot's right, then back to point 2. Both
                // targets are at point 2's depth, so it keeps pushing into the flower.
                instant(() -> { if (SHIMMY) follower.hold(shimmyPose(point2, FIRST_SHIMMY_IN)); }),
                waitMs(ms(SHIMMY ? FIRST_SHIMMY_LEG_S : 0.0)),
                instant(() -> { if (SHIMMY) follower.hold(point2); }),
                waitMs(ms(Math.max(0.0, INTAKE_S - (SHIMMY ? FIRST_SHIMMY_LEG_S : 0.0)))),
                // intake roller stays on while driving so a half-in 4th ball still gets pulled in,
                // but the transfer stops so the balls don't jam against the gate
                instant(() -> {
                    holdBalls();
                    transfer.clearIntakePower();
                }),

                // ---- Paths 3-5. The flywheel charges up (and the turret aims) WHILE driving paths 4 and 5,
                //      so it's at speed on arrival. Shot map speed + turret angle are recalculated from the
                //      robot's pose every loop, so they're right for point 5 when it stops. ----
                followOrTimeout(path3()),
                instant(() -> {
                    // Point 5 trims: it's on the top side like the top flower, which was also aiming
                    // too far LEFT without its trim. Applied now so the turret is already aimed on arrival.
                    applyTrims(POINT5_RPM_TRIM, POINT5_TURRET_TRIM_DEG);
                    shooter.startShooter();
                    revTimer.reset();
                    volleyStep = "charging up while driving paths 4-5";
                }),
                followOrTimeout(path4()),
                followOrTimeout(path5()),
                // Hold where it stopped, settle POINT5_SETTLE_S (unjam runs during it), then shoot at once.
                instant(() -> {
                    follower.hold(follower.pose());
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.REVERSING);
                    volleyStep = "settling at point 5";
                }),
                waitMs(ms(Math.min(UNJAM_S, POINT5_SETTLE_S))),
                instant(() -> transfer.setState(Transfer.State.OFF)),
                waitMs(ms(Math.max(0.0, POINT5_SETTLE_S - UNJAM_S))),
                // Safety only: normally already at speed after the drive, so this passes instantly.
                waitUntil(() -> flywheelReady() || revTimer.seconds() >= REV_MAX_S),
                instant(() -> {
                    transfer.setFeedPower(POINT5_FEED_POWER);
                    intake.setIntakeScale(POINT5_INTAKE_SCALE);
                    feed();
                    startCounting();
                    volleyStep = "SHOOTING at point 5";
                }),
                waitForBalls(POINT5_SHOOT_S),

                // ---- Stop FEEDING (gate closes, transfer off, intake roller on), but the flywheel keeps
                //      revving and the turret keeps aiming the whole way: the shooter is never turned off. ----
                instant(() -> {
                    holdBalls();
                    volleyStep = "revving, driving into the top flower (not shooting)";
                }),
                // ---- Path 6: ram into the top flower and intake. NOT shooting while it rams. ----
                followOrTimeout(path6()),
                // At the top flower now: its trims (it was shooting high and left) replace point 5's.
                instant(() -> {
                    applyTrims(TOP_FLOWER_RPM_TRIM, TOP_FLOWER_TURRET_TRIM_DEG);
                    transfer.setFeedPower(TOP_FEED_POWER);
                    intake.setIntakeScale(TOP_INTAKE_SCALE);
                    volleyStep = "intaking at the top flower (revving, not shooting)";
                }),
                // Back out + re-ram (instead of the side shimmy): intake a moment, back straight out
                // TOP_BACKOUT_IN, then ram straight back into the flower, and intake the rest of TOP_INTAKE_S.
                instant(() -> follower.hold(point6)),
                waitMs(ms(TOP_BACKOUT ? TOP_BACKOUT_AFTER_S : 0.0)),
                instant(() -> {
                    if (!TOP_BACKOUT) return;
                    follower.hold(backPose(point6, TOP_BACKOUT_IN));
                    volleyStep = "backing out of the top flower";
                }),
                waitMs(ms(TOP_BACKOUT ? TOP_BACKOUT_S : 0.0)),
                TOP_BACKOUT ? followOrTimeout(reRamPath()) : instant(() -> { }),
                instant(() -> {
                    follower.hold(point6);
                    volleyStep = "intaking at the top flower (revving, not shooting)";
                }),
                waitMs(ms(Math.max(0.0, TOP_INTAKE_S
                        - (TOP_BACKOUT ? TOP_BACKOUT_AFTER_S + TOP_BACKOUT_S : 0.0)))),   // rest of the intake time

                // ---- STOP: hold the spot the robot is at NOW (not point 6, which is inside the flower, so it
                //      stops pushing into it), unjam, and wait until it has actually stopped moving. ----
                instant(() -> {
                    follower.hold(follower.pose());
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.REVERSING);
                    stopTimer.reset();
                    volleyStep = "stopping at the top flower";
                }),
                waitMs(ms(UNJAM_S)),
                instant(() -> {
                    intake.setState(Intake.State.INTAKING);   // pull in any last ball while it settles
                    transfer.setState(Transfer.State.OFF);
                }),
                waitUntil(() -> stopTimer.seconds() >= TOP_SETTLE_S
                        && (shooter.getRobotSpeedInS() <= TOP_STOPPED_SPEED_IN_S
                            || stopTimer.seconds() >= TOP_SETTLE_MAX_S)),
                // Safety only: it's been revving the whole time, so this passes at once.
                waitUntil(() -> flywheelReady() || revTimer.seconds() >= REV_MAX_S),

                // ---- Stopped: NOW shoot. Then the half-and-half: pause halfway + move left, feed the rest. ----
                instant(() -> {
                    feed();
                    startCounting();
                    volleyStep = "SHOOTING at the top flower (stopped)";
                }),
                waitForBalls(TOP_SHOOT_S),   // all out already: the half-and-half below is skipped
                shootHalfAndHalf(),
                instant(() -> {
                    clearTrims();
                    intake.clearIntakeScale();
                }),

                // ---- Park ----
                instant(() -> parking = true),
                followOrTimeout(path7()),
                followOrTimeout(path8())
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
        if (Robot.USE_VISION) vision = Vision.create(hardwareMap);   // null if no Limelight

        follower = Constants.create(hardwareMap);
        battery = new BatteryTracker(hardwareMap, "Flower_2Tip_Testing");   // TESTING: battery log
        startPoseSetter = new StartPose(hardwareMap, follower);

        // ===== INIT: pick alliance (X = blue, B = red), same as TeleOp =====
        while (opModeInInit()) {
            if (gamepad1.xWasPressed()) ALLIANCE = FieldConstants.Alliance.BLUE;
            if (gamepad1.bWasPressed()) ALLIANCE = FieldConstants.Alliance.RED;
            Robot.ALLIANCE = ALLIANCE;   // TeleOp keeps the same alliance

            buildPoses();
            startPoseSetter.apply(start, false);   // set during INIT, re-written until the Pinpoint reads it back
            telemetry.addData("Alliance", "%s   (X = blue, B = red)", ALLIANCE);
            telemetry.addData("Start pose", "(%.1f, %.1f, %.0f deg)",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addData("Odometry", startPoseSetter.status());
            telemetry.addData("Status", "Ready - press START");
            battery.initLoop(gamepad1);   // D-pad left / right = battery number
            battery.addInitTelemetry(telemetry);
            PanelsDrawing.draw(start.x(), start.y(), start.heading(), Double.NaN, Double.NaN, Double.NaN);   // start pose
            telemetry.update();
        }
        if (isStopRequested()) return;
        PanelsDrawing.init();   // clear the INIT drawing's trail (alliance switching moved the start pose)

        buildPoses();
        startPoseSetter.apply(start, true);   // normally already SET in INIT; writes now if it isn't
        syncPose();
        PoseHandoff.saveNow(start.x(), start.y(), start.heading(), 0.0, ALLIANCE);   // a fresh handoff from START on

        shooter.farShot = USE_FAR_RPM;
        shooter.getTurret().zeroAt(0.0);
        normalFlywheelBias = shooter.flywheelBias;   // trims are added to these
        normalTurretBias = shooter.turretBias;
        battery.start();
        intake.start();
        transfer.start();
        flowerUp();   // lift flower servo arm first so it moves out of the way before turret aims

        // Nothing else runs until the flower is in position: no driving, no aiming, no flywheel.
        // The routine is only scheduled once this timer passes FLOWER_CLEAR_S.
        ElapsedTime flowerTimer = new ElapsedTime();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();

            // Running out of time: drop whatever is running and drive straight to the park spot.
            if (!parking && flowerTimer.seconds() >= PARK_AT_S) {
                parking = true;
                Scheduler.reset();
                ballPathOff();
                transfer.clearFeedPower();
                transfer.clearIntakePower();
                intake.clearIntakeScale();
                shooter.unlockShotRpm();
                clearTrims();
                shooter.idleShooter();
                schedule(followOrTimeout(Paths.line(follower.pose(), point8).constant(point8)));
            }

            if (!flowerClear && flowerTimer.seconds() >= FLOWER_CLEAR_S) {
                flowerClear = true;
                schedule(autoRoutine());
            }

            // START came before the Pinpoint took the start pose: keep re-writing it while nothing moves yet
            if (!flowerClear && !startPoseSetter.isSet()) startPoseSetter.apply(start, false);

            follower.update();
            syncPose();
            saveHandoff();   // every loop: TeleOp gets the latest pose even if this auto is cut off
            updateAim();

            Scheduler.execute();

            intake.update();   // flower updated every loop
            if (flowerClear) shooter.update();   // turret + flywheel do nothing until flower has lifted
            if (flowerClear) updateBallCount();
            transfer.update();

            telemetry.addData("Alliance", ALLIANCE);
            if (!startPoseSetter.isSet()) telemetry.addData("WARNING", "start pose not confirmed: odometry %s",
                    startPoseSetter.status());
            telemetry.addData("Volley", "%s   flywheel %.0f / shot %.0f rpm", volleyStep,
                    shooter.getFlywheel().getRpm(), shooter.shotRpm() + shooter.flywheelBias);
            telemetry.addData("Balls out", "%d / %d   dips (rpm):%s%s", ballCounter.count, BALLS_PER_VOLLEY,
                    ballCounter.dips.isEmpty() ? " -" : ballCounter.dips, COUNT_BALLS ? "" : "   (COUNT_BALLS off)");
            telemetry.addData("Path timeouts", "%d%s", pathTimeouts,
                    lastTimedOutPath.isEmpty() ? "" : "  (last: " + lastTimedOutPath + ")");
            telemetry.addData("Flower", "UP = %s (servo %.3f)%s",
                    !FLOWER_DOWN_IS_OPEN ? "OPEN" : "CLOSED",
                    !FLOWER_DOWN_IS_OPEN ? Intake.FLOWER_OPEN_POSITION : Intake.FLOWER_CLOSED_POSITION,
                    flowerClear ? "" : String.format("  - WAITING %.1f / %.1f s, everything locked",
                            flowerTimer.seconds(), FLOWER_CLEAR_S));
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            if (flowerClear) shooter.addTelemetry(telemetry);
            intake.addTelemetry(telemetry);
            transfer.addTelemetry(telemetry);
            // Panels Field widget: robot, turret aim line, aim target, trail
            PanelsDrawing.draw(follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                    flowerClear ? follower.pose().heading() + shooter.getTurret().getAngleRad()
                            + ShooterCalculator.turretZeroOffsetRad() : Double.NaN,
                    lastAimX, lastAimY);
            battery.update(Double.NaN);
            battery.addTelemetry(telemetry);
            telemetry.update();
        }
        battery.stop();

        PoseHandoff.saveNow(follower.pose().x(), follower.pose().y(), follower.pose().heading(),
                shooter.getTurret().getAngleRad(), ALLIANCE);   // final save, written to the file now
        shooter.stop();
        intake.stop();
        transfer.stop();
        if (vision != null) vision.stop();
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
    private final ElapsedTime stopTimer = new ElapsedTime();   // top flower: time since it started stopping
    private String volleyStep = "-";

    /**
     * One volley:
     *  1. Flywheel on. Transfer backwards UNJAM_S (intake off) so the balls stop pressing on the gate.
     *  2. Wait until the flywheel is within READY_RPM of the shot rpm (REV_MAX_S at most).
     *  3. Gate open + transfer/intake feed for shootSeconds, then everything off.
     * If the flywheel was already spun up while driving, step 2 is ~instant.
     */

    /**
     * Top-flower volley. The shooter is ALREADY on and feeding (since the intake-and-shoot period), so there
     * is no unjam or re-rev: it feeds TOP_FIRST_HALF_S, pauses the transfer (gate stays open, flywheel stays
     * revved at the locked speed), moves the robot MID_VOLLEY_LEFT_IN to its LEFT, then feeds TOP_SECOND_HALF_S.
     */
    private Command shootHalfAndHalf() {
        return sequential(
                instant(() -> {
                    if (allBallsOut()) return;
                    shooter.startShooter();   // already on; just in case
                    shooter.lockShotRpm();    // keep this exact speed for the whole volley, even after the move
                    transfer.setFeedPower(TOP_FIRST_HALF_FEED_POWER);
                    feed();                   // already feeding; gate stays open
                    volleyStep = "SHOOTING (1st half)";
                }),
                waitForBalls(TOP_FIRST_HALF_S),
                // pause feeding: transfer + intake stop, gate stays open, flywheel keeps spinning
                instant(() -> {
                    if (allBallsOut()) return;   // nothing left to shoot: don't move left
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.HOLD_OPEN);
                    follower.hold(shimmyPose(follower.pose(), -MID_VOLLEY_LEFT_IN));   // negative = left
                    volleyStep = "paused: moving left";
                }),
                waitForBalls(MID_VOLLEY_MOVE_S),
                instant(() -> {
                    if (allBallsOut()) return;
                    transfer.setFeedPower(TOP_SECOND_HALF_FEED_POWER);   // 2nd half only: transfer at max
                    feed();   // gate is already open, so it resumes pushing right away
                    volleyStep = "SHOOTING (2nd half)";
                }),
                waitForBalls(TOP_SECOND_HALF_S),
                instant(() -> {
                    ballPathOff();
                    transfer.clearFeedPower();   // back to FEED_POWER
                    shooter.unlockShotRpm();
                    shooter.idleShooter();
                    volleyStep = "-";
                })
        );
    }

    // ===== Ball counting =====

    private final BallCounter ballCounter = new BallCounter();
    private final ElapsedTime ballClock = new ElapsedTime();

    /** A new volley: count from 0. Call right after feed(). */
    private void startCounting() {
        ballCounter.start(shooter.getFlywheel().getRpm());
    }

    /** Every loop, after shooter.update(). Counts only once the gate is open and balls are being pushed. */
    private void updateBallCount() {
        double rpm = shooter.getFlywheel().getRpm();
        if (transfer.isFeedReady()) ballCounter.update(ballClock.seconds(), rpm, shooter.getFlywheel().getTargetRpm());
        else ballCounter.waiting(rpm);
    }

    /** Every ball of this volley has been counted, and the last one has had LAST_BALL_S to get clear. */
    private boolean allBallsOut() {
        return COUNT_BALLS && ballCounter.count >= BALLS_PER_VOLLEY
                && ballClock.seconds() - ballCounter.lastBallS >= LAST_BALL_S;
    }

    /** Waits until every ball is out, but never longer than maxSeconds. */
    private Command waitForBalls(double maxSeconds) {
        ElapsedTime timer = new ElapsedTime();
        return sequential(
                instant(timer::reset),
                waitUntil(() -> allBallsOut() || timer.seconds() >= maxSeconds)
        );
    }

    /**
     * Counts balls from the flywheel speed. A ball = the rpm falls BALL_DIP_RPM below its highest point since the
     * last ball. Then it must climb BALL_RISE_RPM off its lowest point before the next one can count, so quick
     * balls count even if the wheel doesn't get all the way back to speed in between. The highest point is
     * capped at the target rpm, so coasting down from an overshoot isn't a ball.
     */
    public static class BallCounter {
        public int count = 0;
        public double lastBallS = -1e9;
        public String dips = "";            // depth of each dip this volley (rpm), for tuning
        private double peak = 0, low = 0, dipFrom = 0;
        private boolean inDip = false;

        public void start(double rpm) {
            count = 0;
            lastBallS = -1e9;
            dips = "";
            waiting(rpm);
        }

        /** Not feeding yet: nothing can be a ball, just follow the speed. */
        public void waiting(double rpm) {
            peak = rpm;
            inDip = false;
        }

        public void update(double nowS, double rpm, double targetRpm) {
            if (inDip) {
                low = Math.min(low, rpm);
                if (rpm >= low + BALL_RISE_RPM && nowS - lastBallS >= BALL_MIN_GAP_S) {
                    dips += String.format(" %.0f", dipFrom - low);
                    inDip = false;
                    peak = rpm;
                }
                return;
            }
            peak = Math.min(Math.max(peak, rpm), targetRpm);
            if (rpm <= peak - BALL_DIP_RPM) {
                count++;
                lastBallS = nowS;
                dipFrom = peak;
                low = rpm;
                inDip = true;
            }
        }
    }

    private Command revAndShoot(double shootSeconds) {
        return revAndShoot(shootSeconds, false);
    }

    /** keepOn = true: after shootSeconds, leave the flywheel, gate, transfer and intake all running. */
    private Command revAndShoot(double shootSeconds, boolean keepOn) {
        return revAndShoot(shootSeconds, keepOn, false);
    }

    /** preload = true: use PRELOAD_REV_MIN_S / PRELOAD_REV_MAX_S instead of REV_MAX_S. */
    private Command revAndShoot(double shootSeconds, boolean keepOn, boolean preload) {
        return sequential(
                instant(() -> {
                    shooter.startShooter();
                    intake.setState(Intake.State.OFF);
                    transfer.setState(Transfer.State.REVERSING);
                    revTimer.reset();
                    volleyStep = "unjam + rev";
                }),
                waitMs(ms(UNJAM_S)),
                instant(() -> {
                    transfer.setState(Transfer.State.OFF);
                    volleyStep = "rev: waiting for flywheel";
                }),
                waitUntil(() -> preload
                        ? (flywheelReady() && revTimer.seconds() >= PRELOAD_REV_MIN_S)
                                || revTimer.seconds() >= PRELOAD_REV_MAX_S
                        : flywheelReady() || revTimer.seconds() >= REV_MAX_S),
                instant(() -> {
                    feed();
                    startCounting();
                    volleyStep = flywheelReady() ? "SHOOTING" : "SHOOTING (rev timed out)";
                }),
                waitForBalls(shootSeconds),
                instant(() -> {
                    if (keepOn) return;   // keep shooting: nothing turns off
                    ballPathOff();
                    shooter.idleShooter();
                    volleyStep = "-";
                })
        );
    }

    /**
     * Within READY_RPM of the SHOT speed. Compared to the shot rpm itself (not the flywheel's current
     * target), so it can't be fooled on the first loop, before the target has switched from idle.
     */
    private boolean flywheelReady() {
        double shotRpm = shooter.shotRpm() + shooter.flywheelBias;
        return shooter.isShooting()
                && Math.abs(shotRpm - shooter.getFlywheel().getRpm()) <= READY_RPM;
    }

    /** After a pickup: intake roller keeps pulling (HOLD_ROLLER_AFTER_PICKUP), transfer stopped so nothing presses on the gate. */
    private void holdBalls() {
        intake.setState(HOLD_ROLLER_AFTER_PICKUP ? Intake.State.INTAKING : Intake.State.OFF);
        transfer.setState(Transfer.State.OFF);
    }

    /** Trims are added to the shooter's own biases, never stacked on another volley's trims. */
    private void applyTrims(double rpmTrim, double turretTrimDeg) {
        shooter.flywheelBias = normalFlywheelBias + rpmTrim;
        shooter.turretBias = normalTurretBias + Math.toRadians(turretTrimDeg);
    }

    private void clearTrims() {
        shooter.flywheelBias = normalFlywheelBias;
        shooter.turretBias = normalTurretBias;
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
        // New target CELL (bottom -> top): forget the vision correction learned on the old one, or it
        // gets added to the new aim and pushes the first top-side shots off.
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

    // RAM_FIRST_FLOWER: path 2 doesn't brake at its end, so the robot hits the first flower at speed.
    // Path 1 DOES brake: without it the robot carried path 1's diagonal speed into path 2 and slid off
    // to its right. Now it stops lined up in front of the flower, then rams straight in.
    // Set false to go back to the normal slow, braked stop on path 2.
    public static boolean RAM_FIRST_FLOWER = true;

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        Path p = Paths.line(path1, point2).constant(point2);
        return RAM_FIRST_FLOWER ? p.with(Constants.foresightConfig.brakeAtEnd.at(false)) : p;
    }

    public Path path3() {
        return Paths.line(point2, point3).reverseTangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).tangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }

    /** The pose `inches` to the robot's right of p (same heading). Right of heading h = (sin h, -cos h). */
    private static Pose shimmyPose(Pose p, double inches) {
        double h = p.heading();
        return new Pose(p.x() + inches * Math.sin(h), p.y() - inches * Math.cos(h), h);
    }

    // RAM_SECOND_FLOWER: path 6 (into the top flower) doesn't brake at its end, so the robot hits the
    // flower at speed. Path 5 still brakes normally, since the robot shoots there.
    public static boolean RAM_SECOND_FLOWER = true;

    /** The pose `inches` straight BEHIND p (opposite its heading), same heading. */
    private static Pose backPose(Pose p, double inches) {
        double h = p.heading();
        return new Pose(p.x() - inches * Math.cos(h), p.y() - inches * Math.sin(h), h);
    }

    /** Top flower re-ram: from the backed-out pose straight back into point 6, no braking (like path 6). */
    private Path reRamPath() {
        Path p = Paths.line(backPose(point6, TOP_BACKOUT_IN), point6).constant(point6);
        return p.with(Constants.foresightConfig.brakeAtEnd.at(false));
    }

    public Path path6() {
        Path p = Paths.line(point5, point6).constant(point6);
        return RAM_SECOND_FLOWER ? p.with(Constants.foresightConfig.brakeAtEnd.at(false)) : p;
    }

    /** Drives toward the park zone, turning from the top flower's heading to the park heading on the way. */
    public Path path7() {
        return Paths.line(point6, point7).linear(point6, point8);
    }

    /** Slides into the park spot already facing the park heading. */
    public Path path8() {
        return Paths.line(point7, point8).constant(point8);
    }
}
