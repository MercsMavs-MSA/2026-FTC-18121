package org.firstinspires.ftc.teamcode.Maverick.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Maverick.BatteryTracker;
import org.firstinspires.ftc.teamcode.Maverick.FieldConstants;
import org.firstinspires.ftc.teamcode.Maverick.PanelsDrawing;
import org.firstinspires.ftc.teamcode.Maverick.RobotSize;
import org.firstinspires.ftc.teamcode.Maverick.ShootingSpots;
import org.firstinspires.ftc.teamcode.Maverick.StartPose;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.ShootingSpotDrive;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Shooter;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.ShooterCalculator;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Turret;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Transfer.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * TESTING: one OpMode to tune everything for odometry and shooting. RED side only.
 *
 * START: the bottom-left corner (red wall + audience wall), INTAKE FACING THE GARDEN (heading 90): left side
 * on the red wall, back on the audience wall, turret at home. The start pose comes from RobotSize.
 * Leave room: the robot drives itself around the bottom-left of the field and, for the shooting stages,
 * to the shooting spots. Keep a hand on STOP.
 *
 * MENU: D-pad up / down picks a stage, A starts it. In the menu the sticks drive (robot-relative, slow).
 * B in any stage = stop it and go back to the menu (at a shooting target B logs LONG, so there it's Start). Every result is also saved to
 * /sdcard/FIRST/odometry_shot_tuner.txt, and Panels Configurables edits are lost on app restart: copy the
 * numbers it prints into the code.
 *
 *  1. POD OFFSETS   drives to (SPIN_X, SPIN_Y), spins SPIN_TURNS left then right. A robot spinning in place
 *                   should read the same x / y the whole time; if the pod offsets are wrong it traces a circle.
 *                   It fits that circle and prints the right RobotSize.X_POD_LEFT_IN / Y_POD_FORWARD_IN.
 *                   A = use them now (run it again to check: the circle should be ~0).
 *  2. POD SCALE     drives FORWARD_TEST_IN forward, then STRAFE_TEST_IN sideways. You mark the floor before
 *                   each move and tape-measure how far it really went (D-pad enters it). Prints
 *                   RobotSize.POD_TICKS_PER_MM. A = use it now.
 *  3. TURRET        steps the turret through TURRET_STEPS_DEG and times each move (settle time, overshoot).
 *                   Change Turret.kP / kD / kS in Panels and run it again. "Turret angle deg" and
 *                   "Turret target deg" are numbers for the Panels graph.
 *  4. SPOT RPM      drives to each of the 8 auto-drive shooting spots (ShootingSpots). At each: the flywheel
 *                   runs at that spot's rpm and the turret aims. Load balls, RT feeds. D-pad up / down rpm,
 *                   D-pad left / right turret trim, X / Y / B log SHORT / GOOD / LONG. A = keep this rpm
 *                   (written into ShootingSpots right away) and go to the next spot, Back = skip it.
 *  5. SHOT MAP      the same at SHOT_P*_X / _Y (spread from about 30 to 105 in from CELL A). Starts at the shot
 *                   map's rpm; prints SHOT_TABLE rows to paste into ShooterCalculator.
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
@TeleOp(name = "Odometry + Shot Tuner", group = "Tuning")
public class OdometryShotTuner extends OpMode {

    // ===== General =====
    public static double MANUAL_POWER = 0.5;        // menu driving
    public static double GOTO_TIMEOUT_S = 7.0;
    public static double ARRIVE_IN = 1.0, ARRIVE_DEG = 3.0;

    // ===== 1. Pod offsets (spin test) =====
    public static double SPIN_X = 24.0, SPIN_Y = 30.0;
    public static double SPIN_TURNS = 3.0;          // each way
    public static double SPIN_POWER = 0.35;         // turning power (lower = less sliding)
    public static double SPIN_SETTLE_S = 0.6;
    public static double SPIN_TIMEOUT_S = 30.0;     // each way: gives up if the robot isn't turning

    // ===== 2. Pod scale (tape test) =====
    public static double SCALE_X = 24.0, SCALE_Y = 24.0;
    public static double FORWARD_TEST_IN = 72.0;    // drives +y (forward, toward the garden)
    public static double STRAFE_TEST_IN = 48.0;     // strafes +x (to the robot's right)

    // ===== 3. Turret =====
    public static String TURRET_STEPS_DEG = "90,0,180,0";   // turret angles (0 = home)
    public static double TURRET_STEP_S = 2.0;
    public static double TURRET_SETTLE_DEG = 2.0;

    // ===== 4 / 5. Shooting =====
    public static double RPM_STEP = 25.0;
    public static double TRIM_STEP_DEG = 0.5;
    // Shot map points (RED, aim at CELL A). Distances to CELL A are roughly: 31, 53, 60, 77, 83, 100, 105 in.
    public static double SHOT_P1_X = 40,  SHOT_P1_Y = 32;
    public static double SHOT_P2_X = 24,  SHOT_P2_Y = 16;
    public static double SHOT_P3_X = 110, SHOT_P3_Y = 24;
    public static double SHOT_P4_X = 128, SHOT_P4_Y = 20;
    public static double SHOT_P5_X = 100, SHOT_P5_Y = 128;
    public static double SHOT_P6_X = 128, SHOT_P6_Y = 128;
    public static double SHOT_P7_X = 132, SHOT_P7_Y = 132;

    private enum Stage { MENU, POD_OFFSETS, POD_SCALE, TURRET, SPOT_RPM, SHOT_MAP }
    private static final Stage[] MENU_ITEMS = {Stage.POD_OFFSETS, Stage.POD_SCALE, Stage.TURRET, Stage.SPOT_RPM, Stage.SHOT_MAP};
    private static final File RESULTS = new File(AppUtil.FIRST_FOLDER, "odometry_shot_tuner.txt");

    private List<LynxModule> hubs;
    private Follower follower;
    private Drive drive;
    private Shooter shooter;
    private Intake intake;
    private Transfer transfer;
    private GoBildaPinpointDriver pinpoint;
    private StartPose startPoseSetter;
    private BatteryTracker battery;
    private Pose startPose;

    private Stage stage = Stage.MENU;
    private int menuIndex = 0;
    private int step = 0;
    private String info = "";
    private final List<String> results = new ArrayList<>();
    private final ElapsedTime stepTimer = new ElapsedTime();

    // driving to a pose
    private Pose goal = null;
    private boolean going = false;

    // button edges, read once per loop
    private boolean pA, pB, pX, pY, pUp, pDown, pLeft, pRight, pBack;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry(),
                PanelsTelemetry.INSTANCE.getFtcTelemetry());
        PanelsDrawing.init();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        drive = new Drive(hardwareMap);
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        shooter = new Shooter(hardwareMap, drive);
        shooter.useTeleopAngleBias = true;   // aim exactly like TeleOp, so the trims found here fit TeleOp
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        startPoseSetter = new StartPose(hardwareMap, follower);
        battery = new BatteryTracker(hardwareMap, "Odometry + Shot Tuner");
        startPose = cornerStart();
    }

    /** Bottom-left corner, intake facing the garden: left side on the red wall, back on the audience wall. */
    private static Pose cornerStart() {
        return new Pose(RobotSize.againstWall(RobotSize.Wall.X_MIN, 90), RobotSize.againstWall(RobotSize.Wall.Y_MIN, 90),
                Math.toRadians(90));
    }

    @Override
    public void init_loop() {
        startPose = cornerStart();
        startPoseSetter.apply(startPose, false);
        battery.initLoop(gamepad1);
        telemetry.addData("Place the robot", "bottom-left corner, intake facing the garden: left side on the red wall,"
                + " back on the audience wall, turret at home");
        telemetry.addData("Start pose", "(%.2f, %.2f) heading 90 (from RobotSize)", startPose.x(), startPose.y());
        telemetry.addData("Odometry", startPoseSetter.status());
        battery.addInitTelemetry(telemetry);
        telemetry.addData("Status", "press START, then pick a stage");
        telemetry.update();
    }

    @Override
    public void start() {
        startPoseSetter.apply(startPose, true);
        shooter.getTurret().zeroAt(0.0);
        intake.start();
        transfer.start();
        battery.start();
        shooter.stop();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        follower.update();
        Pose p = follower.pose();
        drive.setCachedPose(p.x(), p.y(), p.heading());
        battery.update(Double.NaN);
        readButtons();

        if (pB && stage != Stage.MENU) abort("stopped with B");

        boolean shooting = false;
        switch (stage) {
            case MENU:        menu(); break;
            case POD_OFFSETS: podOffsets(); break;
            case POD_SCALE:   podScale(); break;
            case TURRET:      turret(); break;
            case SPOT_RPM:    shooting = shootStage(true); break;
            case SHOT_MAP:    shooting = shootStage(false); break;
        }
        if (stage != Stage.TURRET) {   // the turret stage drives the turret itself
            if (!shooting) { shooter.overrideRpm = Double.NaN; shooter.stop(); }
            shooter.update();
        }
        intake.update();
        transfer.update();

        telemetry.addData("Stage", stage == Stage.MENU ? "MENU" : stage + " (B = stop)");
        telemetry.addData("Do this", info);
        telemetry.addData("Pose", "x %.2f  y %.2f  heading %.2f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Flywheel rpm", shooter.getFlywheel().getRpm());
        telemetry.addData("Flywheel target rpm", shooter.getFlywheel().getTargetRpm());
        battery.addTelemetry(telemetry);
        for (int i = Math.max(0, results.size() - 12); i < results.size(); i++) {
            telemetry.addData("Result " + (i + 1), results.get(i));
        }
        PanelsDrawing.draw(p.x(), p.y(), p.heading(), Double.NaN, Double.NaN, Double.NaN);
        telemetry.update();
    }

    @Override
    public void stop() {
        battery.stop();
        shooter.stop();
        intake.stop();
        transfer.stop();
        saveResults();
    }

    // ================================ MENU ================================

    private void menu() {
        if (pUp) menuIndex = (menuIndex + MENU_ITEMS.length - 1) % MENU_ITEMS.length;
        if (pDown) menuIndex = (menuIndex + 1) % MENU_ITEMS.length;
        follower.manual(-gamepad1.left_stick_y * MANUAL_POWER, -gamepad1.left_stick_x * MANUAL_POWER,
                -gamepad1.right_stick_x * MANUAL_POWER);
        StringBuilder sb = new StringBuilder("D-pad up / down + A:  ");
        for (int i = 0; i < MENU_ITEMS.length; i++) {
            sb.append(i == menuIndex ? "[" : " ").append(i + 1).append(". ").append(MENU_ITEMS[i])
                    .append(i == menuIndex ? "]" : " ").append("  ");
        }
        info = sb.toString() + "   (sticks drive)";
        if (pA) {
            stage = MENU_ITEMS[menuIndex];
            step = 0;
            stepTimer.reset();
            follower.stop();
        }
    }

    private void abort(String why) {
        if (shootTrimActive) { shooter.turretBias = baseTurretBias; shootTrimActive = false; }
        follower.stop();
        transfer.setState(Transfer.State.OFF);
        intake.setState(Intake.State.OFF);
        going = false;
        stage = Stage.MENU;
        step = 0;
        results.add(why);
    }

    // ============================ driving helpers ============================

    /** Start driving to g around the obstacles. False if there's no route (then it aborts). */
    private boolean startGoTo(Pose g) {
        Pose now = follower.pose();
        Path path = ShootingSpotDrive.routePath(now, g);
        if (path == null) { abort(String.format(Locale.US, "no route to (%.0f, %.0f)", g.x(), g.y())); return false; }
        goal = g;
        going = true;
        follower.follow(path);
        stepTimer.reset();
        return true;
    }

    /** Drive a straight line to g, holding g's heading. */
    private void startLine(Pose g) {
        goal = g;
        going = true;
        follower.follow(Paths.line(follower.pose(), g).constant(g));
        stepTimer.reset();
    }

    /** True once arrived (then holds the goal). Aborts on timeout. */
    private boolean arrived() {
        if (!going) return true;
        Pose p = follower.pose();
        double d = Math.hypot(goal.x() - p.x(), goal.y() - p.y());
        double a = Math.abs(Math.toDegrees(wrap(goal.heading() - p.heading())));
        if ((d <= ARRIVE_IN && a <= ARRIVE_DEG) || follower.atParametricEnd()) {
            follower.hold(goal);
            going = false;
            return true;
        }
        if (stepTimer.seconds() > GOTO_TIMEOUT_S) abort(String.format(Locale.US, "timed out %.1f in from the goal", d));
        info = String.format(Locale.US, "driving to (%.1f, %.1f), %.1f in left", goal.x(), goal.y(), d);
        return false;
    }

    // ============================ 1. POD OFFSETS ============================

    private final List<double[]> spinSamples = new ArrayList<>();   // {x, y, unwrapped heading}
    private double spinStartH, spinLastH, spinTotal;
    private double fitFwd, fitLeft, fitRms;

    private void podOffsets() {
        Pose p = follower.pose();
        switch (step) {
            case 0:
                if (startGoTo(new Pose(SPIN_X, SPIN_Y, Math.toRadians(90)))) step = 1;
                break;
            case 1:
                if (arrived()) { step = 2; stepTimer.reset(); }
                break;
            case 2:   // settle, then spin left
                info = "settling";
                if (stepTimer.seconds() >= SPIN_SETTLE_S) {
                    spinSamples.clear();
                    spinStartH = p.heading(); spinLastH = p.heading(); spinTotal = 0;
                    step = 3;
                    stepTimer.reset();
                }
                break;
            case 3:
            case 5: {   // spinning: 3 = left, 5 = right
                double dir = step == 3 ? 1 : -1;
                follower.manual(0, 0, dir * SPIN_POWER);
                spinTotal += wrap(p.heading() - spinLastH);
                spinLastH = p.heading();
                spinSamples.add(new double[]{p.x(), p.y(), spinStartH + spinTotal});
                info = String.format(Locale.US, "spinning %s: %.0f / %.0f deg", dir > 0 ? "left" : "right",
                        Math.abs(Math.toDegrees(spinTotal)), SPIN_TURNS * 360);
                if (stepTimer.seconds() > SPIN_TIMEOUT_S) { abort("spin test: timed out (is the robot turning?)"); break; }
                if (Math.abs(spinTotal) >= SPIN_TURNS * 2 * Math.PI) {
                    follower.manual(0, 0, 0);
                    step++;
                    stepTimer.reset();
                }
                break;
            }
            case 4:   // stop between directions, then spin right
                follower.manual(0, 0, 0);
                info = "stopping";
                if (stepTimer.seconds() >= SPIN_SETTLE_S) {
                    spinStartH = p.heading(); spinLastH = p.heading(); spinTotal = 0;
                    step = 5;
                    stepTimer.reset();
                }
                break;
            case 6:
                follower.manual(0, 0, 0);
                if (stepTimer.seconds() < SPIN_SETTLE_S) { info = "stopping"; break; }
                if (!fitCircle()) { abort("spin test: not enough data"); break; }
                double curLeft = currentXPod(), curFwd = currentYPod();
                double newLeft = curLeft + fitLeft, newFwd = curFwd + fitFwd;
                results.add(String.format(Locale.US,
                        "POD OFFSETS: odometry circled %.2f in (fwd %+.2f, left %+.2f), fit error %.2f in%s",
                        Math.hypot(fitFwd, fitLeft), fitFwd, fitLeft, fitRms, fitRms > 0.5 ? " (noisy: lower SPIN_POWER)" : ""));
                results.add(String.format(Locale.US, "  -> RobotSize.X_POD_LEFT_IN = %.3f;  Y_POD_FORWARD_IN = %.3f;"
                        + "  (now %.3f, %.3f)", newLeft, newFwd, curLeft, curFwd));
                pendingLeft = newLeft; pendingFwd = newFwd;
                follower.hold(new Pose(p.x(), p.y(), p.heading()));
                step = 7;
                saveResults();
                break;
            case 7:
                info = "A = use the new pod offsets now (then run it again to check), B = menu";
                if (pA) {
                    RobotSize.USE_POD_OFFSETS = true;
                    RobotSize.X_POD_LEFT_IN = pendingLeft;
                    RobotSize.Y_POD_FORWARD_IN = pendingFwd;
                    Constants.applyPodOffsets();
                    pinpoint.setOffsets(pendingLeft, pendingFwd, DistanceUnit.INCH);
                    results.add("  pod offsets applied (copy them into RobotSize.java)");
                    stage = Stage.MENU;
                }
                break;
        }
    }

    private double pendingLeft, pendingFwd;

    private static double currentXPod() {
        return RobotSize.USE_POD_OFFSETS ? RobotSize.X_POD_LEFT_IN : Constants.OLD_X_POD_OFFSET;
    }

    private static double currentYPod() {
        return RobotSize.USE_POD_OFFSETS ? RobotSize.Y_POD_FORWARD_IN : Constants.OLD_Y_POD_OFFSET;
    }

    /**
     * The odometry reads a point that is (fwd, left) from the real center, so while spinning in place:
     *   x = cx + fwd cos(h) - left sin(h),   y = cy + fwd sin(h) + left cos(h)
     * Least squares for cx, cy, fwd, left. The real pod offsets are the current ones + (left, fwd).
     */
    private boolean fitCircle() {
        if (spinSamples.size() < 30) return false;
        double[][] a = new double[4][5];   // normal equations [A^T A | A^T b]
        for (double[] s : spinSamples) {
            double c = Math.cos(s[2]), sn = Math.sin(s[2]);
            double[][] rows = {{1, 0, c, -sn, s[0]}, {0, 1, sn, c, s[1]}};
            for (double[] r : rows)
                for (int i = 0; i < 4; i++)
                    for (int j = 0; j < 5; j++) a[i][j] += r[i] * r[j];
        }
        double[] sol = solve4(a);
        if (sol == null) return false;
        fitFwd = sol[2];
        fitLeft = sol[3];
        double sq = 0;
        for (double[] s : spinSamples) {
            double c = Math.cos(s[2]), sn = Math.sin(s[2]);
            double ex = sol[0] + fitFwd * c - fitLeft * sn - s[0];
            double ey = sol[1] + fitFwd * sn + fitLeft * c - s[1];
            sq += ex * ex + ey * ey;
        }
        fitRms = Math.sqrt(sq / spinSamples.size());
        return true;
    }

    private static double[] solve4(double[][] m) {
        for (int col = 0; col < 4; col++) {
            int piv = col;
            for (int r = col + 1; r < 4; r++) if (Math.abs(m[r][col]) > Math.abs(m[piv][col])) piv = r;
            if (Math.abs(m[piv][col]) < 1e-9) return null;
            double[] t = m[col]; m[col] = m[piv]; m[piv] = t;
            for (int r = 0; r < 4; r++) {
                if (r == col) continue;
                double f = m[r][col] / m[col][col];
                for (int k = col; k < 5; k++) m[r][k] -= f * m[col][k];
            }
        }
        double[] x = new double[4];
        for (int i = 0; i < 4; i++) x[i] = m[i][4] / m[i][i];
        return x;
    }

    // ============================ 2. POD SCALE ============================

    private Pose runStart;
    private double odoForward, odoStrafe, realForward, realStrafe, entering;

    private void podScale() {
        Pose p = follower.pose();
        Pose home = new Pose(SCALE_X, SCALE_Y, Math.toRadians(90));
        switch (step) {
            case 0: if (startGoTo(home)) step = 1; break;
            case 1: if (arrived()) step = 2; break;
            case 2:
                info = "FORWARD test: put tape on the floor at the robot's BACK edge, then A (it drives "
                        + (int) FORWARD_TEST_IN + " in forward)";
                if (pA) {
                    runStart = p;
                    startLine(new Pose(p.x(), p.y() + FORWARD_TEST_IN, Math.toRadians(90)));
                    step = 3;
                }
                break;
            case 3:
                if (arrived()) {
                    odoForward = Math.hypot(p.x() - runStart.x(), p.y() - runStart.y());
                    entering = Math.round(odoForward * 10) / 10.0;
                    step = 4;
                }
                break;
            case 4:
                if (enterDistance("FORWARD", odoForward)) { realForward = entering; step = 5; }
                break;
            case 5: if (startGoTo(home)) step = 6; break;
            case 6: if (arrived()) step = 7; break;
            case 7:
                info = "STRAFE test: put tape on the floor at the robot's LEFT side, then A (it strafes "
                        + (int) STRAFE_TEST_IN + " in to its right)";
                if (pA) {
                    runStart = p;
                    startLine(new Pose(p.x() + STRAFE_TEST_IN, p.y(), Math.toRadians(90)));
                    step = 8;
                }
                break;
            case 8:
                if (arrived()) {
                    odoStrafe = Math.hypot(p.x() - runStart.x(), p.y() - runStart.y());
                    entering = Math.round(odoStrafe * 10) / 10.0;
                    step = 9;
                }
                break;
            case 9:
                if (enterDistance("STRAFE", odoStrafe)) {
                    realStrafe = entering;
                    double cur = RobotSize.podTicksPerMm();
                    double sF = odoForward / realForward, sS = odoStrafe / realStrafe;
                    pendingTicks = cur * (sF + sS) / 2.0;
                    results.add(String.format(Locale.US, "POD SCALE: forward odometry %.2f / real %.2f in (x%.4f), "
                            + "strafe %.2f / %.2f in (x%.4f)", odoForward, realForward, sF, odoStrafe, realStrafe, sS));
                    results.add(String.format(Locale.US, "  -> RobotSize.POD_TICKS_PER_MM = %.5f;  (now %.5f)%s",
                            pendingTicks, cur, Math.abs(sF - sS) > 0.01 ? "  forward / strafe differ: check the pods" : ""));
                    saveResults();
                    step = 10;
                }
                break;
            case 10:
                info = "A = use the new pod resolution now, B = menu";
                if (pA) {
                    RobotSize.POD_TICKS_PER_MM = pendingTicks;
                    Constants.applyPodOffsets();
                    pinpoint.setEncoderResolution(pendingTicks, DistanceUnit.MM);
                    results.add("  pod resolution applied (copy it into RobotSize.java)");
                    stage = Stage.MENU;
                }
                break;
        }
    }

    private double pendingTicks;

    /** D-pad up / down +-1 in, right / left +-0.1 in, A = done. */
    private boolean enterDistance(String what, double odo) {
        if (pUp) entering += 1;
        if (pDown) entering -= 1;
        if (pRight) entering += 0.1;
        if (pLeft) entering -= 0.1;
        entering = Math.max(1, Math.round(entering * 10) / 10.0);
        info = String.format(Locale.US, "%s: odometry says %.2f in. Tape-measure the real distance from the tape "
                + "to the same edge: %.1f in  (D-pad up/down 1, right/left 0.1, A = done)", what, odo, entering);
        return pA;
    }

    // ============================ 3. TURRET ============================

    private double[] turretSteps;
    private int turretIndex;
    private double turretOvershoot, turretLastOutside, turretStartAngle;

    private void turret() {
        Turret t = shooter.getTurret();
        if (step == 0) {
            shooter.stop();
            turretSteps = parseSteps(TURRET_STEPS_DEG);
            if (turretSteps.length == 0) { abort("TURRET_STEPS_DEG is empty"); return; }
            turretIndex = 0;
            beginTurretStep(t);
            step = 1;
        }
        double target = turretSteps[turretIndex];
        double angle = Math.toDegrees(t.getAngleRad());
        double err = angle - target;
        double dir = Math.signum(target - turretStartAngle);
        if (dir != 0) turretOvershoot = Math.max(turretOvershoot, err * dir);
        if (Math.abs(err) > TURRET_SETTLE_DEG) turretLastOutside = stepTimer.seconds();
        t.setTargetAngle(Math.toRadians(target));
        t.update();
        telemetry.addData("Turret angle deg", angle);
        telemetry.addData("Turret target deg", target);
        info = String.format(Locale.US, "turret step %d / %d: to %.0f deg (now %.1f)   Turret kP %.3f kD %.3f kS %.3f",
                turretIndex + 1, turretSteps.length, target, angle, Turret.kP, Turret.kD, Turret.kS);
        if (stepTimer.seconds() >= TURRET_STEP_S) {
            boolean settled = turretLastOutside < TURRET_STEP_S - 0.05;
            results.add(String.format(Locale.US, "TURRET %.0f -> %.0f deg: %s, overshoot %.1f deg, final error %+.1f deg",
                    turretStartAngle, target, settled ? String.format(Locale.US, "settled in %.2f s", turretLastOutside)
                            : "NOT settled", Math.max(0, turretOvershoot), err));
            turretIndex++;
            if (turretIndex >= turretSteps.length) {
                results.add(String.format(Locale.US, "  (Turret kP %.3f, kD %.3f, kS %.3f)", Turret.kP, Turret.kD, Turret.kS));
                saveResults();
                stage = Stage.MENU;
                return;
            }
            beginTurretStep(t);
        }
    }

    private void beginTurretStep(Turret t) {
        turretStartAngle = Math.toDegrees(t.getAngleRad());
        turretOvershoot = 0;
        turretLastOutside = 0;
        stepTimer.reset();
    }

    private static double[] parseSteps(String s) {
        List<Double> out = new ArrayList<>();
        for (String part : s.split(",")) {
            try {   // kept inside the turret's soft limits, so the error is measured to where it really goes
                double d = Double.parseDouble(part.trim());
                if (!Double.isNaN(d) && !Double.isInfinite(d)) out.add(Math.max(ShooterCalculator.TURRET_MIN_DEG, Math.min(ShooterCalculator.TURRET_MAX_DEG, d)));
            } catch (NumberFormatException ignored) { }
        }
        double[] a = new double[out.size()];
        for (int i = 0; i < a.length; i++) a[i] = out.get(i);
        return a;
    }

    // ============================ 4 / 5. SHOOTING ============================

    private static final class Target {
        final String name; final Pose pose; double rpm; final boolean top; final ShootingSpots.Kind kind;
        Target(String name, Pose pose, double rpm, boolean top, ShootingSpots.Kind kind) {
            this.name = name; this.pose = pose; this.rpm = rpm; this.top = top; this.kind = kind;
        }
    }

    private final List<Target> targets = new ArrayList<>();
    private int targetIndex;
    private double trimDeg, baseTurretBias;
    private boolean shootTrimActive = false;   // turretBias holds a trim: put baseTurretBias back on exit
    private int shortN, goodN, longN;

    /** Spot rpm (spots = true) or shot map (false). Returns true while the shooter should run. */
    private boolean shootStage(boolean spots) {
        if (step == 0) {
            buildTargets(spots);
            targetIndex = 0;
            baseTurretBias = shooter.turretBias;
            shootTrimActive = true;
            step = 1;
        }
        if (targetIndex >= targets.size()) {
            shooter.turretBias = baseTurretBias;
            shootTrimActive = false;
            saveResults();
            stage = Stage.MENU;
            return false;
        }
        Target tg = targets.get(targetIndex);
        switch (step) {
            case 1:
                if (startGoTo(tg.pose)) step = 2;
                return false;
            case 2:
                if (!arrived()) return false;
                trimDeg = 0; shortN = goodN = longN = 0;
                if (!spots) tg.rpm = ShooterCalculator.rpmAt(ShooterCalculator.shotTable(), distanceTo(tg));
                step = 3;
                return true;
            default:
                break;
        }

        // at the target: rev, aim, tune
        FieldConstants.HiveState cell = spots && tg.pose.y() > cellMiddleY() ? FieldConstants.HiveState.B : FieldConstants.HiveState.A;
        shooter.setTarget(FieldConstants.aimX(FieldConstants.Alliance.RED, cell), FieldConstants.aimY(FieldConstants.Alliance.RED, cell));
        shooter.teleopTopCell = cell == FieldConstants.HiveState.B;
        shooter.setAimCorrection(0.0);
        if (pUp) tg.rpm += RPM_STEP;
        if (pDown) tg.rpm -= RPM_STEP;
        if (pRight) trimDeg += TRIM_STEP_DEG;
        if (pLeft) trimDeg -= TRIM_STEP_DEG;
        if (pX) shortN++;
        if (pY) goodN++;
        if (gamepad1.bWasPressed()) longN++;   // (B is read as "stop" only when not at a target: see readButtons)
        shooter.turretBias = baseTurretBias + Math.toRadians(trimDeg);
        shooter.overrideRpm = tg.rpm;
        shooter.startShooter();

        boolean feed = gamepad1.right_trigger > 0.5;
        boolean load = gamepad1.left_trigger > 0.5;
        transfer.setState(feed ? Transfer.State.FEEDING : load ? Transfer.State.INTAKING : Transfer.State.OFF);
        intake.setState(feed || load ? Intake.State.INTAKING : Intake.State.OFF);

        double dist = distanceTo(tg);
        info = String.format(Locale.US, "%s (%d / %d), %.1f in from CELL %s: %.0f rpm (D-pad up/down), turret trim %+.1f deg "
                        + "(D-pad left/right) | LT load, RT feed | X short %d, Y good %d, B long %d | A keep + next, Back skip,"
                        + " Start = menu", tg.name, targetIndex + 1, targets.size(), dist, cell, tg.rpm, trimDeg,
                shortN, goodN, longN);

        if (pA || pBack) {
            transfer.setState(Transfer.State.OFF);
            intake.setState(Intake.State.OFF);
            if (pA) {
                if (spots) {
                    setSpotRpm(tg.top, tg.kind, tg.rpm);
                    results.add(String.format(Locale.US, "SPOT %s: RED_%s_%s_RPM = %.0f;  turret trim %+.1f deg  (%d short / %d good / %d long, %.1f in)",
                            tg.name, tg.top ? "TOP" : "BOTTOM", spotField(tg.kind), tg.rpm, trimDeg, shortN, goodN, longN, dist));
                } else {
                    int band = bandFor(dist);
                    double minus = band == 0 ? ShooterCalculator.MinusCloseShotMap
                            : band == 1 ? ShooterCalculator.MinusMedShotMap : ShooterCalculator.MinusFarShotMap;
                    results.add(String.format(Locale.US, "SHOT MAP %s: { %3.0f, %4.0f, %d },   // real %.0f rpm at %.1f in, "
                                    + "turret trim %+.1f deg (%d short / %d good / %d long)",
                            tg.name, dist, tg.rpm + minus, band, tg.rpm, dist, trimDeg, shortN, goodN, longN));
                }
            } else {
                results.add(tg.name + ": skipped");
            }
            saveResults();
            targetIndex++;
            step = 1;
        }
        return true;
    }

    private void buildTargets(boolean spots) {
        targets.clear();
        if (spots) {
            for (boolean top : new boolean[]{false, true}) {
                for (ShootingSpots.Kind k : ShootingSpots.Kind.values()) {
                    double[] s = ShootingSpots.spot(FieldConstants.Alliance.RED, top, k);
                    targets.add(new Target((top ? "TOP " : "BOTTOM ") + k, new Pose(s[0], s[1], s[2]), s[3], top, k));
                }
            }
        } else {
            double[][] pts = {{SHOT_P1_X, SHOT_P1_Y}, {SHOT_P2_X, SHOT_P2_Y}, {SHOT_P3_X, SHOT_P3_Y},
                    {SHOT_P4_X, SHOT_P4_Y}, {SHOT_P5_X, SHOT_P5_Y}, {SHOT_P6_X, SHOT_P6_Y}, {SHOT_P7_X, SHOT_P7_Y}};
            for (int i = 0; i < pts.length; i++) {
                targets.add(new Target("P" + (i + 1), new Pose(pts[i][0], pts[i][1], Math.toRadians(90)), 0, false, null));
            }
        }
    }

    /** Turret-pivot distance to the CELL being aimed at (what the shot map uses). */
    private double distanceTo(Target tg) {
        ShooterCalculator.ShotSolution s = shooter.getShot();
        if (s != null && stage != Stage.MENU && step >= 3) return s.distanceIn;
        boolean b = stage == Stage.SPOT_RPM && tg.pose.y() > cellMiddleY();
        FieldConstants.HiveState cell = b ? FieldConstants.HiveState.B : FieldConstants.HiveState.A;
        double h = tg.pose.heading();
        double px = tg.pose.x() + ShooterCalculator.TURRET_OFFSET_FORWARD_IN * Math.cos(h);
        double py = tg.pose.y() + ShooterCalculator.TURRET_OFFSET_FORWARD_IN * Math.sin(h);
        return Math.hypot(FieldConstants.aimX(FieldConstants.Alliance.RED, cell) - px,
                FieldConstants.aimY(FieldConstants.Alliance.RED, cell) - py);
    }

    private static double cellMiddleY() {
        return (FieldConstants.aimY(FieldConstants.Alliance.RED, FieldConstants.HiveState.A)
                + FieldConstants.aimY(FieldConstants.Alliance.RED, FieldConstants.HiveState.B)) / 2.0;
    }

    /** Which shot map band (0 close, 1 medium, 2 far) the nearest SHOT_TABLE row is in. */
    private static int bandFor(double dist) {
        double best = Double.MAX_VALUE;
        int band = 0;
        for (double[] row : ShooterCalculator.SHOT_TABLE) {
            if (Math.abs(row[0] - dist) < best) { best = Math.abs(row[0] - dist); band = (int) row[2]; }
        }
        return band;
    }

    private static String spotField(ShootingSpots.Kind k) {
        switch (k) {
            case DOUBLE_TAP: return "DOUBLE";
            case NORMAL_1:   return "1";
            case NORMAL_2:   return "2";
            default:         return "LOW_BATT";
        }
    }

    private static void setSpotRpm(boolean top, ShootingSpots.Kind k, double rpm) {
        if (top) {
            switch (k) {
                case DOUBLE_TAP: ShootingSpots.RED_TOP_DOUBLE_RPM = rpm; break;
                case NORMAL_1:   ShootingSpots.RED_TOP_1_RPM = rpm; break;
                case NORMAL_2:   ShootingSpots.RED_TOP_2_RPM = rpm; break;
                default:         ShootingSpots.RED_TOP_LOW_BATT_RPM = rpm; break;
            }
        } else {
            switch (k) {
                case DOUBLE_TAP: ShootingSpots.RED_BOTTOM_DOUBLE_RPM = rpm; break;
                case NORMAL_1:   ShootingSpots.RED_BOTTOM_1_RPM = rpm; break;
                case NORMAL_2:   ShootingSpots.RED_BOTTOM_2_RPM = rpm; break;
                default:         ShootingSpots.RED_BOTTOM_LOW_BATT_RPM = rpm; break;
            }
        }
    }

    // ============================ misc ============================

    private void readButtons() {
        pA = gamepad1.aWasPressed();
        pX = gamepad1.xWasPressed();
        pY = gamepad1.yWasPressed();
        pUp = gamepad1.dpadUpWasPressed();
        pDown = gamepad1.dpadDownWasPressed();
        pLeft = gamepad1.dpadLeftWasPressed();
        pRight = gamepad1.dpadRightWasPressed();
        pBack = gamepad1.backWasPressed();
        // At a shooting target B logs "LONG" (read there); Start goes back to the menu instead.
        boolean atTarget = (stage == Stage.SPOT_RPM || stage == Stage.SHOT_MAP) && step >= 3;
        pB = atTarget ? gamepad1.startWasPressed() : gamepad1.bWasPressed();
    }

    private void saveResults() {
        try (FileWriter w = new FileWriter(RESULTS, false)) {
            for (String r : results) w.write(r + "\n");
        } catch (IOException e) {
            RobotLog.ww("OdometryShotTuner", e, "could not write %s", RESULTS);
        }
    }

    private static double wrap(double a) {
        return a - 2.0 * Math.PI * Math.floor((a + Math.PI) / (2.0 * Math.PI));
    }
}
