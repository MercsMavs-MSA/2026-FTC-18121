package org.firstinspires.ftc.teamcode.Maverick.Tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Tunes the two IMUs against each other: the one in the goBILDA Pinpoint (the heading the robot uses) and the
 * one in the Control Hub (the backup). At the end it shows lines to copy into pedro/Constants.java.
 *
 * Follow the screen. A = next step. While the robot spins by itself, B or any stick stops it (A retries).
 *   1. MOUNTING  open space: turns once by itself and works out which way the Control Hub is mounted.
 *   2. WALL      you push the BACK flat against a wall. This is the exact starting angle.
 *   3. DRIFT     hands off: stands still for DRIFT_S and measures how fast each heading creeps.
 *   4. SPIN      open space: spins SPIN_TURNS turns by itself.
 *   5. WALL      BACK flat against the SAME wall. The robot has now really turned a whole number of turns, so
 *                whatever an IMU says beyond that is its scale error.
 *   6. DRIVE     you drive like in a match. Records how far apart the two normally get.
 *
 * The sticks are robot-centric here. Doesn't touch the shooter, intake or turret. Not run on a robot yet.
 */
@Config
@Configurable   // Panels: settings editable live
@TeleOp(name = "IMU Compare Tuner", group = "Tuning")
public class ImuCompareTuner extends LinearOpMode {

    public static String HUB_IMU_NAME = "imu";      // the Control Hub IMU's name in the robot configuration
    public static double SPIN_POWER = 0.35;
    public static double SPIN_TURNS = 10.0;         // more turns = more accurate scale
    public static double SPIN_TIMEOUT_S = 60.0;
    public static double DRIFT_S = 30.0;
    public static double DRIVE_MIN_S = 30.0;        // step 6 can't be finished before this
    public static double MAX_SCALE_ERROR = 0.05;    // more than 5% off = something went wrong, don't use it
    public static double MAX_WALL_ERROR_DEG = 40.0; // Pinpoint further than this from whole turns = not the same wall
    public static double PINPOINT_OK_ERROR = 0.0025;// the Pinpoint is calibrated by goBILDA: leave it alone within 0.25%
    // Turning fast, the two are read a few ms apart and look different when they aren't. Only count slower than this.
    public static double COMPARE_MAX_DEG_S = 30.0;
    public static double MIN_WARN_DEG = 3.0;        // never suggest a warning limit below this

    /** The OpMode was stopped. */
    private static class Stopped extends RuntimeException {}

    private Drive drive;
    private GoBildaPinpointDriver pinpoint;
    private IMU hubImu;

    // Total turned since the last reset (degrees, not wrapped, left = +)
    private double pinTotal, hubTotal, pinLast, hubLast;
    private double turnRate;                 // Pinpoint, deg/s
    private double hubReadMs = 0;            // how long one hub IMU read takes (smoothed)
    private boolean hubTracking = false;

    private String step = "", help = "", detail = "";
    private final List<String> notes = new ArrayList<>();
    private boolean aWas = true;             // true: an A already held at START doesn't count

    // Results (start with what's in Constants, so a failed step keeps the old value)
    private LogoFacingDirection logo = Constants.HUB_IMU_LOGO;
    private UsbFacingDirection usb = Constants.HUB_IMU_USB;
    private double hubScale = Constants.HUB_IMU_SCALE;
    private double pinScalar = Constants.PINPOINT_YAW_SCALAR;
    private double warnDeg = Constants.IMU_WARN_DEG;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubImu = hardwareMap.tryGet(IMU.class, HUB_IMU_NAME);
        if (hubImu == null) {
            telemetry.addLine("No Control Hub IMU called \"" + HUB_IMU_NAME + "\" in the robot configuration.");
            telemetry.addLine("Add it (Control Hub -> I2C Bus 0) and INIT again.");
            telemetry.update();
            waitForStart();
            return;
        }
        drive = new Drive(hardwareMap);       // resets the Pinpoint: keep the robot still
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        while (opModeInInit()) {
            drive.updatePose();
            telemetry.addLine("IMU COMPARE TUNER: keep the robot STILL until this says READY");
            telemetry.addData("Pinpoint", drive.odometryStatus());
            telemetry.addLine("Needs open space and a flat wall. Takes about 4 minutes.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        try {
            findMounting();
            measureScaleAndDrift();
            measureDriving();
            showResults();
        } catch (Stopped ignored) {
            // OpMode stopped: nothing left to do
        } finally {
            drive.stop();
        }
    }

    // ===================================================================================================
    // Step 1
    /**
     * With the hub set as "logo up, USB forward", its robot axes ARE the hub's own axes: +Z out of the logo,
     * +Y out of the USB port, +X = USB x logo. Turning left on a flat floor is a turn about straight up, so the
     * axis that sees the turn is the one pointing up. Which way the hub faces sideways only adds a constant to
     * the heading, so it doesn't matter here.
     */
    private void findMounting() {
        while (true) {
            step = "1/6 HUB MOUNTING";
            help = "Robot in OPEN SPACE. Press A: it turns once by itself.";
            driveUntilA();
            hubTracking = false;
            if (!hubImu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    LogoFacingDirection.UP, UsbFacingDirection.FORWARD)))) {
                detail = "The hub IMU didn't start. Press A to try again.";
                continue;
            }
            double[] sum = new double[3];
            boolean ok = spin(1.0, () -> {
                AngularVelocity w = hubImu.getRobotAngularVelocity(AngleUnit.DEGREES);
                double dir = Math.signum(turnRate);   // so it works whichever way it spins
                sum[0] += dir * w.xRotationRate;
                sum[1] += dir * w.yRotationRate;
                sum[2] += dir * w.zRotationRate;
            });
            if (!ok) continue;

            double len = Math.sqrt(sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]);
            if (len < 1) { detail = "The hub IMU didn't see the turn. Press A to try again."; continue; }
            int axis = 0;
            for (int i = 1; i < 3; i++) if (Math.abs(sum[i]) > Math.abs(sum[axis])) axis = i;
            boolean up = sum[axis] > 0;
            double tilt = Math.toDegrees(Math.acos(Math.min(1.0, Math.abs(sum[axis]) / len)));

            if (axis == 2) {
                logo = up ? LogoFacingDirection.UP : LogoFacingDirection.DOWN;
                usb = UsbFacingDirection.FORWARD;
            } else if (axis == 1) {
                logo = LogoFacingDirection.FORWARD;
                usb = up ? UsbFacingDirection.UP : UsbFacingDirection.DOWN;
            } else {
                logo = up ? LogoFacingDirection.LEFT : LogoFacingDirection.RIGHT;
                usb = UsbFacingDirection.FORWARD;
            }
            pause(500);   // standing still while the hub IMU restarts
            if (!hubImu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logo, usb)))) {
                detail = "The hub IMU didn't restart. Press A to try again.";
                continue;
            }
            hubTracking = true;
            resetTotals();
            notes.add(String.format(Locale.US, "Mounting: found, tilted %.0f deg%s", tilt,
                    tilt > 10 ? " (hub isn't mounted square: its heading will be less accurate)" : ""));
            detail = "";
            return;
        }
    }

    // ===================================================================================================
    // Steps 2 to 5
    private void measureScaleAndDrift() {
        while (true) {
            step = "2/6 WALL";
            help = "Push the robot's BACK flat against a wall, let go of the sticks, press A.";
            driveUntilA();
            pause(500);
            resetTotals();

            step = "3/6 DRIFT";
            help = "Hands off: don't touch the robot.";
            ElapsedTime t = new ElapsedTime();
            while (t.seconds() < DRIFT_S) {
                tick();
                detail = String.format(Locale.US, "%.0f s left", DRIFT_S - t.seconds());
            }
            double perMin = 60.0 / DRIFT_S;
            String drift = String.format(Locale.US, "Drift standing still: Pinpoint %+.2f, hub %+.2f deg / minute",
                    pinTotal * perMin, hubTotal * perMin);
            detail = "";
            resetTotals();   // still flat on the wall: the spin is counted from here

            boolean spun = false;
            while (!spun) {
                step = "4/6 SPIN";
                help = String.format(Locale.US, "Drive to OPEN SPACE. Press A: it spins %.0f turns by itself.", SPIN_TURNS);
                driveUntilA();
                spun = spin(SPIN_TURNS, null);   // stopped early: A spins again, the totals keep counting
            }

            step = "5/6 WALL AGAIN";
            help = "BACK flat against the SAME wall, let go of the sticks, press A.";
            driveUntilA();
            pause(500);

            double turns = Math.rint(pinTotal / 360.0);   // really turned: exactly this many
            double real = turns * 360.0;
            double pinError = turns == 0 ? 1 : real / pinTotal - 1.0;     // + = reads too little
            double hubError = turns == 0 || hubTotal == 0 ? 1 : real / hubTotal - 1.0;
            RobotLog.ii("ImuCompareTuner", "turns %.0f, pinpoint %.2f deg, hub %.2f deg", turns, pinTotal, hubTotal);

            // The Pinpoint is good to a few degrees over the whole spin, so far off means another wall or not flat
            if (Math.abs(turns) < SPIN_TURNS / 2 || Math.abs(pinTotal - real) > MAX_WALL_ERROR_DEG
                    || Math.abs(pinError) > MAX_SCALE_ERROR
                    || Math.abs(hubError) > MAX_SCALE_ERROR) {
                detail = String.format(Locale.US, "That didn't work (Pinpoint %.0f, hub %.0f deg, should be %.0f). "
                        + "Same wall? Flat? Doing it again.", pinTotal, hubTotal, real);
                continue;
            }
            notes.add(drift);
            hubScale = real / hubTotal;
            notes.add(String.format(Locale.US, "Hub error: %+.2f deg per turn", (hubTotal - real) / Math.abs(turns)));
            double inUse = pinpoint.getYawScalar();
            boolean fine = Math.abs(pinError) <= PINPOINT_OK_ERROR;
            boolean readable = inUse > 0.5 && inUse < 1.5;
            if (!fine && readable) pinScalar = inUse * real / pinTotal;
            notes.add(String.format(Locale.US, "Pinpoint error: %+.2f deg per turn -> %s",
                    (pinTotal - real) / Math.abs(turns),
                    fine ? "good, scalar not changed"
                         : readable ? String.format(Locale.US, "scalar %.5f -> %.5f", inUse, pinScalar)
                                    : "off, but its scalar couldn't be read: not changed"));
            detail = "";
            return;
        }
    }

    // ===================================================================================================
    // Step 6
    private void measureDriving() {
        step = "6/6 DRIVE";
        help = String.format(Locale.US, "Drive like in a match for at least %.0f s, then press A.", DRIVE_MIN_S);
        // Use the new Pinpoint scale from here on, in the numbers only: the Pinpoint itself keeps its scalar
        double inUse = pinpoint.getYawScalar();
        double pinFix = pinScalar > 0 && inUse > 0.5 && inUse < 1.5 ? pinScalar / inUse : 1.0;
        resetTotals();
        double worst = 0, worstFast = 0;
        ElapsedTime t = new ElapsedTime();
        while (true) {
            tick();
            stickDrive();
            double diff = Math.abs(pinTotal * pinFix - hubTotal * hubScale);
            if (Math.abs(turnRate) <= COMPARE_MAX_DEG_S) worst = Math.max(worst, diff);
            else worstFast = Math.max(worstFast, diff);
            detail = String.format(Locale.US, "%.0f s | apart now %.1f deg | most: %.1f slow, %.1f turning fast",
                    t.seconds(), diff, worst, worstFast);
            if (aPressed() && t.seconds() >= DRIVE_MIN_S) break;
        }
        drive.stop();
        warnDeg = Math.max(MIN_WARN_DEG, Math.ceil(2 * worst));   // twice the normal difference
        notes.add(String.format(Locale.US, "Driving %.0f s: at most %.1f deg apart (%.1f while turning fast)",
                t.seconds(), worst, worstFast));
        if (worst > 5) notes.add("That's a lot. Check both are mounted tight, then run this again.");
        detail = "";
    }

    private void showResults() {
        notes.add(String.format(Locale.US, "One hub IMU read takes %.1f ms", hubReadMs));
        List<String> lines = new ArrayList<>();
        lines.add("public static LogoFacingDirection HUB_IMU_LOGO = LogoFacingDirection." + logo + ";");
        lines.add("public static UsbFacingDirection HUB_IMU_USB = UsbFacingDirection." + usb + ";");
        lines.add(String.format(Locale.US, "public static double HUB_IMU_SCALE = %.5f;", hubScale));
        lines.add(String.format(Locale.US, "public static double PINPOINT_YAW_SCALAR = %.5f;", pinScalar));
        lines.add(String.format(Locale.US, "public static double IMU_WARN_DEG = %.1f;", warnDeg));
        for (String s : lines) RobotLog.ii("ImuCompareTuner", s);
        for (String s : notes) RobotLog.ii("ImuCompareTuner", s);
        while (opModeIsActive()) {
            telemetry.addLine("DONE. Copy into pedro/Constants.java:");
            for (String s : lines) telemetry.addLine(s);
            telemetry.addLine("");
            for (String s : notes) telemetry.addLine(s);
            telemetry.update();
            sleep(100);
        }
    }

    // ===================================================================================================
    /** One loop: read both IMUs, add up the turning, show the screen. */
    private void tick() {
        if (!opModeIsActive()) throw new Stopped();
        drive.updatePose();
        double pin = Math.toDegrees(drive.getHeadingRad());
        turnRate = pinpoint.getHeadingVelocity(
                UnnormalizedAngleUnit.DEGREES);
        pinTotal += wrap(pin - pinLast);
        pinLast = pin;
        if (hubTracking) {
            double hub = readHub();
            hubTotal += wrap(hub - hubLast);
            hubLast = hub;
        }

        telemetry.addLine(step);
        telemetry.addLine(help);
        if (!detail.isEmpty()) telemetry.addLine(detail);
        telemetry.addData("Pinpoint turned", "%.1f deg", pinTotal);
        telemetry.addData("Hub turned", hubTracking ? String.format(Locale.US, "%.1f deg", hubTotal) : "-");
        telemetry.addData("Pinpoint status", drive.odometryStatus());
        for (String s : notes) telemetry.addLine(s);
        telemetry.update();
    }

    private double readHub() {
        long start = System.nanoTime();
        double deg = hubImu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        double ms = (System.nanoTime() - start) / 1e6;
        hubReadMs = hubReadMs == 0 ? ms : hubReadMs + 0.05 * (ms - hubReadMs);
        return deg;
    }

    /** Count both from 0 from here. */
    private void resetTotals() {
        drive.updatePose();
        pinLast = Math.toDegrees(drive.getHeadingRad());
        if (hubTracking) hubLast = readHub();
        pinTotal = 0;
        hubTotal = 0;
    }

    /** The driver drives until A is pressed; the robot is stopped after. */
    private void driveUntilA() {
        do {
            tick();
            stickDrive();
        } while (!aPressed());
        drive.stop();
        detail = "";
    }

    /** Spins in place by itself. false = stopped early (B, a stick, or it isn't turning). */
    private boolean spin(double turns, Runnable everyLoop) {
        double from = pinTotal;
        ElapsedTime t = new ElapsedTime();
        try {
            while (Math.abs(pinTotal - from) < turns * 360.0) {
                tick();
                detail = String.format(Locale.US, "spinning: %.1f / %.0f turns. B or a stick = stop",
                        Math.abs(pinTotal - from) / 360.0, turns);
                if (gamepad1.b || sticksMoved()) { detail = "Stopped. Press A to try again."; return false; }
                if (t.seconds() > SPIN_TIMEOUT_S || (t.seconds() > 2 && Math.abs(pinTotal - from) < 10)) {
                    detail = "It isn't turning (fast enough). Raise SPIN_POWER, then press A.";
                    return false;
                }
                drive.drive(0, 0, 1, SPIN_POWER);
                if (everyLoop != null) everyLoop.run();
            }
            detail = "";
            return true;
        } finally {
            drive.stop();
        }
    }

    private void pause(double ms) {
        ElapsedTime t = new ElapsedTime();
        while (t.milliseconds() < ms) tick();
    }

    private void stickDrive() {
        drive.teleopDrive(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, true, false);
    }

    private boolean sticksMoved() {
        return Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > 0.3 || Math.abs(gamepad1.right_stick_x) > 0.3;
    }

    private boolean aPressed() {
        boolean now = gamepad1.a;
        boolean pressed = now && !aWas;
        aWas = now;
        return pressed;
    }

    private static double wrap(double deg) {
        return AngleUnit.normalizeDegrees(deg);
    }
}
