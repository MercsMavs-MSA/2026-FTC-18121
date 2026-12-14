package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Vision;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.Drive;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.ShooterCalculator;

import java.util.ArrayDeque;
import java.util.Iterator;

/**
 * TESTING: Limelight position correction (MegaTag). Fixes the odometry's X / Y, so the DISTANCE (and with it
 * the shot map rpm) is right, not just the turret angle like Vision's aim correction.
 *
 * When the Limelight sees AprilTags clearly and the robot and turret are (nearly) still, it works out where
 * the robot is on the field and nudges the odometry a small step toward it. Heading is never changed: the
 * Pinpoint's heading is better than the camera's.
 *
 * Toggle: ENABLED (Panels / Dashboard, live). Off = nothing here touches the odometry.
 *
 * ===== LIMELIGHT SETUP (web UI, once) =====
 * The camera is on the TURRET, so the Limelight can't know where the robot is by itself. Set the Limelight's
 * "robot space camera pose" to forward 0, side 0, up 0, yaw 0 (pitch / roll as the camera is really mounted).
 * Then the "botpose" it reports is the CAMERA's pose, and this file turns it into the robot's pose using the
 * turret angle when the picture was taken, Vision.CAMERA_FORWARD_IN / CAMERA_LEFT_IN and
 * ShooterCalculator.TURRET_OFFSET_*. The Limelight also needs the BIOBUZZ field map (AprilTag pipeline).
 *
 * ===== FIELD FRAME =====
 * The Limelight reports FTC field coordinates (origin at the field center, meters). FIELD_ROTATION_DEG turns
 * them into Pedro's frame (origin in the corner, inches). If it's wrong, the "LL pose calib" telemetry line
 * shows how far the camera pose is from odometry for each of the 4 rotations: with the robot parked where the
 * odometry is known good, pick the rotation with the smallest error.
 *
 * ===== SAFETY =====
 * Only frames with enough tags, close enough, new enough, inside the field, and within MAX_JUMP_IN of the
 * odometry are used. Each correction moves the pose at most MAX_STEP_IN, and only GAIN of the error.
 */
@Config         // FTC Dashboard
@Configurable   // Panels: every setting below is editable live
public class LimelightPoseCorrection {

    // ===== MAIN TOGGLE =====
    public static boolean ENABLED = false;

    // ===== Which Limelight pose =====
    // true = MegaTag2: we tell the Limelight the camera's heading (from the Pinpoint + turret), it only solves
    // the position. Much steadier, works with 1 tag. false = MegaTag1: the Limelight solves everything itself.
    public static boolean USE_MEGATAG2 = true;
    public static int MIN_TAGS_MT2 = 1;
    public static int MIN_TAGS_MT1 = 2;               // MegaTag1 with 1 tag is too noisy
    public static double MAX_TAG_DIST_IN = 100.0;     // average tag distance: farther = less accurate, ignored

    // ===== Field frame (Limelight FTC field -> Pedro) =====
    // Pedro point = rotate(FTC point, FIELD_ROTATION_DEG) + (72, 72). 90 is Pedro's usual convention.
    public static double FIELD_ROTATION_DEG = 90.0;
    public static double FIELD_CENTER_X_IN = 72.0;
    public static double FIELD_CENTER_Y_IN = 72.0;

    // ===== When to trust a frame =====
    public static double MAX_ROBOT_SPEED_IN_S = 10.0;   // robot driving faster than this: skip (motion blur, latency)
    public static double MAX_ROBOT_TURN_DEG_S = 30.0;
    public static double MAX_TURRET_SPEED_DEG_S = 30.0;
    public static double MAX_FRAME_AGE_MS = 100.0;
    public static double MAX_JUMP_IN = 12.0;            // vision this far from odometry = bad frame, ignored
    public static double FIELD_MARGIN_IN = 2.0;         // pose outside the field (by more than this) = ignored

    // ===== How hard to correct =====
    public static double GAIN = 0.15;                   // share of the error fixed per correction
    public static double MAX_STEP_IN = 0.75;            // largest move per correction
    public static double MIN_ERROR_IN = 0.25;           // smaller errors are left alone (no jitter)
    public static double MIN_INTERVAL_MS = 100.0;       // at most this often

    private static final double M_TO_IN = 39.3700787;
    private static final double HISTORY_S = 0.5;

    private final Limelight3A limelight;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime sinceApplied = new ElapsedTime();
    // {time s, x, y, heading rad, turret rad}: to match each frame to where the robot was when it was taken
    private final ArrayDeque<double[]> history = new ArrayDeque<>();

    private double lastFrameTimestamp = Double.NaN;
    private double lastX = Double.NaN, lastY, lastH, lastT;
    private double speedInS = 0.0, turnDegS = 0.0;

    // telemetry
    private String status = "off";
    private String missing = null;   // set if the Limelight isn't in the configuration
    private double visX = Double.NaN, visY = Double.NaN, errX = 0, errY = 0;
    private double rawFtcX = Double.NaN, rawFtcY = Double.NaN;   // camera pose from the Limelight, inches, FTC frame
    private double camOffsetX = 0, camOffsetY = 0;               // robot -> camera at frame time (Pedro frame)
    private double odoAtFrameX = Double.NaN, odoAtFrameY = Double.NaN;
    private int tags = 0, used = 0, rejected = 0;
    private double avgDistIn = Double.NaN;
    private double totalShiftIn = 0.0;

    public LimelightPoseCorrection(HardwareMap hardwareMap) {
        // Same Limelight object Vision uses (the hardware map hands out one instance per name).
        Limelight3A ll = null;
        try {
            ll = hardwareMap.get(Limelight3A.class, Vision.DEVICE_NAME);
        } catch (Exception e) {
            missing = "no \"" + Vision.DEVICE_NAME + "\" in the robot configuration";   // TeleOp still runs
        }
        limelight = ll;
        if (limelight != null && !limelight.isRunning()) {
            limelight.setPollRateHz(Vision.POLL_RATE_HZ);
            limelight.pipelineSwitch(Vision.PIPELINE);
            limelight.start();
        }
    }

    /**
     * Call once per loop, right after drive.updatePose() (and any manual pose reset).
     * @param allowed false = don't touch the pose this loop (e.g. while Pedro holds position: moving the
     *                pose would make the hold drive the robot)
     */
    public void update(Drive drive, double turretAngleRad, double turretVelRadS, boolean allowed) {
        double now = clock.seconds();
        double x = drive.getX(), y = drive.getY(), h = drive.getHeadingRad();
        trackMotion(now, x, y, h);
        history.addLast(new double[]{now, x, y, h, turretAngleRad});
        while (history.size() > 2 && now - history.peekFirst()[0] > HISTORY_S) history.removeFirst();

        if (!ENABLED) { status = "OFF (LimelightPoseCorrection.ENABLED)"; return; }
        if (limelight == null) { status = missing; return; }

        // MegaTag2 needs the camera's heading in the Limelight's field frame, every loop.
        double camHeadingPedro = h + turretAngleRad + ShooterCalculator.turretZeroOffsetRad()
                + Math.toRadians(Vision.CAMERA_YAW_OFFSET_DEG);
        if (USE_MEGATAG2) {
            limelight.updateRobotOrientation(Math.toDegrees(wrap(camHeadingPedro - Math.toRadians(FIELD_ROTATION_DEG))));
        }

        LLResult result = limelight.getLatestResult();
        if (result == null) { status = "no result from the Limelight"; return; }
        if (result.getTimestamp() == lastFrameTimestamp) return;   // same frame as last loop
        lastFrameTimestamp = result.getTimestamp();
        if (!result.isValid()) { status = "no tags in view"; tags = 0; return; }

        tags = result.getBotposeTagCount();
        avgDistIn = result.getBotposeAvgDist() * M_TO_IN;
        double ageMs = Math.max(0, result.getStaleness()) + result.getCaptureLatency() + result.getTargetingLatency();

        Pose3D cam = USE_MEGATAG2 ? result.getBotpose_MT2() : result.getBotpose();
        if (cam == null) { status = "no botpose (field map loaded?)"; return; }
        Position p = cam.getPosition().toUnit(DistanceUnit.INCH);
        rawFtcX = p.x;
        rawFtcY = p.y;
        if (rawFtcX == 0.0 && rawFtcY == 0.0) { status = "botpose is 0,0 (no solve)"; return; }

        // ----- checks -----
        int minTags = USE_MEGATAG2 ? MIN_TAGS_MT2 : MIN_TAGS_MT1;
        if (tags < minTags) { status = "only " + tags + " tag(s), need " + minTags; return; }
        if (avgDistIn > MAX_TAG_DIST_IN) { status = String.format("tags too far (%.0f in)", avgDistIn); return; }
        if (ageMs > MAX_FRAME_AGE_MS) { status = "frame too old"; return; }
        if (speedInS > MAX_ROBOT_SPEED_IN_S) { status = String.format("waiting: driving %.0f in/s", speedInS); return; }
        if (Math.abs(turnDegS) > MAX_ROBOT_TURN_DEG_S) { status = "waiting: robot turning"; return; }
        if (Math.abs(Math.toDegrees(turretVelRadS)) > MAX_TURRET_SPEED_DEG_S) { status = "waiting: turret moving"; return; }

        // ----- camera pose (FTC) -> robot pose (Pedro), using where the robot / turret were at the picture -----
        double[] at = sampleAt(now - ageMs / 1000.0);
        double ph = at[3], pTurret = at[4];
        double[] camPedro = ftcToPedro(rawFtcX, rawFtcY, FIELD_ROTATION_DEG);
        double shotHeading = ph + pTurret + ShooterCalculator.turretZeroOffsetRad();
        // robot center -> turret pivot (robot frame), pivot -> camera (turret frame)
        double fwd = ShooterCalculator.TURRET_OFFSET_FORWARD_IN, left = ShooterCalculator.TURRET_OFFSET_LEFT_IN;
        camOffsetX = fwd * Math.cos(ph) - left * Math.sin(ph)
                + Vision.CAMERA_FORWARD_IN * Math.cos(shotHeading) - Vision.CAMERA_LEFT_IN * Math.sin(shotHeading);
        camOffsetY = fwd * Math.sin(ph) + left * Math.cos(ph)
                + Vision.CAMERA_FORWARD_IN * Math.sin(shotHeading) + Vision.CAMERA_LEFT_IN * Math.cos(shotHeading);
        visX = camPedro[0] - camOffsetX;
        visY = camPedro[1] - camOffsetY;
        odoAtFrameX = at[1];
        odoAtFrameY = at[2];

        if (visX < -FIELD_MARGIN_IN || visX > 144 + FIELD_MARGIN_IN || visY < -FIELD_MARGIN_IN || visY > 144 + FIELD_MARGIN_IN) {
            rejected++;
            status = String.format("rejected: outside the field (%.0f, %.0f)", visX, visY);
            return;
        }
        // Error against the odometry AT THE PICTURE, so robot motion since then doesn't count as error.
        errX = visX - odoAtFrameX;
        errY = visY - odoAtFrameY;
        double err = Math.hypot(errX, errY);
        if (err > MAX_JUMP_IN) {
            rejected++;
            status = String.format("rejected: %.1f in from odometry (max %.0f)", err, MAX_JUMP_IN);
            return;
        }
        if (!allowed) { status = String.format("paused (holding position) | error %.1f in", err); return; }
        if (err < MIN_ERROR_IN) { status = String.format("good: odometry within %.2f in", err); return; }
        if (sinceApplied.milliseconds() < MIN_INTERVAL_MS) return;

        // ----- small step toward the camera -----
        double stepX = GAIN * errX, stepY = GAIN * errY;
        double step = Math.hypot(stepX, stepY);
        if (step > MAX_STEP_IN) { stepX *= MAX_STEP_IN / step; stepY *= MAX_STEP_IN / step; step = MAX_STEP_IN; }
        drive.setPose(new Pose2D(DistanceUnit.INCH, x + stepX, y + stepY, AngleUnit.RADIANS, h));   // heading kept
        sinceApplied.reset();
        totalShiftIn += step;
        used++;
        status = String.format("CORRECTING: error %.1f in, moved %.2f in", err, step);
    }

    /** Clears the motion tracking, e.g. after a manual pose reset (the jump isn't real motion). */
    public void reset() {
        lastX = Double.NaN;
        history.clear();
        totalShiftIn = 0.0;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("LL pose", "%s | %s | tags %d, %.0f in away | used %d, rejected %d, total moved %.1f in",
                status, USE_MEGATAG2 ? "MT2" : "MT1", tags, Double.isNaN(avgDistIn) ? 0 : avgDistIn,
                used, rejected, totalShiftIn);
        if (!Double.isNaN(visX)) {
            telemetry.addData("LL pose vs odometry", "camera says (%.1f, %.1f) | odometry (%.1f, %.1f) | error (%+.1f, %+.1f) in",
                    visX, visY, odoAtFrameX, odoAtFrameY, errX, errY);
        }
        if (!Double.isNaN(rawFtcX) && !Double.isNaN(odoAtFrameX)) {
            // FIELD_ROTATION_DEG check: error between camera and odometry for each rotation (smallest = right one)
            StringBuilder sb = new StringBuilder();
            for (int r = 0; r < 360; r += 90) {
                double[] c = ftcToPedro(rawFtcX, rawFtcY, r);
                double e = Math.hypot(c[0] - camOffsetX - odoAtFrameX, c[1] - camOffsetY - odoAtFrameY);
                sb.append(String.format("%d: %.1f in%s   ", r, e, r == (int) Math.round(FIELD_ROTATION_DEG) % 360 ? " (set)" : ""));
            }
            telemetry.addData("LL pose calib (FIELD_ROTATION_DEG)", sb.toString());
        }
    }

    // ===== helpers =====

    private void trackMotion(double now, double x, double y, double h) {
        if (!Double.isNaN(lastX)) {
            double dt = now - lastT;
            if (dt > 1e-3) {
                double v = Math.hypot(x - lastX, y - lastY) / dt;
                double w = Math.toDegrees(wrap(h - lastH)) / dt;
                speedInS += 0.3 * (v - speedInS);
                turnDegS += 0.3 * (w - turnDegS);
            }
        }
        lastX = x; lastY = y; lastH = h; lastT = now;
    }

    /** FTC field point (inches, center origin) -> Pedro (inches, corner origin), rotated by rotDeg. */
    private static double[] ftcToPedro(double fx, double fy, double rotDeg) {
        double r = Math.toRadians(rotDeg);
        return new double[]{
                fx * Math.cos(r) - fy * Math.sin(r) + FIELD_CENTER_X_IN,
                fx * Math.sin(r) + fy * Math.cos(r) + FIELD_CENTER_Y_IN,
        };
    }

    /** Robot / turret sample at time t, interpolated from the history. */
    private double[] sampleAt(double t) {
        double[] before = null, after = null;
        Iterator<double[]> it = history.iterator();
        while (it.hasNext()) {
            double[] s = it.next();
            if (s[0] <= t) before = s;
            else { after = s; break; }
        }
        if (before == null) return history.peekFirst();
        if (after == null) return before;
        double k = (t - before[0]) / Math.max(1e-6, after[0] - before[0]);
        return new double[]{
                t,
                before[1] + k * (after[1] - before[1]),
                before[2] + k * (after[2] - before[2]),
                before[3] + k * wrap(after[3] - before[3]),
                before[4] + k * (after[4] - before[4]),
        };
    }

    private static double wrap(double a) {
        return a - 2.0 * Math.PI * Math.floor((a + Math.PI) / (2.0 * Math.PI));
    }
}
