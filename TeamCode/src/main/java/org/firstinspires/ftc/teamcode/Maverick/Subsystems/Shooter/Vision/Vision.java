package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Vision;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.ShooterCalculator;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

/**
 * Vision aim correction from the turret-mounted Limelight 3A (USB, AprilTag pipeline).
 *
 * Odometry aims the turret first. The camera then measures where the up CELL's tag row really is, and the
 * difference becomes an angle correction that Shooter adds to the turret aim, so the turret turns until the
 * camera is centered on the CELL. It only changes the aim: the pose and the distance used for the flywheel
 * rpm still come from odometry.
 *
 * WHAT IT CENTERS ON (MIDDLE_TAGS_FIRST): each CELL has 4 tags in a row, centered under the opening. When the
 * camera sees BOTH middle tags (2nd and 3rd ID of the CELL), the turret is centered exactly between those two,
 * whether or not the outer tags are seen too. Only when a middle tag is missing does it fall back to a fit
 * through whatever tags it sees (MIN_TAGS or more).
 *
 * Only the up (scorable) CELL's 4 tags are used: Robot passes that CELL's first tag ID from FieldConstants
 * (red A = 34, red B = 30, blue A = 42, blue B = 38). Tag layout from Salvadrn's BIOBUZZ CellVision.
 *
 * MOVING: each frame is matched with where the robot and turret were when the picture was TAKEN (the
 * camera is ~30-60 ms behind), so it keeps correcting while the turret tracks and the robot drives.
 *
 * ODOMETRY JUMPS: one odd reading is thrown out, but RESEED_AFTER readings in a row that agree with each
 * other mean the odometry really moved (a bump), and the correction jumps straight to them.
 */
@Config         // FTC Dashboard
@Configurable   // Panels: every setting below is editable live
public class Vision {

    // ===== Camera and pipeline =====
    public static String DEVICE_NAME = "limelight";   // name in the robot configuration
    public static int PIPELINE = 0;                   // AprilTag pipeline slot in the Limelight web UI
    public static int POLL_RATE_HZ = 100;

    // ===== Camera mounting on the turret. PLACEHOLDERS: measure on the robot =====
    public static double CAMERA_FORWARD_IN = 0.0;      // in front of the turret's rotation axis, along the shooter direction
    public static double CAMERA_LEFT_IN = 0.0;         // left of the turret's rotation axis: 0, centered on the turret
    public static double CAMERA_YAW_OFFSET_DEG = 0;    // camera points this far left (+) of the shot direction: 0, points with the shooter
    public static double CAMERA_PITCH_DEG = 45.0;      // camera tilted up (+) from horizontal
    // true = flip the Limelight's tx / ty here (camera mounted upside down). If the Limelight's own orientation
    // setting is ALSO set to upside down they get flipped twice and every correction goes the wrong way.
    // CHECK: put a tag to the RIGHT of the camera's center: "Vision tag tx" must be POSITIVE. If it's
    // negative, change this.
    public static boolean CAMERA_UPSIDE_DOWN = true;

    // ===== What to center on =====
    public static boolean MIDDLE_TAGS_FIRST = true;    // both middle tags seen: center between them (see above)
    public static int MIN_TAGS = 2;                    // middle pair not seen: tags of the up CELL needed for the row fit

    // ===== Correction behaviour =====
    public static double MIDDLE_GAIN = 0.5;            // share of each reading applied when centering on the middle 2
    public static double ROW_GAIN = 0.3;               // share applied when using the row fit (less sure)
    public static double OUTLIER_DEG = 25.0;           // a single reading this far from the current correction is ignored...
    public static int RESEED_AFTER = 3;                // ...but this many in a row that agree with each other are used:
    public static double RESEED_AGREE_DEG = 4.0;       //    within this of each other = the odometry really moved
    public static double MAX_CORRECTION_DEG = 30.0;    // largest correction allowed (was 20)
    // The first few readings after a reset skip the outlier check (the correction starts at 0).
    public static int ACCEPT_FIRST_READINGS = 3;
    // Frames are matched to where the turret / robot were when taken, so these can be much higher than the
    // old 35 deg/s. Lower them if the correction wobbles while turning.
    public static double MAX_TURRET_SPEED_DEG_S = 180.0;
    public static double MAX_ROBOT_TURN_DEG_S = 120.0;
    public static double MAX_FRAME_AGE_MS = 100.0;
    public static boolean LATENCY_COMP = true;         // false = use the turret / pose from now, not from the picture

    /** Each tag's position along its CELL's row, inches from the row center (index = ID - first ID). */
    public static final double[] TAG_ROW_POSITION_IN = {-6.5, -2.75, 2.75, 6.5};
    public static final int TAGS_PER_CELL = 4;
    private static final double HISTORY_S = 0.5;

    private final Limelight3A limelight;
    private final ElapsedTime clock = new ElapsedTime();
    // The camera status line (pipeline / fps) is a network request to the Limelight that waits for the reply,
    // so it's only asked for in INIT (checkCamera, every STATUS_EVERY_MS). With the camera unplugged it stalls
    // for 0.1 s or more, so the match loop never asks: it shows the last answer from INIT.
    public static double STATUS_EVERY_MS = 1000.0;
    private final ElapsedTime statusTimer = new ElapsedTime();
    private String statusLine = null;   // null = not asked yet

    // {time s, x, y, heading rad, turret rad}: where the robot and turret were, to match old frames to
    private final ArrayDeque<double[]> history = new ArrayDeque<>();

    private double correctionRad = 0.0;
    private double lastFrameTimestamp = Double.NaN;
    private double lastHeading = Double.NaN, lastTime = 0;
    private double lastUsedS = -1e9;
    private double lastReadingDeg = Double.NaN;
    private double lastTagTxDeg = Double.NaN;   // tx of one up-CELL tag after the upside-down flip: + = tag right of center
    private double lastRejectedRad = Double.NaN;
    private int rejectStreak = 0;
    private int tagsSeen = 0, used = 0, rejected = 0, reseeds = 0;
    private int usedSinceReset = 0;
    private String idsSeen = "-";          // every tag ID in the last frame, for diagnosing
    private int expectedFirstId = -1;      // first tag ID of the up CELL, for telemetry
    private String aimMode = "-";          // what the last used frame centered on
    private String status = "no frames yet";

    /** The camera, or null (instead of crashing INIT) when it isn't in the robot configuration. */
    public static Vision create(HardwareMap hardwareMap) {
        return hardwareMap.tryGet(Limelight3A.class, DEVICE_NAME) == null ? null : new Vision(hardwareMap);
    }

    public Vision(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, DEVICE_NAME);
        limelight.setPollRateHz(POLL_RATE_HZ);   // before start()
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();
    }

    /**
     * Call once per loop after the pose update, before Shooter.update().
     * @param x, y, headingRad  robot pose (Pedro frame, inches / radians)
     * @param turretAngleRad    turret angle now (0 = zero stop)
     * @param turretVelRadS     turret speed now
     * @param targetX, targetY  the aim point Shooter is using
     * @param cellFirstTagId    first tag ID of the up CELL (FieldConstants.aimTagFirstId)
     */
    public void update(double x, double y, double headingRad, double turretAngleRad, double turretVelRadS,
                       double targetX, double targetY, int cellFirstTagId) {
        double now = clock.seconds();
        double turnRateDegS = Double.isNaN(lastHeading) ? 0.0
                : Math.toDegrees(wrap(headingRad - lastHeading)) / Math.max(1e-3, now - lastTime);
        lastHeading = headingRad;
        lastTime = now;
        history.addLast(new double[]{now, x, y, headingRad, turretAngleRad});
        while (history.size() > 2 && now - history.peekFirst()[0] > HISTORY_S) history.removeFirst();

        expectedFirstId = cellFirstTagId;
        LLResult result = limelight.getLatestResult();
        if (result == null) { status = "no result from the Limelight"; return; }
        if (result.getTimestamp() == lastFrameTimestamp) return;   // same frame as last loop
        lastFrameTimestamp = result.getTimestamp();

        // Use the tag list directly (not isValid()): we filter by tag ID ourselves below.
        List<LLResultTypes.FiducialResult> all = result.getFiducialResults();
        idsSeen = describeIds(all);
        if (all == null || all.isEmpty()) { status = "no AprilTags in this frame"; tagsSeen = 0; return; }

        double ageMs = Math.max(0, result.getStaleness()) + result.getCaptureLatency() + result.getTargetingLatency();
        if (ageMs > MAX_FRAME_AGE_MS) { status = "frame too old"; return; }
        if (Math.abs(Math.toDegrees(turretVelRadS)) > MAX_TURRET_SPEED_DEG_S) { status = "waiting: turret moving"; return; }
        if (Math.abs(turnRateDegS) > MAX_ROBOT_TURN_DEG_S) { status = "waiting: robot turning"; return; }

        // Only the up CELL's tags; note the middle pair.
        List<LLResultTypes.FiducialResult> tags = new ArrayList<>();
        LLResultTypes.FiducialResult middleA = null, middleB = null;
        for (LLResultTypes.FiducialResult f : all) {
            int id = f.getFiducialId();
            if (id >= cellFirstTagId && id < cellFirstTagId + TAGS_PER_CELL) {
                tags.add(f);
                if (id == cellFirstTagId + 1) middleA = f;
                if (id == cellFirstTagId + 2) middleB = f;
            }
        }
        tagsSeen = tags.size();
        if (!tags.isEmpty()) lastTagTxDeg = (CAMERA_UPSIDE_DOWN ? -1.0 : 1.0) * tags.get(0).getTargetXDegreesNoCrosshair();

        // Priority: both middle tags -> center between them. Otherwise the row fit through what's seen.
        List<LLResultTypes.FiducialResult> use;
        double gain;
        String mode;
        if (MIDDLE_TAGS_FIRST && middleA != null && middleB != null) {
            use = new ArrayList<>();
            use.add(middleA);
            use.add(middleB);
            gain = MIDDLE_GAIN;
            mode = tags.size() == TAGS_PER_CELL ? "all 4 seen: between the middle 2" : "between the middle 2";
        } else if (tags.size() >= Math.max(2, MIN_TAGS)) {
            use = tags;
            gain = ROW_GAIN;
            mode = "row fit, " + tags.size() + " tags (a middle tag missing)";
        } else {
            status = "up CELL: " + tags.size() + " tag(s) in view, need both middle tags or " + Math.max(2, MIN_TAGS);
            return;
        }

        // Where the robot and turret were when the picture was taken.
        double[] at = LATENCY_COMP ? sampleAt(now - ageMs / 1000.0) : new double[]{now, x, y, headingRad, turretAngleRad};
        double px = at[1], py = at[2], ph = at[3], pTurret = at[4];

        // Where the shooter pointed on the field, and where the camera sat.
        double shotHeading = ph + pTurret + ShooterCalculator.turretZeroOffsetRad();
        double pivotX = px + ShooterCalculator.TURRET_OFFSET_FORWARD_IN * Math.cos(ph) - ShooterCalculator.TURRET_OFFSET_LEFT_IN * Math.sin(ph);
        double pivotY = py + ShooterCalculator.TURRET_OFFSET_FORWARD_IN * Math.sin(ph) + ShooterCalculator.TURRET_OFFSET_LEFT_IN * Math.cos(ph);
        double camX = pivotX + CAMERA_FORWARD_IN * Math.cos(shotHeading) - CAMERA_LEFT_IN * Math.sin(shotHeading);
        double camY = pivotY + CAMERA_FORWARD_IN * Math.sin(shotHeading) + CAMERA_LEFT_IN * Math.cos(shotHeading);

        // Odometry's bearing to the goal vs the camera's measured bearing to the tag row center.
        double predicted = Math.atan2(targetY - camY, targetX - camX);
        double measured = shotHeading + Math.toRadians(CAMERA_YAW_OFFSET_DEG) + rowCenterLeftRad(use, cellFirstTagId);
        double reading = wrap(measured - predicted);
        lastReadingDeg = Math.toDegrees(reading);

        double max = Math.toRadians(MAX_CORRECTION_DEG);
        double diffDeg = Math.toDegrees(wrap(reading - correctionRad));
        if (usedSinceReset >= ACCEPT_FIRST_READINGS && Math.abs(diffDeg) > OUTLIER_DEG) {
            // Far from the current correction. Alone it's a bad frame; several that agree = the odometry moved.
            boolean agrees = !Double.isNaN(lastRejectedRad)
                    && Math.abs(Math.toDegrees(wrap(reading - lastRejectedRad))) <= RESEED_AGREE_DEG;
            rejectStreak = agrees ? rejectStreak + 1 : 1;
            lastRejectedRad = reading;
            if (rejectStreak >= RESEED_AFTER) {
                correctionRad = Math.max(-max, Math.min(max, reading));
                reseeds++;
                used++;
                rejectStreak = 0;
                usedSinceReset++;
                lastRejectedRad = Double.NaN;
                lastUsedS = now;
                aimMode = mode;
                status = String.format("RE-SEEDED: odometry moved %.1f deg, correction jumped to it", diffDeg);
                return;
            }
            rejected++;
            status = String.format("rejected: %.1f deg from current correction (%d in a row)", diffDeg, rejectStreak);
            return;
        }
        rejectStreak = 0;
        lastRejectedRad = Double.NaN;

        correctionRad += gain * wrap(reading - correctionRad);
        correctionRad = Math.max(-max, Math.min(max, correctionRad));
        used++;
        usedSinceReset++;
        lastUsedS = now;
        aimMode = mode;
        status = "tracking";
    }

    /** The robot / turret sample at time t, interpolated from the history (oldest / newest outside it). */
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
                before[4] + k * (after[4] - before[4]),   // turret angle is not wrapped: it has travel limits
        };
    }

    /** Add to the turret aim, radians (+ = turn left / CCW). */
    public double getCorrectionRad() { return correctionRad; }

    /** True once the camera has corrected the aim since the last reset (the correction is kept when tags drop out). */
    public boolean hasCorrection() { return usedSinceReset > 0; }

    /** True if a frame was used in the last second. */
    public boolean hasRecentFix() { return clock.seconds() - lastUsedS < 1.0; }

    /**
     * How many of a CELL's 4 tags the latest Limelight frame shows: 0 if there's no frame or it's older
     * than maxAgeMs. Ignores turret / robot motion (it only spots the CELL, it doesn't aim), and doesn't
     * need update() to run. Used by Flower_3Tip_sync_auto to see when the far CELL has tipped up.
     */
    public int cellTagsInView(int cellFirstTagId, double maxAgeMs) {
        LLResult result = limelight.getLatestResult();
        if (result == null) return 0;
        double ageMs = Math.max(0, result.getStaleness()) + result.getCaptureLatency() + result.getTargetingLatency();
        if (ageMs > maxAgeMs) return 0;
        List<LLResultTypes.FiducialResult> all = result.getFiducialResults();
        if (all == null) return 0;
        int n = 0;
        for (LLResultTypes.FiducialResult f : all) {
            int id = f.getFiducialId();
            if (id >= cellFirstTagId && id < cellFirstTagId + TAGS_PER_CELL) n++;
        }
        return n;
    }

    /** Forget the correction: call after the pose or heading is reset, or the target CELL changes. */
    public void reset() {
        correctionRad = 0.0;
        usedSinceReset = 0;
        rejectStreak = 0;
        lastRejectedRad = Double.NaN;
        lastReadingDeg = Double.NaN;
        aimMode = "-";
        status = "reset";
    }

    public void stop() { limelight.stop(); }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Vision", "%s | correction %+.1f deg | last reading %s | tags %d | used %d, rejected %d, re-seeded %d",
                status, Math.toDegrees(correctionRad),
                Double.isNaN(lastReadingDeg) ? "-" : String.format("%+.1f deg", lastReadingDeg),
                tagsSeen, used, rejected, reseeds);
        telemetry.addData("Vision aiming at", aimMode);
        telemetry.addData("Vision tag tx", Double.isNaN(lastTagTxDeg) ? "-"
                : String.format("%+.1f deg (+ = tag right of image center)", lastTagTxDeg));
        telemetry.addData("Vision tags", "seen %s | using %s", idsSeen,
                expectedFirstId < 0 ? "-" : expectedFirstId + "-" + (expectedFirstId + TAGS_PER_CELL - 1)
                        + " (middle " + (expectedFirstId + 1) + ", " + (expectedFirstId + 2) + ")");
        telemetry.addData("Vision camera", "%s | in INIT: %s",
                limelight.isConnected() ? "connected" : "NOT CONNECTED", statusLine == null ? "not asked" : statusLine);
    }

    /** INIT only: asks the camera for its pipeline / fps. Waits for the reply, so never call it during a match. */
    public void checkCamera() {
        if (statusLine == null || statusTimer.milliseconds() >= STATUS_EVERY_MS) {
            statusTimer.reset();
            try {
                LLStatus st = limelight.getStatus();
                statusLine = String.format("pipeline %d (%s), %.0f fps | code expects pipeline %d",
                        st.getPipelineIndex(), st.getPipelineType(), st.getFps(), PIPELINE);
            } catch (Exception e) {
                statusLine = "status unavailable: " + e.getMessage();
            }
        }
    }

    private static String describeIds(List<LLResultTypes.FiducialResult> tags) {
        if (tags == null || tags.isEmpty()) return "none";
        StringBuilder sb = new StringBuilder();
        for (LLResultTypes.FiducialResult f : tags) {
            if (sb.length() > 0) sb.append(",");
            sb.append(f.getFiducialId());
        }
        return sb.toString();
    }

    /**
     * Horizontal angle from the camera's center line to the center of the tag row, left-positive.
     * Fits tan(angle) = a + b * rowPosition through the tags given; a is the row center. With just the two
     * middle tags (at -2.75 and +2.75 in) that is exactly the point halfway between them. The camera pitch
     * is undone first.
     */
    private static double rowCenterLeftRad(List<LLResultTypes.FiducialResult> tags, int cellFirstTagId) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double flip = CAMERA_UPSIDE_DOWN ? -1.0 : 1.0;
        double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (LLResultTypes.FiducialResult f : tags) {
            double xn = Math.tan(Math.toRadians(flip * f.getTargetXDegreesNoCrosshair()));   // tx: + = right
            double yn = Math.tan(Math.toRadians(flip * f.getTargetYDegreesNoCrosshair()));   // ty: + = up
            double azRight = Math.atan2(xn, Math.cos(p) - yn * Math.sin(p));
            double v = Math.tan(-azRight);
            double pos = TAG_ROW_POSITION_IN[f.getFiducialId() - cellFirstTagId];
            n++; sx += pos; sy += v; sxx += pos * pos; sxy += pos * v;
        }
        double denom = n * sxx - sx * sx;
        double a = Math.abs(denom) < 1e-9 ? sy / n : (sy * sxx - sx * sxy) / denom;
        return Math.atan(a);
    }

    private static double wrap(double a) {
        return a - 2.0 * Math.PI * Math.floor((a + Math.PI) / (2.0 * Math.PI));
    }
}
