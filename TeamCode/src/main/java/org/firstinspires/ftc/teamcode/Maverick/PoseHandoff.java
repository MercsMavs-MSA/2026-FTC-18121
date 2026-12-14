package org.firstinspires.ftc.teamcode.Maverick;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.Properties;

/**
 * Auto -> TeleOp handoff of the robot pose, the turret angle and the alliance.
 *
 * The auto calls save(...) EVERY loop, so the handoff is always the latest pose, even if the auto is
 * stopped early, throws, or gets force-stopped. Every save goes into a static (instant) AND, at most every
 * FILE_WRITE_MS, into a small file on the Control Hub (/sdcard/FIRST/maverick_pose_handoff.properties).
 * The file survives the Robot Controller app restarting (a crash, "Restart Robot", a force-stopped OpMode),
 * which wipes every static.
 *
 * What is saved is the LIVE odometry (Pedro's pose from the pods, every loop), never a planned path end.
 *
 * TeleOp calls load() in INIT and uses the pose if it is fresh:
 *   - saved by an AUTO at most MAX_AGE_S ago, or
 *   - saved by a TELEOP at most TELEOP_RESUME_S ago (TeleOp was restarted mid-match: carry on from it).
 * TeleOp does not reset the Pinpoint then: it keeps counting from the auto. If the Pinpoint's live pose is
 * within MATCH_IN / MATCH_DEG of the saved one it is used as is; if not (the Pinpoint lost power or was
 * reset), the saved pose is written into it instead. TeleOp saves its own pose every loop too, so after a
 * practice TeleOp run the next run starts from the test pose once TELEOP_RESUME_S has passed.
 * The driver can override the choice in INIT (Robot.java).
 */
@Configurable
public final class PoseHandoff {

    private PoseHandoff() {}

    /** A handoff older than this (seconds since the auto's last save) is not used automatically. */
    public static double MAX_AGE_S = 300.0;
    /** The file is rewritten at most this often while the auto runs (the static is updated every loop). */
    public static long FILE_WRITE_MS = 250;
    /** A pose saved by TeleOp is used by the next TeleOp only this soon after (a mid-match restart). */
    public static double TELEOP_RESUME_S = 60.0;
    /** The Pinpoint's live pose must be this close to the saved one to be trusted as still counting. */
    public static double MATCH_IN = 6.0;
    public static double MATCH_DEG = 15.0;

    /** Who saved the pose. */
    public enum Source { AUTO, TELEOP }

    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "maverick_pose_handoff.properties");
    private static final File TMP = new File(AppUtil.FIRST_FOLDER, "maverick_pose_handoff.properties.tmp");

    /** One saved handoff. */
    public static final class Record {
        public final double xIn, yIn, headingRad, turretRad;
        public final FieldConstants.Alliance alliance;
        public final long savedAtMs;   // wall clock (System.currentTimeMillis) of the last save
        public final Source source;    // the auto or a TeleOp

        Record(double xIn, double yIn, double headingRad, double turretRad,
               FieldConstants.Alliance alliance, long savedAtMs, Source source) {
            this.xIn = xIn; this.yIn = yIn; this.headingRad = headingRad; this.turretRad = turretRad;
            this.alliance = alliance; this.savedAtMs = savedAtMs; this.source = source;
        }

        private double maxAgeS() { return source == Source.AUTO ? MAX_AGE_S : TELEOP_RESUME_S; }

        /** Seconds since the auto's last save (negative if the clock jumped back, e.g. after a reboot). */
        public double ageS() { return (System.currentTimeMillis() - savedAtMs) / 1000.0; }

        /** Saved recently enough to start TeleOp from it (see the class comment). */
        public boolean isFresh() {
            double age = ageS();
            return age >= 0 && age <= maxAgeS();
        }

        /** True if the live pose (x, y in, heading rad) is close enough to this one: the Pinpoint kept counting. */
        public boolean matches(double x, double y, double headingRad) {
            double d = Math.hypot(x - xIn, y - yIn);
            double a = Math.abs(Math.toDegrees(Math.atan2(Math.sin(headingRad - this.headingRad),
                    Math.cos(headingRad - this.headingRad))));
            return d <= MATCH_IN && a <= MATCH_DEG;
        }

        /** Why it isn't used automatically ("" when it's fresh), for telemetry. */
        public String staleReason() {
            double age = ageS();
            if (age < 0) return "saved before the clock reset (robot rebooted?)";
            if (age > maxAgeS()) return String.format("%s pose %.0f s old (limit %.0f s)", source, age, maxAgeS());
            return "";
        }
    }

    private static Record latest = null;   // in memory: lost when the app restarts, then the file is used
    private static long lastFileWriteMs = 0;

    // ===================== AUTO side =====================

    /** Call every auto loop. Cheap: the file is only rewritten every FILE_WRITE_MS. */
    public static void save(double xIn, double yIn, double headingRad, double turretRad,
                            FieldConstants.Alliance alliance) {
        long now = System.currentTimeMillis();
        latest = new Record(xIn, yIn, headingRad, turretRad, alliance, now, Source.AUTO);
        if (now - lastFileWriteMs >= FILE_WRITE_MS) {
            lastFileWriteMs = now;
            write(latest);
        }
    }

    /** save(...) and write the file right now: at auto START and after the auto's loop ends. */
    public static void saveNow(double xIn, double yIn, double headingRad, double turretRad,
                               FieldConstants.Alliance alliance) {
        latest = new Record(xIn, yIn, headingRad, turretRad, alliance, System.currentTimeMillis(), Source.AUTO);
        lastFileWriteMs = latest.savedAtMs;
        write(latest);
    }

    /**
     * TeleOp: call every loop (and with now = true in stop()). If TeleOp is restarted mid-match it carries
     * on from here; a later practice run (after TELEOP_RESUME_S) starts from the test pose.
     */
    public static void saveTeleop(double xIn, double yIn, double headingRad, double turretRad,
                                  FieldConstants.Alliance alliance, boolean now) {
        long t = System.currentTimeMillis();
        latest = new Record(xIn, yIn, headingRad, turretRad, alliance, t, Source.TELEOP);
        if (now || t - lastFileWriteMs >= FILE_WRITE_MS) {
            lastFileWriteMs = t;
            write(latest);
        }
    }

    // ===================== TELEOP side =====================

    /** The last handoff (memory first, else the file), or null if nothing was ever saved. */
    public static Record load() {
        if (latest != null) return latest;
        latest = read();
        return latest;
    }

    // ===================== file =====================

    private static void write(Record r) {
        Properties p = new Properties();
        p.setProperty("x", Double.toString(r.xIn));
        p.setProperty("y", Double.toString(r.yIn));
        p.setProperty("heading", Double.toString(r.headingRad));
        p.setProperty("turret", Double.toString(r.turretRad));
        p.setProperty("alliance", r.alliance.name());
        p.setProperty("savedAtMs", Long.toString(r.savedAtMs));
        p.setProperty("source", r.source.name());
        // write a temp file, then rename over the real one, so a crash mid-write can't leave a broken file
        try (OutputStream out = new FileOutputStream(TMP)) {
            p.store(out, "Maverick auto -> TeleOp pose handoff");
        } catch (IOException e) {
            RobotLog.ww("PoseHandoff", e, "could not write %s", TMP);
            return;
        }
        if (!TMP.renameTo(FILE)) RobotLog.ww("PoseHandoff", "could not rename %s to %s", TMP, FILE);
    }

    private static Record read() {
        if (!FILE.exists()) return null;
        Properties p = new Properties();
        try (InputStream in = new FileInputStream(FILE)) {
            p.load(in);
            return new Record(
                    Double.parseDouble(p.getProperty("x")),
                    Double.parseDouble(p.getProperty("y")),
                    Double.parseDouble(p.getProperty("heading")),
                    Double.parseDouble(p.getProperty("turret", "0")),
                    FieldConstants.Alliance.valueOf(p.getProperty("alliance", "RED")),
                    Long.parseLong(p.getProperty("savedAtMs")),
                    Source.valueOf(p.getProperty("source", "AUTO")));
        } catch (IOException | RuntimeException e) {   // missing key / bad number: treat as no handoff
            RobotLog.ww("PoseHandoff", e, "could not read %s", FILE);
            return null;
        }
    }
}
