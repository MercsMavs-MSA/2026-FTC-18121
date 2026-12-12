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
 * TeleOp calls load() in INIT and uses the pose if it is fresh: saved by an auto at most MAX_AGE_S ago and
 * not used by a TeleOp yet. TeleOp calls markUsed() at START, so the NEXT TeleOp run (practice) starts
 * from the test pose instead. The driver can override the choice in INIT (Robot.java).
 */
@Configurable
public final class PoseHandoff {

    private PoseHandoff() {}

    /** A handoff older than this (seconds since the auto's last save) is not used automatically. */
    public static double MAX_AGE_S = 300.0;
    /** The file is rewritten at most this often while the auto runs (the static is updated every loop). */
    public static long FILE_WRITE_MS = 250;

    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "maverick_pose_handoff.properties");
    private static final File TMP = new File(AppUtil.FIRST_FOLDER, "maverick_pose_handoff.properties.tmp");

    /** One saved handoff. */
    public static final class Record {
        public final double xIn, yIn, headingRad, turretRad;
        public final FieldConstants.Alliance alliance;
        public final long savedAtMs;   // wall clock (System.currentTimeMillis) of the auto's last save
        public final boolean used;     // a TeleOp has already started from it

        Record(double xIn, double yIn, double headingRad, double turretRad,
               FieldConstants.Alliance alliance, long savedAtMs, boolean used) {
            this.xIn = xIn; this.yIn = yIn; this.headingRad = headingRad; this.turretRad = turretRad;
            this.alliance = alliance; this.savedAtMs = savedAtMs; this.used = used;
        }

        Record asUsed() { return new Record(xIn, yIn, headingRad, turretRad, alliance, savedAtMs, true); }

        /** Seconds since the auto's last save (negative if the clock jumped back, e.g. after a reboot). */
        public double ageS() { return (System.currentTimeMillis() - savedAtMs) / 1000.0; }

        /** Saved by an auto recently and not used by a TeleOp yet. */
        public boolean isFresh() {
            double age = ageS();
            return !used && age >= 0 && age <= MAX_AGE_S;
        }

        /** Why it isn't used automatically ("" when it's fresh), for telemetry. */
        public String staleReason() {
            if (used) return "already used by a TeleOp run";
            double age = ageS();
            if (age < 0) return "saved before the clock reset (robot rebooted?)";
            if (age > MAX_AGE_S) return String.format("%.0f s old (limit %.0f s)", age, MAX_AGE_S);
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
        latest = new Record(xIn, yIn, headingRad, turretRad, alliance, now, false);
        if (now - lastFileWriteMs >= FILE_WRITE_MS) {
            lastFileWriteMs = now;
            write(latest);
        }
    }

    /** save(...) and write the file right now: at auto START and after the auto's loop ends. */
    public static void saveNow(double xIn, double yIn, double headingRad, double turretRad,
                               FieldConstants.Alliance alliance) {
        latest = new Record(xIn, yIn, headingRad, turretRad, alliance, System.currentTimeMillis(), false);
        lastFileWriteMs = latest.savedAtMs;
        write(latest);
    }

    // ===================== TELEOP side =====================

    /** The last handoff (memory first, else the file), or null if no auto ever saved one. */
    public static Record load() {
        if (latest != null) return latest;
        latest = read();
        return latest;
    }

    /** TeleOp START: this handoff is used up; the next TeleOp run won't take it automatically. */
    public static void markUsed() {
        Record r = load();
        if (r == null || r.used) return;
        latest = r.asUsed();
        write(latest);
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
        p.setProperty("used", Boolean.toString(r.used));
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
                    Boolean.parseBoolean(p.getProperty("used", "true")));
        } catch (IOException | RuntimeException e) {   // missing key / bad number: treat as no handoff
            RobotLog.ww("PoseHandoff", e, "could not read %s", FILE);
            return null;
        }
    }
}
