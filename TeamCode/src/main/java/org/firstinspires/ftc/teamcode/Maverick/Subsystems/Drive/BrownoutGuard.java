package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * TESTING: brownout guard (TeleOp). When the battery sags to BROWNOUT_VOLTS under load, the DRIVE is turned
 * down at once to MIN_DRIVE_SCALE, so the flywheel keeps its speed and the hubs don't brown out and reset.
 * Once the battery is back above RECOVER_VOLTS the drive power climbs back to full over RECOVER_TIME_S
 * (snapping straight back would just pull the voltage down again). The flywheel, intake and transfer are
 * never turned down. Applies to the sticks (Drive.teleopDrive) and to Pedro (auto-drive, hold) through
 * pedro/ScaledMecanum.
 *
 * Only TeleOp calls update(). driveScale() goes back to 1.0 by itself if update() hasn't run for
 * STALE_MS, so an auto (which never updates it) always drives at full power.
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
public class BrownoutGuard {

    public static boolean ENABLED = true;
    public static double BROWNOUT_VOLTS = 9.0;     // at or below this: turn the drive down
    public static double RECOVER_VOLTS = 9.4;      // above this: let the drive climb back up
    public static double MIN_DRIVE_SCALE = 0.6;    // drive power while guarding (1.0 = full)
    public static double RECOVER_TIME_S = 0.5;     // MIN_DRIVE_SCALE -> full over this long
    public static double READ_EVERY_MS = 40.0;     // battery read rate (each read costs a little loop time)
    public static long STALE_MS = 500;             // not updated for this long: full power

    private static volatile double scale = 1.0;
    private static volatile long lastUpdateMs = 0;

    private VoltageSensor battery = null;
    private final ElapsedTime readTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double volts = Double.NaN;
    private double lowestVolts = Double.NaN;
    private int trips = 0;
    private boolean guarding = false;

    public BrownoutGuard(HardwareMap hardwareMap) {
        for (VoltageSensor v : hardwareMap.voltageSensor) {   // the first one that reads a real voltage
            if (v.getVoltage() > 0) { battery = v; break; }
        }
        scale = 1.0;
    }

    /** Call every TeleOp loop. */
    public void update() {
        double dt = Math.min(0.1, loopTimer.seconds());
        loopTimer.reset();
        lastUpdateMs = System.currentTimeMillis();

        if (!ENABLED || battery == null) {
            scale = 1.0;
            guarding = false;
            return;
        }
        if (readTimer.milliseconds() >= READ_EVERY_MS || Double.isNaN(volts)) {
            double v = battery.getVoltage();
            if (v > 3) {   // a 0 / junk reading is not a brownout
                volts = v;
                if (Double.isNaN(lowestVolts) || v < lowestVolts) lowestVolts = v;
            }
            readTimer.reset();
        }
        if (Double.isNaN(volts)) return;

        double min = Math.max(0.0, Math.min(1.0, MIN_DRIVE_SCALE));
        if (volts <= BROWNOUT_VOLTS) {
            if (!guarding) trips++;
            guarding = true;
            scale = Math.min(scale, min);                       // drop at once
        } else if (volts >= RECOVER_VOLTS && scale < 1.0) {
            double rate = (1.0 - min) / Math.max(0.05, RECOVER_TIME_S);
            scale = Math.min(1.0, scale + rate * dt);           // climb back slowly
            if (scale >= 1.0) guarding = false;
        }
        // between the two thresholds: hold where it is
    }

    /** The last battery reading (volts), NaN before the first. */
    public double getVolts() { return volts; }

    /** Drive power multiplier, 0..1. 1.0 when the guard is off, not guarding, or not being updated (autos). */
    public static double driveScale() {
        if (System.currentTimeMillis() - lastUpdateMs > STALE_MS) return 1.0;
        return scale;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (!ENABLED) { telemetry.addData("Brownout guard", "OFF (BrownoutGuard.ENABLED)"); return; }
        if (battery == null) { telemetry.addData("Brownout guard", "no battery sensor found"); return; }
        telemetry.addData("Brownout guard", "%s | battery %.2f V (lowest %.2f) | guard at %.1f V | tripped %d x",
                scale < 0.999 ? String.format("DRIVE %.0f%%", scale * 100) : "ok",
                volts, lowestVolts, BROWNOUT_VOLTS, trips);
    }
}
