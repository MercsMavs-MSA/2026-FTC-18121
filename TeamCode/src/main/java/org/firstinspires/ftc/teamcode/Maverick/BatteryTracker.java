package org.firstinspires.ftc.teamcode.Maverick;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * TESTING: battery tracking. Number the batteries (write the number on each one). In INIT, D-pad left /
 * right picks the number of the battery in the robot (remembered between runs). Each run of an OpMode that
 * uses this (TeleOp, the autos, the tuner) appends one line to /sdcard/FIRST/battery_log.csv:
 *   date, battery, OpMode, seconds, voltage at START, lowest voltage, average voltage,
 *   seconds at or below SAG_VOLTS, number of dips to SAG_VOLTS
 * In INIT it shows that battery's last HISTORY_RUNS runs and flags it "RETIRE?" if it sagged to SAG_VOLTS
 * in at least RETIRE_SAG_RUNS of them. While running, "Battery V" and "Battery lowest V" are numbers, so the
 * Panels Graph widget plots the battery live (add them to a graph).
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
public class BatteryTracker {

    public static int BATTERY_COUNT = 10;          // batteries numbered 1..BATTERY_COUNT
    public static double READ_EVERY_MS = 50.0;     // battery read rate (when no reading is passed in)
    public static double SAG_VOLTS = 9.0;          // a dip to this counts as a sag (same as the brownout guard)
    public static double LOW_START_VOLTS = 12.6;   // started below this: probably not fully charged
    public static int HISTORY_RUNS = 5;            // runs looked at for the INIT summary
    public static int RETIRE_SAG_RUNS = 2;         // sagged in at least this many of them: "RETIRE?"

    private static final File LOG = new File(AppUtil.FIRST_FOLDER, "battery_log.csv");
    private static final File SELECTED = new File(AppUtil.FIRST_FOLDER, "battery_selected.txt");
    private static final String HEADER =
            "date,battery,opmode,seconds,start_v,lowest_v,average_v,seconds_at_or_below_sag,sag_dips";

    private static int selected = -1;   // -1 = not loaded yet

    private final String opModeName;
    private VoltageSensor battery = null;
    private final ElapsedTime readTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double volts = Double.NaN;
    private boolean running = false, saved = false;
    private double startVolts = Double.NaN, lowest = Double.NaN, sum = 0, sagSeconds = 0;
    private long samples = 0;
    private int sagDips = 0;
    private boolean sagging = false;
    private String history = "";
    private int historyFor = -1;

    public BatteryTracker(HardwareMap hardwareMap, String opModeName) {
        this.opModeName = opModeName;
        for (VoltageSensor v : hardwareMap.voltageSensor) {
            if (v.getVoltage() > 0) { battery = v; break; }
        }
        if (selected < 0) selected = loadSelected();
    }

    public static int selectedBattery() {
        return selected;
    }

    /** INIT: D-pad left / right picks the battery number. Call every INIT loop. */
    public void initLoop(Gamepad g) {
        int n = Math.max(1, BATTERY_COUNT);
        if (g.dpadRightWasPressed()) { selected = selected % n + 1; saveSelected(); }
        if (g.dpadLeftWasPressed()) { selected = (selected + n - 2) % n + 1; saveSelected(); }
        read(true);
    }

    /** START: the run's numbers start here. */
    public void start() {
        read(true);
        startVolts = volts;
        lowest = volts;
        sum = 0; samples = 0; sagSeconds = 0; sagDips = 0; sagging = false;
        runTimer.reset();
        loopTimer.reset();
        running = true;
        saved = false;
    }

    /** Every loop while running. voltsOrNaN: a reading taken elsewhere this loop (or NaN to read here). */
    public void update(double voltsOrNaN) {
        if (!Double.isNaN(voltsOrNaN) && voltsOrNaN > 3) volts = voltsOrNaN; else read(false);
        double dt = Math.min(0.2, loopTimer.seconds());
        loopTimer.reset();
        if (!running || Double.isNaN(volts)) return;
        if (Double.isNaN(lowest) || volts < lowest) lowest = volts;
        sum += volts;
        samples++;
        boolean low = volts <= SAG_VOLTS;
        if (low) sagSeconds += dt;
        if (low && !sagging) sagDips++;
        sagging = low;
    }

    /** End of the run: appends the line to the log (once). */
    public void stop() {
        if (!running || saved) return;
        saved = true;
        running = false;
        String line = String.format(Locale.US, "%s,%d,%s,%.1f,%.2f,%.2f,%.2f,%.2f,%d",
                new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.US).format(new Date()), selected, opModeName,
                runTimer.seconds(), startVolts, lowest, samples > 0 ? sum / samples : Double.NaN, sagSeconds, sagDips);
        boolean newFile = !LOG.exists();
        try (FileWriter w = new FileWriter(LOG, true)) {
            if (newFile) w.write(HEADER + "\n");
            w.write(line + "\n");
        } catch (IOException e) {
            RobotLog.ww("BatteryTracker", e, "could not write %s", LOG);
        }
        historyFor = -1;   // re-read next time
    }

    public double getVolts() { return volts; }

    private void read(boolean now) {
        if (battery == null) return;
        if (now || readTimer.milliseconds() >= READ_EVERY_MS || Double.isNaN(volts)) {
            double v = battery.getVoltage();
            if (v > 3) volts = v;
            readTimer.reset();
        }
    }

    /** INIT telemetry: battery number, voltage now and this battery's recent history. */
    public void addInitTelemetry(Telemetry telemetry) {
        telemetry.addData("Battery", "#%d   (D-pad left / right to change)   %.2f V now%s", selected,
                Double.isNaN(volts) ? 0.0 : volts,
                !Double.isNaN(volts) && volts < LOW_START_VOLTS ? "  LOW: charge it?" : "");
        if (historyFor != selected) { history = summary(selected); historyFor = selected; }
        telemetry.addData("Battery #" + selected + " history", history);
    }

    /** Running telemetry. "Battery V" / "Battery lowest V" are numbers: graph them in Panels. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Battery V", Double.isNaN(volts) ? 0.0 : volts);
        telemetry.addData("Battery lowest V", Double.isNaN(lowest) ? 0.0 : lowest);
        telemetry.addData("Battery", "#%d | start %.2f V | dips to %.1f V: %d (%.1f s)",
                selected, startVolts, SAG_VOLTS, sagDips, sagSeconds);
    }

    /** "last 5 runs: start 12.9 / lowest 9.4 avg, sagged 1 of 5" from the log. */
    private static String summary(int id) {
        List<String[]> rows = new ArrayList<>();
        if (LOG.exists()) {
            try (BufferedReader r = new BufferedReader(new FileReader(LOG))) {
                String line;
                while ((line = r.readLine()) != null) {
                    String[] f = line.split(",");
                    if (f.length >= 9 && f[1].trim().equals(Integer.toString(id))) rows.add(f);
                }
            } catch (IOException e) {
                return "could not read the log";
            }
        }
        if (rows.isEmpty()) return "no runs logged yet";
        int n = Math.min(Math.max(1, HISTORY_RUNS), rows.size());
        double startSum = 0, lowSum = 0, worst = Double.MAX_VALUE;
        int sagged = 0;
        for (int i = rows.size() - n; i < rows.size(); i++) {
            String[] f = rows.get(i);
            try {
                double st = Double.parseDouble(f[4]), lo = Double.parseDouble(f[5]);
                startSum += st;
                lowSum += lo;
                worst = Math.min(worst, lo);
                if (lo <= SAG_VOLTS) sagged++;
            } catch (NumberFormatException ignored) { }
        }
        return String.format(Locale.US, "last %d runs: start %.2f V avg, lowest %.2f V avg (worst %.2f), sagged to %.1f V in %d%s",
                n, startSum / n, lowSum / n, worst, SAG_VOLTS, sagged, sagged >= RETIRE_SAG_RUNS ? "  -> RETIRE?" : "");
    }

    private static int loadSelected() {
        try (BufferedReader r = new BufferedReader(new FileReader(SELECTED))) {
            return Math.max(1, Integer.parseInt(r.readLine().trim()));
        } catch (Exception e) {
            return 1;
        }
    }

    private static void saveSelected() {
        try (FileWriter w = new FileWriter(SELECTED, false)) {
            w.write(Integer.toString(selected));
        } catch (IOException e) {
            RobotLog.ww("BatteryTracker", e, "could not write %s", SELECTED);
        }
    }
}
