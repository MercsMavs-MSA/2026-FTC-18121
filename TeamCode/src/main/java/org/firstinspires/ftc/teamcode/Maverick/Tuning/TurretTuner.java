package org.firstinspires.ftc.teamcode.Maverick.Tuning;

import com.bylazar.configurables.annotations.Configurable;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.ShooterCalculator;
import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter.Turret;

import java.util.ArrayList;
import java.util.List;

/**
 * AUTOMATIC turret tuner. Press START and it tunes kS, kV, kP and kD by itself (about 2 minutes), then
 * drives the turret back HOME and shows the numbers to copy into Turret.java.
 *
 * START POSITION: the same as auto and TeleOp. Put the turret at HOME (turret 0 = shooter pointing
 * straight back, against its limit) before INIT; it is zeroed there at START, exactly like
 * Flower_2Tip_auto and TeleOp's test start. It ends back at HOME, so you can run auto right after.
 *
 * WHAT IT DOES
 *   1. kS  : creeps the power up from 0 until the turret starts moving (once each direction).
 *   2. kV  : runs open loop at 2 powers, both directions, and measures the steady speed. kV is the slope
 *            (extra power per rad/s). Stops itself KV_LIMIT_MARGIN_DEG before the limits.
 *   3. kP / kD : step tests (big STEP_A <-> STEP_B swings and small SMALL_STEP_DEG nudges). Tries a bit
 *            more and a bit less of each, keeps whatever settles fastest without overshooting, repeats
 *            with smaller changes until nothing helps.
 *   4. kV again: sweeps the target at TRACK_DEG_S like driving past the goal and corrects kV until the
 *            turret neither lags nor runs ahead.
 *   5. Final check step, then back HOME.
 * The new gains are already live in Turret for this run; they are lost when the OpMode stops, so COPY
 * the numbers on the screen into Turret.java.
 *
 * Robot on the ground, nothing near the turret. Circle (B) = abort: motor off, then it goes home.
 * The graph in FTC Dashboard (target deg vs turret deg) shows every step. Not run on a robot yet.
 */
@Config
@TeleOp(name = "Turret Tuner (auto)", group = "Tuning")
@Configurable   // Panels: settings editable live
public class TurretTuner extends LinearOpMode {

    public static String MOTOR_NAME = "turretMotor";   // must match Turret
    public static double HOME_DEG = 0.0;                // where auto / TeleOp zero the turret
    public static double STEP_A_DEG = 90.0;             // step tests swing around straight forward (180)
    public static double STEP_B_DEG = 270.0;
    public static double SMALL_STEP_DEG = 30.0;         // small aim corrections matter most in a match
    public static double TRACK_DEG_S = 90.0;
    public static double SETTLE_DEG = 1.0;              // settled = within this of the target...
    public static double SETTLE_MS = 200.0;             // ...for this long
    public static double STEP_TIMEOUT_MS = 2500.0;
    public static double OVERSHOOT_COST_MS = 150.0;     // 1 deg of overshoot counts as this many ms slower
    public static double KS_RAMP_PER_S = 0.08;
    public static double KS_MOVE_DEG_S = 5.0;
    // kV runs: low powers and a wide margin, so the turret can always stop before a wire limit. At the end of
    // a run the turret is actively held (closed loop brakes it), not just cut to 0 power.
    public static double KV_POWER_LOW = 0.15;
    public static double KV_POWER_HIGH = 0.25;
    public static double KV_LIMIT_MARGIN_DEG = 100.0;
    public static int MAX_SEARCH_ROUNDS = 8;
    public static double MIN_KP = 0.2, MAX_KP = 8.0, MAX_KD = 0.5;

    /** Circle pressed or OpMode stopped. */
    private static class Abort extends RuntimeException {}

    private Turret turret;
    private DcMotorEx motor;
    private List<LynxModule> hubs;
    private boolean abortAllowed = true;
    private String phase = "waiting for START";
    private String detail = "";
    private final List<String> results = new ArrayList<>();
    private final double startKs = Turret.kS, startKv = Turret.kV, startKp = Turret.kP, startKd = Turret.kD;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        turret = new Turret(hardwareMap);
        motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);

        telemetry.addLine("AUTOMATIC TURRET TUNER");
        telemetry.addLine("Turret at HOME (same start as auto / TeleOp: shooter pointing back).");
        telemetry.addLine("Press START: it runs by itself (~2 min). Circle (B) = abort.");
        telemetry.addLine("Keep hands and wires clear of the turret.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        turret.zeroAt(Math.toRadians(HOME_DEG));   // same as Flower_2Tip_auto / TeleOp test start

        boolean aborted = false;
        try {
            runTuning();
        } catch (Abort a) {
            aborted = true;
            motor.setPower(0);
        }

        // back HOME (also after an abort, unless the OpMode was stopped)
        abortAllowed = false;
        if (opModeIsActive()) {
            phase = aborted ? "ABORTED: going home" : "going home";
            try { moveTo(HOME_DEG, 4000); } catch (Abort ignored) { }
        }
        turret.stop();
        phase = aborted ? "ABORTED (turret home). Gains in use now:" : "DONE (turret home). Copy into Turret.java:";
        detail = "";
        while (opModeIsActive()) {
            for (LynxModule hub : hubs) hub.clearBulkCache();
            turret.update();
            showTelemetry();
        }
        turret.stop();
    }

    // ===================================================================================================
    private void runTuning() {
        // ---- 1 + 2: kS and kV, open loop ----
        phase = "1/5 kS forward";
        double ksFwd = measureKs(+1);
        phase = "2/5 kV: power " + KV_POWER_LOW + " forward";
        double vLowF = measureSpeed(+1, KV_POWER_LOW);
        phase = "1/5 kS backward";
        double ksBack = measureKs(-1);
        phase = "2/5 kV: power " + KV_POWER_LOW + " backward";
        double vLowB = measureSpeed(-1, KV_POWER_LOW);
        phase = "2/5 kV: power " + KV_POWER_HIGH + " forward";
        double vHighF = measureSpeed(+1, KV_POWER_HIGH);
        phase = "2/5 kV: power " + KV_POWER_HIGH + " backward";
        double vHighB = measureSpeed(-1, KV_POWER_HIGH);

        double ks = avg(ksFwd, ksBack);
        if (!Double.isNaN(ks) && ks >= 0 && ks <= 0.3) Turret.kS = ks;
        else results.add("kS test failed (turret didn't move by power 0.5?): kept " + fmt3(Turret.kS));
        results.add(String.format("kS: forward %s, backward %s -> %.3f", fmt3(ksFwd), fmt3(ksBack), Turret.kS));

        double vLow = avg(vLowF, vLowB), vHigh = avg(vHighF, vHighB);
        double kv = Double.NaN;
        if (!Double.isNaN(vLow) && !Double.isNaN(vHigh) && vHigh > vLow + 0.5) {
            kv = (KV_POWER_HIGH - KV_POWER_LOW) / (vHigh - vLow);        // slope: extra power per rad/s
        } else if (!Double.isNaN(vHigh) && vHigh > 0.5) {
            kv = (KV_POWER_HIGH - Turret.kS) / vHigh;
        }
        if (!Double.isNaN(kv) && kv >= 0.005 && kv <= 0.1) Turret.kV = kv;
        else results.add("kV test failed: kept " + String.format("%.4f", Turret.kV));
        results.add(String.format("kV: %.0f deg/s at %.2f, %.0f deg/s at %.2f -> %.4f",
                Math.toDegrees(nz(vLow)), KV_POWER_LOW, Math.toDegrees(nz(vHigh)), KV_POWER_HIGH, Turret.kV));

        // ---- 3: kP / kD search ----
        phase = "3/5 kP/kD: first try";
        double best = evalGains();
        double factor = 1.4;
        for (int round = 1; round <= MAX_SEARCH_ROUNDS; round++) {
            boolean improved = false;
            double[][] tries = {
                    {Turret.kP * factor, Turret.kD}, {Turret.kP / factor, Turret.kD},
                    {Turret.kP, Turret.kD * factor}, {Turret.kP, Turret.kD / factor}};
            double bestP = Turret.kP, bestD = Turret.kD;
            for (double[] t : tries) {
                double p = Range.clip(t[0], MIN_KP, MAX_KP);
                double d = Range.clip(Math.max(t[1], 0.005), 0.0, MAX_KD);
                if (p == bestP && d == bestD) continue;
                double keepP = Turret.kP, keepD = Turret.kD;
                Turret.kP = p;
                Turret.kD = d;
                phase = String.format("3/5 kP/kD round %d: trying kP %.2f kD %.3f (best score %.0f)", round, p, d, best);
                double cost = evalGains();
                Turret.kP = keepP;
                Turret.kD = keepD;
                if (cost < best * 0.97) { best = cost; bestP = p; bestD = d; improved = true; }
            }
            Turret.kP = bestP;
            Turret.kD = bestD;
            if (!improved) {
                if (factor <= 1.1) break;
                factor = 1.0 + (factor - 1.0) / 2.0;   // 1.4 -> 1.2 -> 1.1: finer changes
            }
        }
        results.add(String.format("kP %.2f, kD %.3f (score %.0f, lower = better)", Turret.kP, Turret.kD, best));

        // ---- 4: kV from tracking ----
        double lag = Double.NaN;
        for (int i = 1; i <= 3; i++) {
            phase = "4/5 tracking sweep " + i + "/3";
            lag = trackLagDeg();
            if (Double.isNaN(lag) || Math.abs(lag) < 0.5) break;
            // steady lag e means kP*e is making up the missing feedforward: kV += kP*e/rate
            double newKv = Turret.kV + Turret.kP * Math.toRadians(lag) / Math.toRadians(TRACK_DEG_S);
            Turret.kV = Range.clip(newKv, 0.005, 0.1);
        }
        results.add(String.format("tracking at %.0f deg/s: lag %+.2f deg -> kV %.4f", TRACK_DEG_S, nz(lag), Turret.kV));

        // ---- 5: final check ----
        phase = "5/5 final check";
        moveTo(STEP_A_DEG, 4000);
        StepResult big = step(STEP_B_DEG);
        StepResult small = step(STEP_B_DEG - SMALL_STEP_DEG);
        results.add("big step: " + big);
        results.add("small step: " + small);
    }

    // ===================================================================================================
    // one loop: read sensors, run the turret, check abort, telemetry
    private void tick() {
        if (!opModeIsActive()) throw new Abort();
        if (abortAllowed && gamepad1.b) throw new Abort();
        for (LynxModule hub : hubs) hub.clearBulkCache();
        turret.update();
        showTelemetry();
    }

    private double angleDeg() { return Math.toDegrees(turret.getAngleRad()); }

    private void pause(double ms) {
        ElapsedTime t = new ElapsedTime();
        while (t.milliseconds() < ms) tick();
    }

    /** Closed loop to an angle, until settled (or timeout). */
    private void moveTo(double deg, double timeoutMs) {
        turret.setTargetAngle(Math.toRadians(deg));
        ElapsedTime t = new ElapsedTime();
        ElapsedTime band = new ElapsedTime();
        boolean in = false;
        while (t.milliseconds() < timeoutMs) {
            tick();
            boolean now = Math.abs(angleDeg() - deg) <= 2.0;
            if (now && !in) band.reset();
            in = now;
            if (in && band.milliseconds() > 200) break;
        }
    }

    /** Open loop, power creeping up from 0 until the turret moves. NaN = never moved. */
    private double measureKs(int dir) {
        turret.stop();
        pause(300);   // standing still first
        double p = 0;
        ElapsedTime t = new ElapsedTime();
        double last = 0;
        try {
            while (true) {
                tick();
                double now = t.seconds();
                p += KS_RAMP_PER_S * (now - last);
                last = now;
                detail = String.format("power %.3f, speed %.1f deg/s", p, Math.toDegrees(turret.getVelocityRadPerSec()));
                if (Math.abs(Math.toDegrees(turret.getVelocityRadPerSec())) > KS_MOVE_DEG_S) break;
                if (p > 0.5 || nearLimit(dir)) { p = Double.NaN; break; }
                motor.setPower(dir * p);
            }
        } finally {
            brakeHere();
        }
        pause(300);
        return p;
    }

    /** Open loop at a fixed power toward one end, average steady speed (rad/s). Starts from the other end. */
    private double measureSpeed(int dir, double power) {
        double from = dir > 0 ? ShooterCalculator.TURRET_MIN_DEG + KV_LIMIT_MARGIN_DEG - 10
                              : ShooterCalculator.TURRET_MAX_DEG - KV_LIMIT_MARGIN_DEG + 10;
        moveTo(from, 4000);
        turret.stop();
        double sum = 0;
        int n = 0;
        ElapsedTime t = new ElapsedTime();
        try {
            while (!nearLimit(dir) && t.milliseconds() < 3000) {
                tick();
                motor.setPower(dir * power);
                if (t.milliseconds() > 100) {   // skip the speeding-up part
                    sum += Math.abs(turret.getVelocityRadPerSec());
                    n++;
                }
                detail = String.format("speed %.0f deg/s", Math.toDegrees(turret.getVelocityRadPerSec()));
            }
        } finally {
            brakeHere();
        }
        pause(400);   // closed loop holds it while it stops
        return n > 0 ? sum / n : Double.NaN;
    }

    /** End an open-loop run: power off, then the turret's own closed loop holds the angle it's at (its kD
     *  term brakes the motion), instead of coasting on 0 power. */
    private void brakeHere() {
        motor.setPower(0);
        turret.setTargetAngle(turret.getAngleRad());
    }

    private boolean nearLimit(int dir) {
        return dir > 0 ? angleDeg() >= ShooterCalculator.TURRET_MAX_DEG - KV_LIMIT_MARGIN_DEG
                       : angleDeg() <= ShooterCalculator.TURRET_MIN_DEG + KV_LIMIT_MARGIN_DEG;
    }

    private static class StepResult {
        double overshootDeg, reachMs, settleMs;
        boolean settled;
        double cost() {
            return (settled ? settleMs : STEP_TIMEOUT_MS + 1000) + OVERSHOOT_COST_MS * overshootDeg;
        }
        @Override public String toString() {
            return String.format("overshoot %.1f deg, reached %s, settled %s", overshootDeg,
                    Double.isNaN(reachMs) ? "-" : String.format("%.0f ms", reachMs),
                    settled ? String.format("%.0f ms", settleMs) : "NO");
        }
    }

    /** Closed-loop step to an angle, measuring overshoot and settle time. */
    private StepResult step(double deg) {
        StepResult r = new StepResult();
        r.reachMs = Double.NaN;
        r.settleMs = Double.NaN;
        double dir = Math.signum(deg - angleDeg());
        if (dir == 0) dir = 1;
        turret.setTargetAngle(Math.toRadians(deg));
        ElapsedTime t = new ElapsedTime();
        double bandStart = Double.NaN;
        while (t.milliseconds() < STEP_TIMEOUT_MS) {
            tick();
            double ms = t.milliseconds();
            double past = (angleDeg() - deg) * dir;   // + = gone past the target
            r.overshootDeg = Math.max(r.overshootDeg, past);
            if (past > -SETTLE_DEG && Double.isNaN(r.reachMs)) r.reachMs = ms;
            if (Math.abs(past) <= SETTLE_DEG) {
                if (Double.isNaN(bandStart)) bandStart = ms;
            } else {
                bandStart = Double.NaN;
            }
            detail = String.format("step to %.0f: overshoot %.1f deg", deg, r.overshootDeg);
            // settled, and watched a bit longer for a late overshoot
            if (!Double.isNaN(bandStart) && ms - bandStart >= SETTLE_MS + 300) break;
        }
        r.settled = !Double.isNaN(bandStart) && t.milliseconds() - bandStart >= SETTLE_MS;
        r.settleMs = r.settled ? bandStart : Double.NaN;
        return r;
    }

    /** Score of the current kP / kD: a big swing each way and a small nudge each way. Lower = better. */
    private double evalGains() {
        moveTo(STEP_A_DEG, 4000);
        double c = 0;
        c += step(STEP_B_DEG).cost();
        c += step(STEP_B_DEG - SMALL_STEP_DEG).cost();
        c += step(STEP_A_DEG).cost();
        c += step(STEP_A_DEG + SMALL_STEP_DEG).cost();
        return c / 4.0;
    }

    /** Sweeps the target A <-> B at TRACK_DEG_S, returns average lag in deg (+ = turret behind). */
    private double trackLagDeg() {
        double lo = Math.min(STEP_A_DEG, STEP_B_DEG), hi = Math.max(STEP_A_DEG, STEP_B_DEG);
        moveTo(lo, 4000);
        double target = lo, dir = 1, sinceTurn = 0, sum = 0;
        int n = 0, turns = 0;
        ElapsedTime t = new ElapsedTime();
        double last = 0;
        while (turns < 2) {
            tick();
            double now = t.seconds();
            double dt = now - last;
            last = now;
            if (dt <= 0 || dt > 0.2) continue;
            target += dir * TRACK_DEG_S * dt;
            sinceTurn += dt;
            if (target >= hi) { target = hi; dir = -1; sinceTurn = 0; turns++; }
            if (target <= lo) { target = lo; dir = 1; sinceTurn = 0; turns++; }
            turret.setTargetAngle(Math.toRadians(target));
            if (sinceTurn > 0.4) {   // steady part of the sweep only
                sum += (target - angleDeg()) * dir;
                n++;
            }
            detail = String.format("lag so far %+.2f deg", n > 0 ? sum / n : 0.0);
        }
        moveTo(lo, 2000);
        return n > 0 ? sum / n : Double.NaN;
    }

    // ===================================================================================================
    private void showTelemetry() {
        telemetry.addData("Phase", phase);
        if (!detail.isEmpty()) telemetry.addData("Now", detail);
        telemetry.addData("target deg", "%.1f", Math.toDegrees(turret.getTargetRad()));
        telemetry.addData("turret deg", "%.1f", angleDeg());
        telemetry.addData("turret deg/s", "%.0f", Math.toDegrees(turret.getVelocityRadPerSec()));
        telemetry.addLine("");
        telemetry.addData("kS", "%.3f  (was %.3f)", Turret.kS, startKs);
        telemetry.addData("kV", "%.4f  (was %.4f)", Turret.kV, startKv);
        telemetry.addData("kP", "%.2f  (was %.2f)", Turret.kP, startKp);
        telemetry.addData("kD", "%.3f  (was %.3f)", Turret.kD, startKd);
        if (!results.isEmpty()) {
            telemetry.addLine("");
            for (String s : results) telemetry.addLine(s);
        }
        if (abortAllowed) telemetry.addLine("Circle (B) = abort");
        telemetry.update();
    }

    private static double avg(double a, double b) {
        if (Double.isNaN(a)) return b;
        if (Double.isNaN(b)) return a;
        return (a + b) / 2.0;
    }

    private static double nz(double v) { return Double.isNaN(v) ? 0.0 : v; }

    private static String fmt3(double v) { return Double.isNaN(v) ? "failed" : String.format("%.3f", v); }
}
