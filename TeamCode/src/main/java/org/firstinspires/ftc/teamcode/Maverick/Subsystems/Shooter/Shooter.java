package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.Drive;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Turret aims at the HIVE (odometry + vision correction). Flywheel speed, picked by USE_SHOT_MAP:
 *   true:  the shot map (ShooterCalculator.SHOT_TABLE), interpolated by distance to the HIVE.
 *   false: one of two constant speeds, CLOSE_RPM (default) or FAR_RPM. Back toggles between them (Robot.java).
 */
@Config
@Configurable   // Panels: USE_SHOT_MAP, CLOSE_RPM / FAR_RPM, IDLE_RPM, ... editable live
public class Shooter {

    public enum ShooterState {
        STOW,
        IDLE,     // not shooting: flywheel at the idle roll, turret parks home (or keeps aiming, see TRACK_WHEN_IDLE)
        SHOOT,    // RT / A held: turret aims, flywheel at the shot map speed (or CLOSE_RPM / FAR_RPM)
    }

    // ===== FLYWHEEL SPEED MODE =====
    // true = shot map by distance (ShooterCalculator.SHOT_TABLE), false = constant CLOSE_RPM / FAR_RPM.
    public static boolean USE_SHOT_MAP = true;

    // ===== The two constant shot speeds (true wheel rpm), used when USE_SHOT_MAP is false =====
    public static double CLOSE_RPM = 3250.0;   // default at the start of every OpMode
    public static double FAR_RPM = 3600.0;

    // ===== LOW BATTERY BOOST (TeleOp and autos) =====
    // The lower the battery, the faster the flywheel target: + BATTERY_RPM_PER_VOLT for every volt under BATTERY_FULL_VOLTS.
    // Shots SHORT on a low battery -> raise BATTERY_RPM_PER_VOLT, LONG -> lower it. 0 = off.
    public static double BATTERY_RPM_PER_VOLT = 25;
    public static double BATTERY_FULL_VOLTS = 12.5;     // at or above this: no boost
    public static double BATTERY_MAX_BOOST_RPM = 100;
    // The boost never pushes the target past this share of what the battery can reach, or it would never be "at speed".
    public static double BATTERY_TOP_SHARE = 0.93;

    // ===== Turret =====
    // false: the turret aims only while shooting and parks at HOME_DEG otherwise (keeps the wiring slack).
    // true:  the turret keeps aiming at the HIVE all the time.
    public static boolean TRACK_WHEN_IDLE = false;
    public static double HOME_DEG = 0.0;          // 0 = the zero position it starts in
    public static double HOME_DELAY_S = 0.5;      // wait this long after shooting ends, so a quick re-press doesn't swing it home and back

    // ===== FIXED SHOT (TeleOp RB) =====
    // While fixedShot is true, the flywheel runs at the shot map's speed for exactly FIXED_SHOT_DISTANCE_IN
    // (with the current Minus*ShotMap modifiers), whatever odometry says the distance is.
    public static double FIXED_SHOT_DISTANCE_IN = 48.0;
    // true = the turret also stays where it was when RB was pressed (no goal tracking) until RB is released.
    public static boolean FIXED_SHOT_HOLDS_TURRET = true;

    // IDLE ROLL: when not shooting, keep the flywheel turning slowly so spin-up starts from here, not 0.
    public static double IDLE_RPM = 2250.0;      // true wheel rpm; 0 = coast to a stop when idle

    // ===== SHOOTING WHILE MOVING (all editable live in Panels / Dashboard) =====
    // A ball leaves the robot carrying the robot's own velocity, so a moving robot that aims straight at the
    // goal misses in the direction it's moving. To cancel that, the turret aims at a "virtual" goal shifted
    // AGAINST the robot's motion: goal - velocity x flight time. Turning the robot is countered too: the
    // turret is turned the opposite way ahead of time, so it doesn't lag behind while the robot spins.
    // MOVING_SHOT_COMP turns it on in EVERY OpMode (autos too). TeleOp turns it on for itself through
    // teleopMovingComp (Robot.MOVING_SHOT_COMP_TELEOP), so the autos keep their own (off) setting.
    public static boolean MOVING_SHOT_COMP = false;     // false = aim straight at the goal (old behaviour)
    // Below this speed the robot counts as stopped: no lead, so odometry jitter while standing still can't
    // wiggle the aim. Above it the lead grows smoothly from 0 (no jump at the threshold).
    public static double MIN_LEAD_SPEED_IN_S = 2.0;
    public static double LEAD_GAIN = 1.0;               // 1 = full lead; lower if it over-corrects, 0 = off
    public static double BALL_SPEED_IN_PER_S = 150.0;   // USE_FLIGHT_TABLE false only: flight time = distance / this.
    // Shots land BEHIND the motion -> lower it; AHEAD -> raise it.

    // FLIGHT TIME BY DISTANCE (USE_FLIGHT_TABLE = true): a far shot spends longer in the air than a close one,
    // and not in a straight line with distance, so one ball speed can't make the lead right at every range.
    // Seconds in the air for a shot from each distance; in between it's interpolated, past the ends it's
    // extrapolated from the two end rows. Defaults = the old 150 in/s, so nothing changes until tuned.
    // TUNE ONE ROW AT A TIME: from that distance, strafe past the goal at a steady speed holding RT.
    //   Balls land BEHIND the motion (still drifting the way you drive) -> RAISE that row's time.
    //   Balls land AHEAD of the motion -> LOWER it.
    // Or measure it: film a shot at 240 fps and count frames from leaving the shooter to reaching the goal.
    public static boolean USE_FLIGHT_TABLE = true;
    public static double FLIGHT_S_24IN = 0.16;
    public static double FLIGHT_S_48IN = 0.32;
    public static double FLIGHT_S_72IN = 0.48;
    public static double FLIGHT_S_96IN = 0.64;
    public static double FLIGHT_S_120IN = 0.80;
    public static boolean LEAD_ADJUSTS_RPM = true;      // also take the speed from the virtual goal's distance
    // (driving toward the goal -> a bit less rpm)
    // turret turns against the robot's rotation this far ahead (s); 0 = off. Off now: the turret's tracking
    // feedforward (Turret.TRACKING_FF) already keeps up with the robot turning, and this on top of it, from a
    // smoothed (late) turn rate, kept leading after the robot stopped turning = overshoot.
    public static double TURN_LEAD_S = 0.0;
    public static double VELOCITY_SMOOTHING = 0.3;      // 0-1: share of each new velocity reading used (1 = raw, noisier)
    public static double MAX_VALID_SPEED_IN_S = 150.0;  // faster than this = a pose reset (D-pad down), not motion: ignored

    public ShooterState shooterState = ShooterState.STOW;
    public boolean farShot = false;     // false = CLOSE_RPM (default), true = FAR_RPM
    public boolean fixedShot = false;   // true = FIXED_SHOT_DISTANCE_IN's shot map speed (TeleOp sets it while RB is held)
    // TeleOp auto-drive (ShootingSpots): an exact rpm for the spot, used instead of the shot map. NaN = off.
    public double overrideRpm = Double.NaN;
    private double fixedTurretRad = Double.NaN;   // turret angle grabbed when fixedShot turned on (NaN = not holding)

    // Aim for EVERY shot (TeleOp and autos), degrees. Shots land LEFT -> lower it, RIGHT -> raise it. Live in Panels.
    // Was 1 (written as turretBias); 0 = 1 deg more right.
    public static double TURRET_AIM_DEG = 0.0;
    public double turretBias = 0.0;     // radians, added on top of TURRET_AIM_DEG (auto trims)
    public double flywheelBias = 0.0;   // rpm, added to the shot speed
    // true = use ShooterCalculator's per-distance turret angle biases. Only TeleOp (Robot.java) sets this;
    // it stays false in the autos, which have their own trims.
    public boolean useTeleopAngleBias = false;
    // TeleOp sets this every loop: true once the Limelight has corrected the aim. The distance angle biases are then
    // skipped: they are for odometry-only aiming, and on top of vision they push the aim off the middle of the tags.
    public boolean visionAiming = false;
    // TeleOp sets this every loop (Robot.MOVING_SHOT_COMP_TELEOP): shooting-while-moving compensation for
    // this OpMode only. Not static, so it can't leak into an auto run afterwards.
    public boolean teleopMovingComp = false;   // off unless TeleOp turns it on: the autos never use it
    private double angleBiasRad = 0.0;   // the bias used this loop, for telemetry
    // TeleOp sets this every loop: true while aiming at the top CELL (cell B). Turns on the top-close rpm trim.
    public boolean teleopTopCell = false;
    // Auto only: in IDLE the turret keeps aiming at the target (like TRACK_WHEN_IDLE) while the flywheel
    // only rolls. Flower_3Tip_sync_auto uses it so the Limelight can watch the CELL before revving.
    public boolean aimWhileIdle = false;
    private double topCloseTrimRpm = 0.0;   // the trim used this loop (rpm), for telemetry
    private double aimCorrectionRad = 0.0;   // from Vision (set every loop by setAimCorrection; 0 = no correction)

    private final Flywheel flywheel;
    private final Turret turret;
    private final Drive drive;

    private double targetX = 0.0;
    private double targetY = 0.0;

    private ShooterCalculator.ShotSolution calculatedShot;
    private double turretSetpointRad = 0.0;   // turret target sent this loop (all offsets included)
    private double flywheelVel = 0.0;
    private final ElapsedTime sinceShooting = new ElapsedTime();   // time since the shooter last aimed for a shot

    public Shooter(HardwareMap hardwareMap, Drive drive) {
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        this.drive = drive;
    }

    public void update() {
        if (isShooting()) sinceShooting.reset();
        boolean goHome = sinceShooting.seconds() >= HOME_DELAY_S;

        updateVelocity();

        // Shooting while moving: aim at the goal shifted against the robot's velocity (see MOVING_SHOT_COMP).
        // Recomputed every loop from the live pose and speed, so the aim AND the shot map rpm (from the virtual
        // goal's distance, LEAD_ADJUSTS_RPM) follow the robot while it moves, and settle back onto the real
        // goal as it stops (speed falls under MIN_LEAD_SPEED_IN_S -> lead 0) and keep updating after.
        boolean movingComp = movingCompOn();
        double aimX = targetX, aimY = targetY;
        leadIn = 0.0;
        double speed = Math.hypot(velX, velY);
        leadFlightS = 0.0;
        if (movingComp && (USE_FLIGHT_TABLE || BALL_SPEED_IN_PER_S > 1.0) && speed > MIN_LEAD_SPEED_IN_S) {
            double scale = (speed - MIN_LEAD_SPEED_IN_S) / speed;   // ramps from 0 above the "stopped" speed
            double vx = velX * scale, vy = velY * scale;
            double dist = Math.hypot(targetX - drive.getX(), targetY - drive.getY());
            for (int i = 0; i < 2; i++) {   // flight time depends on the distance to the virtual goal: refine once
                double flightS = flightTimeS(dist);
                aimX = targetX - LEAD_GAIN * vx * flightS;
                aimY = targetY - LEAD_GAIN * vy * flightS;
                dist = Math.hypot(aimX - drive.getX(), aimY - drive.getY());
            }
            leadIn = Math.hypot(aimX - targetX, aimY - targetY);
            leadFlightS = flightTimeS(dist);
        }

        // TeleOp only: the shot map's per-distance turret angle bias (ShooterCalculator.Angle*ShotMap)
        angleBiasRad = (useTeleopAngleBias && !visionAiming)
                ? ShooterCalculator.angleBiasRad(Math.hypot(aimX - drive.getX(), aimY - drive.getY())) : 0.0;

        // turning: turn the turret the opposite way ahead of time so it keeps up
        turnLeadRad = movingComp ? -velHeading * TURN_LEAD_S : 0.0;
        // Every offset (vision, TeleOp angle bias, turretBias / auto trims, turning lead) goes INTO the solve, so
        // the shortest-turn choice and the travel limits apply to the real setpoint. (They used to be added
        // after it, so a trim near a limit could be clipped off.)
        calculatedShot = ShooterCalculator.solve(
                drive.getX(), drive.getY(), drive.getHeadingRad(),
                aimX, aimY,
                turret.getAngleRad(), aimCorrectionRad + angleBiasRad + turretBias + Math.toRadians(TURRET_AIM_DEG) + turnLeadRad);
        // speed from the virtual goal's distance, or from the real goal's
        rpmShot = (LEAD_ADJUSTS_RPM || leadIn == 0.0) ? calculatedShot : ShooterCalculator.solve(
                drive.getX(), drive.getY(), drive.getHeadingRad(),
                targetX, targetY,
                turret.getAngleRad(), aimCorrectionRad);
        // TeleOp only, top CELL only: the close-range rpm trim (ShooterCalculator.TopCloseRpmTrim)
        topCloseTrimRpm = (useTeleopAngleBias && teleopTopCell)
                ? ShooterCalculator.topCloseTrimRpm(rpmShot.distanceIn) : 0.0;
        // FIXED SHOT: grab the turret angle the moment RB goes down, hold it until RB is released
        if (!fixedShot || !FIXED_SHOT_HOLDS_TURRET) fixedTurretRad = Double.NaN;
        else if (Double.isNaN(fixedTurretRad)) fixedTurretRad = turret.getAngleRad();

        switch (shooterState) {
            case SHOOT:
                turretSetpointRad = Double.isNaN(fixedTurretRad)
                        ? calculatedShot.turretAngleRad   // already includes turretBias and the turning lead
                        : fixedTurretRad;                 // the angle grabbed when RB went down
                flywheelVel = shotRpm() + flywheelBias;
                break;
            case IDLE:
                if (TRACK_WHEN_IDLE || aimWhileIdle) {
                    turretSetpointRad = calculatedShot.turretAngleRad;
                } else if (goHome) {
                    turretSetpointRad = Math.toRadians(HOME_DEG) + turretBias;   // hold where it is for HOME_DELAY_S, then park
                }
                // slow roll; off in full-power test mode, where any target would mean full power
                flywheelVel = Flywheel.FULL_POWER_MODE ? 0.0 : IDLE_RPM;
                break;
            case STOW:
            default:
                turretSetpointRad = turretBias;
                flywheelVel = 0.0;
                break;
        }
        turret.setTargetAngle(turretSetpointRad);   // Turret also clips it to the travel limits
        flywheel.setTargetRpm(flywheelVel);

        turret.update();
        flywheel.update();
    }

    // ===== Robot velocity, measured from the pose every loop (works in auto and TeleOp) =====
    private final ElapsedTime velClock = new ElapsedTime();
    private double lastX = Double.NaN, lastY, lastHeading, lastT;
    private double velX = 0.0, velY = 0.0, velHeading = 0.0;   // in/s (field frame), rad/s (+ = CCW)
    private double leadIn = 0.0, turnLeadRad = 0.0;             // for telemetry
    private double leadFlightS = 0.0;                          // flight time used for the lead this loop (telemetry)
    private ShooterCalculator.ShotSolution rpmShot;

    private void updateVelocity() {
        double x = drive.getX(), y = drive.getY(), h = drive.getHeadingRad(), t = velClock.seconds();
        if (!Double.isNaN(lastX)) {
            double dt = t - lastT;
            if (dt > 1e-3) {
                double vx = (x - lastX) / dt, vy = (y - lastY) / dt;
                double w = ShooterCalculator.wrap(h - lastHeading) / dt;
                if (Math.hypot(vx, vy) > MAX_VALID_SPEED_IN_S || Math.abs(w) > 4 * Math.PI) {
                    velX = velY = velHeading = 0.0;   // pose was reset (jump), not real motion
                } else {
                    double a = Math.max(0.0, Math.min(1.0, VELOCITY_SMOOTHING));
                    velX += a * (vx - velX);
                    velY += a * (vy - velY);
                    velHeading += a * (w - velHeading);
                }
            } else {
                return;   // same instant: keep the last reading
            }
        }
        lastX = x; lastY = y; lastHeading = h; lastT = t;
    }

    /** Seconds the ball is in the air for a shot from this distance (in): FLIGHT_S_* table or distance / speed. */
    public static double flightTimeS(double distanceIn) {
        if (!USE_FLIGHT_TABLE) return distanceIn / Math.max(BALL_SPEED_IN_PER_S, 1.0);
        double[] d = {24, 48, 72, 96, 120};
        double[] t = {FLIGHT_S_24IN, FLIGHT_S_48IN, FLIGHT_S_72IN, FLIGHT_S_96IN, FLIGHT_S_120IN};
        int i = 0;   // segment used: interpolate inside, extrapolate from the end segment outside
        while (i < d.length - 2 && distanceIn > d[i + 1]) i++;
        double f = t[i] + (distanceIn - d[i]) / (d[i + 1] - d[i]) * (t[i + 1] - t[i]);
        return Math.max(0.0, f);
    }

    /** Shooting-while-moving compensation on: everywhere (MOVING_SHOT_COMP) or just this TeleOp run. */
    public boolean movingCompOn() {
        return MOVING_SHOT_COMP || teleopMovingComp;
    }

    /** The shot speed: the shot map's speed for the current distance, or CLOSE_RPM / FAR_RPM.
     *  Includes the low battery boost. */
    public double shotRpm() {
        double base = baseShotRpm();
        return base + batteryBoostRpm(base);
    }

    /** Extra rpm for a low battery (0 when it's charged). */
    private double batteryBoostRpm(double base) {
        double boost = Range.clip((BATTERY_FULL_VOLTS - flywheel.getSteadyVolts()) * BATTERY_RPM_PER_VOLT, 0.0, BATTERY_MAX_BOOST_RPM);
        return Math.min(boost, Math.max(0.0, BATTERY_TOP_SHARE * flywheel.getTopRpmNow() - base));
    }

    /** The shot speed without the low battery boost. */
    private double baseShotRpm() {
        if (!Double.isNaN(overrideRpm)) return overrideRpm;
        if (!Double.isNaN(lockedRpm)) return lockedRpm;
        if (fixedShot) return fixedShotRpm();
        if (USE_SHOT_MAP && rpmShot != null) return rpmShot.rpm + topCloseTrimRpm;
        if (USE_SHOT_MAP && calculatedShot != null) return calculatedShot.rpm;
        return farShot ? FAR_RPM : CLOSE_RPM;
    }

    /** The shot map's speed at FIXED_SHOT_DISTANCE_IN: no odometry, no distance interpolation. */
    public static double fixedShotRpm() {
        return ShooterCalculator.rpmAt(ShooterCalculator.shotTable(), FIXED_SHOT_DISTANCE_IN);
    }

    private double lockedRpm = Double.NaN;

    /** Freeze the shot speed at what it is now, so moving the robot doesn't change it. */
    public void lockShotRpm() {
        lockedRpm = Double.NaN;   // read the live value, not an old lock
        lockedRpm = baseShotRpm();   // the battery boost is added on top
    }

    /** Back to the shot map / CLOSE / FAR speed. */
    public void unlockShotRpm() {
        lockedRpm = Double.NaN;
    }

    public void toggleShotSpeed() {
        farShot = !farShot;
    }

    public void setShooterState(ShooterState state) {
        shooterState = state;
    }

    public void startShooter() {
        setShooterState(ShooterState.SHOOT);
    }

    public void idleShooter() {
        setShooterState(ShooterState.IDLE);
    }

    /** Vision's aim correction in radians (+ = aim further left / CCW). Pass 0 for odometry only. */
    public void setAimCorrection(double rad) {
        aimCorrectionRad = rad;
    }

    public void setTarget(double x, double y) {
        targetX = x;
        targetY = y;
    }

    public void stop() {
        shooterState = ShooterState.STOW;
        flywheel.stop();
    }

    /** True when the turret is close enough to the goal for the ball to go in (ShooterCalculator.isAimed). */
    public boolean isTurretAimed() {
        return calculatedShot != null && ShooterCalculator.isAimed(calculatedShot, turret.getAngleRad());
    }

    public boolean isFlywheelAtThreshold() {
        return flywheel.atSpeed();
    }

    public boolean isShooting() {
        return shooterState == ShooterState.SHOOT;
    }

    /** Driver hint only: the flywheel is spinning for a shot and is at speed. Nothing waits on this. */
    public boolean readyToFire() {
        return isShooting() && flywheel.atSpeed();
    }

    /** "MAP", "CLOSE" or "FAR", for telemetry. */
    public String shotName() {
        if (USE_SHOT_MAP) return "MAP";
        return farShot ? "FAR" : "CLOSE";
    }

    /** Robot speed measured from the pose (in/s), smoothed. 0 when still. */
    public double getRobotSpeedInS() { return Math.hypot(velX, velY); }

    public Turret getTurret() { return turret; }
    public Flywheel getFlywheel() { return flywheel; }
    public ShooterCalculator.ShotSolution getShot() { return calculatedShot; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter State", shooterState);
        if (calculatedShot == null) {   // update() hasn't run yet: no shot solution to show
            telemetry.addData("Shot", "not calculated yet");
            return;
        }
        if (!Double.isNaN(overrideRpm)) {
            telemetry.addData("Shot speed", "SPOT (auto-drive)  %.0f rpm, not the shot map", shotRpm());
        } else if (fixedShot) {
            telemetry.addData("Shot speed", "FIXED (RB)  %.0f rpm = shot map at %.0f in", shotRpm(), FIXED_SHOT_DISTANCE_IN);
            telemetry.addData("Turret (FIXED)", Double.isNaN(fixedTurretRad) ? "tracking the goal"
                    : String.format("held at %.1f deg", Math.toDegrees(fixedTurretRad)));
        } else if (USE_SHOT_MAP) {
            telemetry.addData("Shot speed", "MAP  %.0f rpm at %.0f in%s", shotRpm(), calculatedShot.distanceIn,
                    calculatedShot.inTableRange ? "" : "  (outside shot map: end row's speed)");
        } else {
            telemetry.addData("Shot speed", "%s  %.0f rpm   (Back toggles)", shotName(), shotRpm());
        }
        telemetry.addData("Battery boost", "%+.0f rpm at %.1f V", batteryBoostRpm(baseShotRpm()), flywheel.getSteadyVolts());
        telemetry.addData("Distance", "%.1f in", calculatedShot.distanceIn);
        if (useTeleopAngleBias) telemetry.addData("Angle bias (TeleOp)", "%+.1f deg (+ = left)", Math.toDegrees(angleBiasRad));
        if (useTeleopAngleBias) telemetry.addData("Top close trim (TeleOp)", teleopTopCell
                ? String.format("%+.0f rpm", topCloseTrimRpm) : "off (bottom CELL)");
        telemetry.addData("Moving shot", movingCompOn()
                ? String.format("speed %.0f in/s, flight %.2f s (%s), aim shifted %.1f in | turning %.0f deg/s, turret lead %+.1f deg",
                Math.hypot(velX, velY), leadFlightS, USE_FLIGHT_TABLE ? "table" : "ball speed", leadIn,
                Math.toDegrees(velHeading), Math.toDegrees(turnLeadRad))
                : "OFF (MOVING_SHOT_COMP)");
        telemetry.addData("Turret tracking", "target moving %.0f deg/s, turret %.0f deg/s%s",
                Math.toDegrees(turret.getTargetRateRadPerSec()), Math.toDegrees(turret.getVelocityRadPerSec()),
                Turret.TRACKING_FF ? "" : " (feedforward OFF)");
        telemetry.addData("Turret", "%.1f / %.1f deg%s%s",
                Math.toDegrees(turret.getAngleRad()), Math.toDegrees(turretSetpointRad),
                turret.isSideSwitching() ? " (FAST SIDE SWITCH: wire limit)"
                        : turret.aimProfile ? String.format(" (smooth aim at %.1f)", Math.toDegrees(turret.getAimSetpointRad())) : "",
                calculatedShot.reachable ? "" : " (target outside turret travel)");
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", flywheel.getRpm(), flywheel.getTargetRpm());
        telemetry.addData("Flywheel Speed", flywheel.getRpm());
        telemetry.addData("Flywheel Target", flywheel.getTargetRpm());
        telemetry.addData("At speed", readyToFire());
        flywheel.addTelemetry(telemetry);   // power, learned FF_TOP_RPM, battery, loop time
    }
}