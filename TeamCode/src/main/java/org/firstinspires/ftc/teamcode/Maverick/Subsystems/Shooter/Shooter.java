package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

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
    public static double IDLE_RPM = 1500.0;      // true wh eel rpm; 0 = coast to a stop when idle

    // ===== LOW BATTERY BOOST (autos and TeleOp) =====
    // While the battery reads below LOW_BATTERY_VOLTS, every shot speed gets LOW_BATTERY_BOOST_RPM added.
    // It turns back off once the battery is above LOW_BATTERY_VOLTS + LOW_BATTERY_HYSTERESIS_V (so it doesn't
    // flicker on and off right at the threshold). TeleOp: D-pad left turns the boost on / off (on at start).
    public static double LOW_BATTERY_VOLTS = 8.0;
    public static double LOW_BATTERY_BOOST_RPM = 200.0;
    public static double LOW_BATTERY_HYSTERESIS_V = 0.5;

    // ===== SHOOTING WHILE MOVING (all editable live in Panels / Dashboard) =====
    // A ball leaves the robot carrying the robot's own velocity, so a moving robot that aims straight at the
    // goal misses in the direction it's moving. To cancel that, the turret aims at a "virtual" goal shifted
    // AGAINST the robot's motion: goal - velocity x flight time. Turning the robot is countered too: the
    // turret is turned the opposite way ahead of time, so it doesn't lag behind while the robot spins.
    public static boolean MOVING_SHOT_COMP = false;     // false = aim straight at the goal (old behaviour)
    public static double LEAD_GAIN = 1.0;               // 1 = full lead; lower if it over-corrects, 0 = off
    public static double BALL_SPEED_IN_PER_S = 150.0;   // ball's average speed toward the goal: flight time = distance / this.
    // Shots land BEHIND the motion -> lower it; AHEAD -> raise it.
    public static boolean LEAD_ADJUSTS_RPM = true;      // also take the speed from the virtual goal's distance
    // (driving toward the goal -> a bit less rpm)
    public static double TURN_LEAD_S = 0.08;            // turret turns against the robot's rotation this far ahead (s); 0 = off
    public static double VELOCITY_SMOOTHING = 0.3;      // 0-1: share of each new velocity reading used (1 = raw, noisier)
    public static double MAX_VALID_SPEED_IN_S = 150.0;  // faster than this = a pose reset (D-pad down), not motion: ignored

    public ShooterState shooterState = ShooterState.STOW;
    public boolean farShot = false;     // false = CLOSE_RPM (default), true = FAR_RPM
    public boolean fixedShot = false;   // true = FIXED_SHOT_DISTANCE_IN's shot map speed (TeleOp sets it while RB is held)
    private double fixedTurretRad = Double.NaN;   // turret angle grabbed when fixedShot turned on (NaN = not holding)
    public boolean lowBatteryBoostEnabled = true;   // TeleOp D-pad left toggles this; on at the start of every OpMode
    private boolean lowBattery = false;              // battery under LOW_BATTERY_VOLTS (with hysteresis)
    private VoltageSensor battery = null;
    private double batteryVolts = Double.NaN;
    private final ElapsedTime voltTimer = new ElapsedTime();

    public double turretBias = Math.toRadians(1);     // radians, added to the turret setpoint
    public double flywheelBias = 0.0;   // rpm, added to the shot speed
    // true = use ShooterCalculator's per-distance turret angle biases. Only TeleOp (Robot.java) sets this;
    // it stays false in the autos, which have their own trims.
    public boolean useTeleopAngleBias = false;
    private double angleBiasRad = 0.0;   // the bias used this loop, for telemetry
    // TeleOp sets this every loop: true while aiming at the top CELL (cell B). Turns on the top-close rpm trim.
    public boolean teleopTopCell = false;
    private double topCloseTrimRpm = 0.0;   // the trim used this loop (rpm), for telemetry
    private double aimCorrectionRad = 0.0;   // from Vision (set every loop by setAimCorrection; 0 = no correction)

    private final Flywheel flywheel;
    private final Turret turret;
    private final Drive drive;

    private double targetX = 0.0;
    private double targetY = 0.0;

    private ShooterCalculator.ShotSolution calculatedShot;
    private double azimuthAngle = 0.0;
    private double flywheelVel = 0.0;
    private final ElapsedTime sinceShooting = new ElapsedTime();   // time since the shooter last aimed for a shot

    public Shooter(HardwareMap hardwareMap, Drive drive) {
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        this.drive = drive;
        for (VoltageSensor v : hardwareMap.voltageSensor) {
            if (v.getVoltage() > 0) { battery = v; break; }
        }
    }

    public void update() {
        updateBattery();
        if (isShooting()) sinceShooting.reset();
        boolean goHome = sinceShooting.seconds() >= HOME_DELAY_S;

        updateVelocity();

        // Shooting while moving: aim at the goal shifted against the robot's velocity (see MOVING_SHOT_COMP).
        double aimX = targetX, aimY = targetY;
        leadIn = 0.0;
        if (MOVING_SHOT_COMP && BALL_SPEED_IN_PER_S > 1.0) {
            double dist = Math.hypot(targetX - drive.getX(), targetY - drive.getY());
            for (int i = 0; i < 2; i++) {   // flight time depends on the distance to the virtual goal: refine once
                double flightS = dist / BALL_SPEED_IN_PER_S;
                aimX = targetX - LEAD_GAIN * velX * flightS;
                aimY = targetY - LEAD_GAIN * velY * flightS;
                dist = Math.hypot(aimX - drive.getX(), aimY - drive.getY());
            }
            leadIn = Math.hypot(aimX - targetX, aimY - targetY);
        }

        // TeleOp only: the shot map's per-distance turret angle bias (ShooterCalculator.Angle*ShotMap)
        angleBiasRad = useTeleopAngleBias
                ? ShooterCalculator.angleBiasRad(Math.hypot(aimX - drive.getX(), aimY - drive.getY())) : 0.0;

        calculatedShot = ShooterCalculator.solve(
                drive.getX(), drive.getY(), drive.getHeadingRad(),
                aimX, aimY,
                turret.getAngleRad(), aimCorrectionRad + angleBiasRad);
        // speed from the virtual goal's distance, or from the real goal's
        rpmShot = (LEAD_ADJUSTS_RPM || leadIn == 0.0) ? calculatedShot : ShooterCalculator.solve(
                drive.getX(), drive.getY(), drive.getHeadingRad(),
                targetX, targetY,
                turret.getAngleRad(), aimCorrectionRad);
        // TeleOp only, top CELL only: the close-range rpm trim (ShooterCalculator.TopCloseRpmTrim)
        topCloseTrimRpm = (useTeleopAngleBias && teleopTopCell)
                ? ShooterCalculator.topCloseTrimRpm(rpmShot.distanceIn) : 0.0;
        // turning: turn the turret the opposite way ahead of time so it keeps up
        turnLeadRad = MOVING_SHOT_COMP ? -velHeading * TURN_LEAD_S : 0.0;

        // FIXED SHOT: grab the turret angle the moment RB goes down, hold it until RB is released
        if (!fixedShot || !FIXED_SHOT_HOLDS_TURRET) fixedTurretRad = Double.NaN;
        else if (Double.isNaN(fixedTurretRad)) fixedTurretRad = turret.getAngleRad();

        switch (shooterState) {
            case SHOOT:
                azimuthAngle = Double.isNaN(fixedTurretRad)
                        ? calculatedShot.turretAngleRad + turnLeadRad
                        : fixedTurretRad - turretBias;   // turretBias is added below: the setpoint = the grabbed angle
                flywheelVel = shotRpm() + flywheelBias;
                break;
            case IDLE:
                if (TRACK_WHEN_IDLE) {
                    azimuthAngle = calculatedShot.turretAngleRad + turnLeadRad;
                } else if (goHome) {
                    azimuthAngle = Math.toRadians(HOME_DEG);   // hold where it is for HOME_DELAY_S, then park
                }
                // slow roll; off in full-power test mode, where any target would mean full power
                flywheelVel = Flywheel.FULL_POWER_MODE ? 0.0 : IDLE_RPM;
                break;
            case STOW:
            default:
                azimuthAngle = 0.0;
                flywheelVel = 0.0;
                break;
        }
        turret.setTargetAngle(azimuthAngle + turretBias);
        flywheel.setTargetRpm(flywheelVel);

        turret.update();
        flywheel.update();
    }

    // ===== Robot velocity, measured from the pose every loop (works in auto and TeleOp) =====
    private final ElapsedTime velClock = new ElapsedTime();
    private double lastX = Double.NaN, lastY, lastHeading, lastT;
    private double velX = 0.0, velY = 0.0, velHeading = 0.0;   // in/s (field frame), rad/s (+ = CCW)
    private double leadIn = 0.0, turnLeadRad = 0.0;             // for telemetry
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

    /** Reads the battery 4x a second (reading it is slow) and turns the low-battery flag on / off. */
    private void updateBattery() {
        if (battery == null || (!Double.isNaN(batteryVolts) && voltTimer.milliseconds() < 250)) return;
        voltTimer.reset();
        double v = battery.getVoltage();
        if (v <= 0) return;   // bad reading: keep the last one
        batteryVolts = v;
        if (v < LOW_BATTERY_VOLTS) lowBattery = true;
        else if (v > LOW_BATTERY_VOLTS + LOW_BATTERY_HYSTERESIS_V) lowBattery = false;
    }

    /** rpm added to every shot right now: LOW_BATTERY_BOOST_RPM while the battery is low and the boost is on. */
    public double lowBatteryBoostRpm() {
        return (lowBatteryBoostEnabled && lowBattery) ? LOW_BATTERY_BOOST_RPM : 0.0;
    }

    /** The shot speed, including the low-battery boost. Everything that aims for a shot speed uses this. */
    public double shotRpm() {
        return baseShotRpm() + lowBatteryBoostRpm();
    }

    /** The shot speed: the shot map's speed for the current distance, or CLOSE_RPM / FAR_RPM (no battery boost). */
    private double baseShotRpm() {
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
        lockedRpm = baseShotRpm();   // the battery boost stays live on top of the lock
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
        telemetry.addData("Low battery boost", "%s | battery %s | %s",
                lowBatteryBoostEnabled ? "ON (D-pad left)" : "OFF (D-pad left)",
                Double.isNaN(batteryVolts) ? "?" : String.format("%.2f V", batteryVolts),
                lowBatteryBoostRpm() > 0 ? String.format("+%.0f rpm", lowBatteryBoostRpm())
                        : String.format("not adding (under %.1f V adds %.0f)", LOW_BATTERY_VOLTS, LOW_BATTERY_BOOST_RPM));
        if (fixedShot) {
            telemetry.addData("Shot speed", "FIXED (RB)  %.0f rpm = shot map at %.0f in", shotRpm(), FIXED_SHOT_DISTANCE_IN);
            telemetry.addData("Turret (FIXED)", Double.isNaN(fixedTurretRad) ? "tracking the goal"
                    : String.format("held at %.1f deg", Math.toDegrees(fixedTurretRad)));
        } else if (USE_SHOT_MAP) {
            telemetry.addData("Shot speed", "MAP  %.0f rpm at %.0f in%s", shotRpm(), calculatedShot.distanceIn,
                    calculatedShot.inTableRange ? "" : "  (outside shot map: end row's speed)");
        } else {
            telemetry.addData("Shot speed", "%s  %.0f rpm   (Back toggles)", shotName(), shotRpm());
        }
        telemetry.addData("Distance", "%.1f in", calculatedShot.distanceIn);
        if (useTeleopAngleBias) telemetry.addData("Angle bias (TeleOp)", "%+.1f deg (+ = left)", Math.toDegrees(angleBiasRad));
        if (useTeleopAngleBias) telemetry.addData("Top close trim (TeleOp)", teleopTopCell
                ? String.format("%+.0f rpm", topCloseTrimRpm) : "off (bottom CELL)");
        telemetry.addData("Moving shot", MOVING_SHOT_COMP
                ? String.format("speed %.0f in/s, aim shifted %.1f in | turning %.0f deg/s, turret lead %+.1f deg",
                Math.hypot(velX, velY), leadIn, Math.toDegrees(velHeading), Math.toDegrees(turnLeadRad))
                : "OFF (MOVING_SHOT_COMP)");
        telemetry.addData("Turret", "%.1f / %.1f deg%s",
                Math.toDegrees(turret.getAngleRad()), Math.toDegrees(azimuthAngle + turretBias),
                calculatedShot.reachable ? "" : " (target outside turret travel)");
        telemetry.addData("Flywheel", "%.0f / %.0f rpm", flywheel.getRpm(), flywheel.getTargetRpm());
        telemetry.addData("Flywheel Speed", flywheel.getRpm());
        telemetry.addData("Flywheel Target", flywheel.getTargetRpm());
        telemetry.addData("At speed", readyToFire());
        flywheel.addTelemetry(telemetry);   // power, learned FF_TOP_RPM, battery, loop time
    }
}