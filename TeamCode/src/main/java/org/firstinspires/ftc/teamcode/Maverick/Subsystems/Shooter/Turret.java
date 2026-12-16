package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.acmerobotics.dashboard.config.Config;

@Config   // kP / kD / kS / kV / TRACKING_FF editable live in FTC Dashboard
@Configurable   // Panels: settings editable live
public class Turret {

    // 200/48 ratio
    // CUSTOM PID VERSION

    public static double TICKS_PER_TURRET_REV = 103.8 * 200.0 / 48.0;
    public static double kP = 1.5;   // power per radian of error, placeholder
    public static double kD = 0.05;  // power per rad/s of turret speed, placeholder
    public static double kS = 0.04;  // minimum power to overcome friction, placeholder
    public static double MAX_POWER = 0.8;
    public static double DEADBAND_DEG = 2;
    public static double POWER_DEADBAND = 0.01;

    // ===== TRACKING FEEDFORWARD (fixes the overshoot when aiming while the robot drives / turns) =====
    // While the robot moves, the turret's target angle keeps moving. With position error alone the turret
    // always lags behind, builds up speed chasing it, and when the robot stops it flies past the target.
    // With this on, the turret is also driven at the TARGET's own speed (kV x target rate), and the damping
    // (kD) acts on the speed DIFFERENCE from the target, so it tracks without lagging and brakes when the
    // target stops. Target still: exactly the old P-D behaviour.
    public static boolean TRACKING_FF = true;
    // power per rad/s of target speed: 1 / turret top speed. 1620 rpm motor / (200/48) = 389 rpm = 40.7 rad/s
    // at full power, so 1 / 40.7 = 0.0246. Turret lags behind a moving target -> raise; runs ahead -> lower.
    public static double kV = 0.0246;
    public static double TRACK_RATE_SMOOTHING = 0.5;   // 0-1: share of each new target-speed reading used
    public static double MAX_TRACK_RATE = 8.0;         // rad/s; a target faster than this is a jump (vision step,
                                                       // shortest-turn flip), not motion: ignored

    // ===== SLOW-DOWN NEAR THE WIRE LIMITS =====
    // Cutting power only once the turret is AT a limit lets a fast turret coast past it. So, moving toward a
    // limit: (1) inside LIMIT_SLOW_ZONE_DEG the power toward it is capped, shrinking to LIMIT_CREEP_POWER at
    // the limit (enough to still reach a target right at the limit, like home); (2) if its speed means it
    // can't stop in the distance left (speed^2 / 2 x LIMIT_DECEL_DEG_S2), power toward the limit is cut to 0
    // (brake mode) until it's slow enough. Too early near limits -> raise LIMIT_DECEL_DEG_S2; still
    // overshoots a limit -> lower it. Power AWAY from a limit is never limited.
    public static boolean LIMIT_SLOWDOWN = true;
    public static double LIMIT_SLOW_ZONE_DEG = 30.0;
    public static double LIMIT_CREEP_POWER = 0.15;
    public static double LIMIT_DECEL_DEG_S2 = 4000.0;

    public static double handoffAngleRad = 0.0; // turret angle saved at the end of auto, read by teleop

    private final DcMotorEx turretMotor;

    private double offsetTicks = 0;
    private double targetRad = 0;
    private double angleRad = 0;
    private double velocityRadPerSec = 0;
    private double lastPower = Double.NaN;
    private boolean enabled = false;
    private boolean atSoftLimit = false;
    private final ElapsedTime clock = new ElapsedTime();
    private double lastTargetRad = Double.NaN;   // NaN = no previous target (just enabled)
    private double lastUpdateS = 0.0;
    private double targetRateRadPerSec = 0.0;    // smoothed speed of the target angle

    public Turret(HardwareMap hardwareMap) {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turretMotor");
        turretMotor.setDirection(DcMotorSimple.Direction.FORWARD); //turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setPower(0);
    }

    public void zeroAt(double currentAngleRad) {
        offsetTicks = currentAngleRad / (2.0 * Math.PI) * TICKS_PER_TURRET_REV - turretMotor.getCurrentPosition();
        angleRad = currentAngleRad;
        targetRad = currentAngleRad;
    }

    public void setTargetAngle(double rad) {
        targetRad = Range.clip(rad, softMinRad(), softMaxRad());
        enabled = true;
    }

    public void stop() {
        enabled = false;
        writePower(0);
    }

    public void update() {
        double ticks = turretMotor.getCurrentPosition() + offsetTicks;
        angleRad = ticks / TICKS_PER_TURRET_REV * 2.0 * Math.PI;
        velocityRadPerSec = turretMotor.getVelocity() / TICKS_PER_TURRET_REV * 2.0 * Math.PI;

        double now = clock.seconds();
        double dt = now - lastUpdateS;
        lastUpdateS = now;

        if (!enabled) {
            lastTargetRad = Double.NaN;
            targetRateRadPerSec = 0.0;
            writePower(0);
            return;
        }

        // how fast the target angle is moving (from the setpoint change since last loop)
        if (!Double.isNaN(lastTargetRad) && dt > 1e-3 && dt < 0.2) {
            double raw = (targetRad - lastTargetRad) / dt;
            if (Math.abs(raw) > MAX_TRACK_RATE) raw = 0.0;   // a jump, not motion
            double a = Range.clip(TRACK_RATE_SMOOTHING, 0.0, 1.0);
            targetRateRadPerSec += a * (raw - targetRateRadPerSec);
        } else {
            targetRateRadPerSec = 0.0;   // first loop, or a long pause: no rate yet
        }
        lastTargetRad = targetRad;

        double rate = TRACKING_FF ? targetRateRadPerSec : 0.0;
        double ff = kV * rate;                          // keep up with a moving target
        double error = targetRad - angleRad;
        double power;
        if (Math.abs(error) > Math.toRadians(DEADBAND_DEG)) {
            // damping on the speed difference from the target: brakes as the target stops, doesn't fight tracking
            power = kP * error - kD * (velocityRadPerSec - rate) + kS * Math.signum(error) + ff;
        } else {
            power = ff;                                 // on target: just follow its motion
        }
        power = Range.clip(power, -MAX_POWER, MAX_POWER);
        if (LIMIT_SLOWDOWN) power = limitSlowdown(power);

        atSoftLimit = false;
        if (angleRad >= softMaxRad() && power > 0) {
            power = 0;
            atSoftLimit = true;
        }
        if (angleRad <= softMinRad() && power < 0) {
            power = 0;
            atSoftLimit = true;
        }

        writePower(power);
    }

    /** Slows / brakes power heading toward a wire limit (see LIMIT_SLOWDOWN). */
    private double limitSlowdown(double power) {
        if (power == 0) return 0;
        double toLimit = power > 0 ? softMaxRad() - angleRad : angleRad - softMinRad();   // rad left that way
        double towardSpeed = power > 0 ? velocityRadPerSec : -velocityRadPerSec;          // + = moving that way
        // can't stop in the distance left at this speed: no more power that way (brake mode slows it)
        double decel = Math.toRadians(Math.max(LIMIT_DECEL_DEG_S2, 1.0));
        if (towardSpeed > 0 && towardSpeed * towardSpeed / (2.0 * decel) >= Math.max(toLimit, 0.0)) return 0.0;
        // inside the zone: cap the power, shrinking toward the limit
        double zone = Math.toRadians(LIMIT_SLOW_ZONE_DEG);
        if (zone > 0 && toLimit < zone) {
            double cap = Math.max(LIMIT_CREEP_POWER, MAX_POWER * Math.max(toLimit, 0.0) / zone);
            power = Range.clip(power, -cap, cap);
        }
        return power;
    }

    private void writePower(double power) {
        if (Double.isNaN(lastPower) || Math.abs(power - lastPower) >= POWER_DEADBAND || (power == 0 && lastPower != 0)) {
            turretMotor.setPower(power);
            lastPower = power;
        }
    }

    private static double softMinRad() {
        return ShooterCalculator.turretMinRad();
    }

    private static double softMaxRad() {
        return ShooterCalculator.turretMaxRad();
    }

    public void saveForTeleop() {
        handoffAngleRad = angleRad;
    }

    public boolean atTarget(double toleranceRad) {
        return enabled && Math.abs(targetRad - angleRad) <= toleranceRad;
    }

    public double getAngleRad()         { return angleRad; }
    public double getTargetRad()        { return targetRad; }
    public double getVelocityRadPerSec(){ return velocityRadPerSec; }
    public double getTargetRateRadPerSec() { return targetRateRadPerSec; }
    public boolean isAtSoftLimit()      { return atSoftLimit; }
}