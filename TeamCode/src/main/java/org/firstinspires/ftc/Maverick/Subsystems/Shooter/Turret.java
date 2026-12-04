package org.firstinspires.ftc.Maverick.Subsystems.Shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class Turret {

    // 200/48 ratio
    // CUSTOM PID VERSION

    public static double TICKS_PER_TURRET_REV = 103.8 * 200.0 / 48.0;
    public static double kP = 1.5;   // power per radian of error, placeholder
    public static double kD = 0.05;  // power per rad/s of turret speed, placeholder
    public static double kS = 0.04;  // minimum power to overcome friction, placeholder
    public static double MAX_POWER = 0.8;
    // Within this of the target the turret stops pushing. 1 tick of the encoder is 0.83 deg, so don't go below ~1.
    public static double DEADBAND_DEG = 1.0;
    // INTEGRAL: if kP + kS alone can't overcome friction near the target, the turret would sit a few
    // degrees off forever. kI builds extra power the longer it sits outside the deadband, until it moves.
    // Set kI = 0 (and DEADBAND_DEG = 2) to go back to the old behavior.
    public static double kI = 4.0;             // power per (radian * second) of error
    public static double I_ZONE_DEG = 10.0;    // only build it this close to the target (not during big swings)
    public static double MAX_I_POWER = 0.15;   // never more than this much power from the integral
    public static double POWER_DEADBAND = 0.01;

    // Turret angle saved at the end of auto. TeleOp uses it ONCE (like Drive.handoffPose); otherwise the
    // turret must be at its zero stop when START is pressed.
    public static double handoffAngleRad = 0.0;
    public static boolean handoffValid = false;

    private final DcMotorEx turretMotor;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double integral = 0;   // radian-seconds of error

    private double offsetTicks = 0;
    private double targetRad = 0;
    private double angleRad = 0;
    private double velocityRadPerSec = 0;
    private double lastPower = Double.NaN;
    private boolean enabled = false;
    private boolean atSoftLimit = false;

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
        integral = 0;
    }

    /**
     * TeleOp START: the angle the turret is at now. The angle the auto saved if an auto just ran
     * (used once, so a second TeleOp run doesn't reuse it), otherwise 0, its zero stop.
     */
    public static double takeHandoffAngle() {
        if (!handoffValid) return 0.0;
        handoffValid = false;
        return handoffAngleRad;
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
        double dt = Math.min(loopTimer.seconds(), 0.1);   // a long pause (INIT, a stall) must not dump in a big integral
        loopTimer.reset();

        if (!enabled) {
            integral = 0;
            writePower(0);
            return;
        }

        double error = targetRad - angleRad;
        double power = 0;
        if (Math.abs(error) > Math.toRadians(DEADBAND_DEG)) {
            // Integral: only near the target, starts over when the error changes side (so it can't push it past).
            if (Math.abs(error) > Math.toRadians(I_ZONE_DEG) || Math.signum(error) != Math.signum(integral)) integral = 0;
            if (Math.abs(error) <= Math.toRadians(I_ZONE_DEG)) integral += error * dt;
            double iMax = kI > 0 ? MAX_I_POWER / kI : 0;
            integral = Range.clip(integral, -iMax, iMax);
            power = kP * error - kD * velocityRadPerSec + kS * Math.signum(error) + kI * integral;
        } else {
            integral = 0;   // on target: stop pushing
        }
        power = Range.clip(power, -MAX_POWER, MAX_POWER);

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

    private void writePower(double power) {
        if (Double.isNaN(lastPower) || Math.abs(power - lastPower) >= POWER_DEADBAND || (power == 0 && lastPower != 0)) {
            turretMotor.setPower(power);
            lastPower = power;
        }
    }

    private static double softMinRad() {
        return ShooterCalculator.TURRET_MIN_RAD;
    }

    private static double softMaxRad() {
        return ShooterCalculator.TURRET_MAX_RAD;
    }

    public void saveForTeleop() {
        handoffAngleRad = angleRad;
        handoffValid = true;
    }

    public boolean atTarget(double toleranceRad) {
        return enabled && Math.abs(targetRad - angleRad) <= toleranceRad;
    }

    public double getAngleRad()         { return angleRad; }
    public double getTargetRad()        { return targetRad; }
    public double getVelocityRadPerSec(){ return velocityRadPerSec; }
    public boolean isAtSoftLimit()      { return atSoftLimit; }
}