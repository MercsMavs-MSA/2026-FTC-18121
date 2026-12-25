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
    public static double MAX_TRACK_RATE = 15.0;        // rad/s; a target faster than this is a jump (vision step,
                                                       // shortest-turn flip), not motion: ignored. Only used when
                                                       // the Shooter gives no goal speed (see SPIN_COMP).

    // ===== KEEPING UP WITH THE ROBOT SPINNING (SPIN_COMP) =====
    // The faster the robot spins, the faster the turret has to spin the other way to stay on the goal. With
    // SPIN_COMP the Shooter works out how fast the goal is moving for the turret every loop, straight from the
    // robot's turn rate (the Pinpoint's IMU, no lag) and its driving speed, and the turret is driven at that
    // speed on top of its aiming:
    //  - the smooth aim's speed limit (AIM_MAX_SPEED_DEG_S) only limits CATCHING UP to the goal, not following
    //    it, so a fast spin is never capped at the slow aim speed (that was why it fell behind and lost the goal);
    //  - the goal speed is also used to aim SPIN_LEAD_S ahead, to make up for the loop / motor delay;
    //  - with SPIN_VOLTAGE_COMP the feedforward (kV, kS) is scaled up as the battery drops, so the turret still
    //    reaches the speed it needs on a tired battery.
    // Turret still falls behind a fast spin -> raise SPIN_LEAD_S a little (or kV); runs ahead -> lower them.
    public static boolean SPIN_COMP = true;
    public static double SPIN_LEAD_S = 0.03;
    public static boolean SPIN_VOLTAGE_COMP = true;
    public static double SPIN_COMP_REF_VOLTS = 12.0;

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

    // ===== SLOW, SMOOTH AIM (aimProfile, TeleOp sets it from Robot.SLOW_AIM_TELEOP) =====
    // Instead of driving straight at a new target (a snap), the turret follows a moving setpoint that speeds up
    // at AIM_ACCEL_DEG_S2, cruises at AIM_MAX_SPEED_DEG_S at most, and slows down to arrive exactly on the goal
    // with no overshoot. When the goal itself moves (robot driving / turning) the setpoint moves with it, so
    // it stays on target. AIM_DEADBAND_DEG (tighter than DEADBAND_DEG) is used with it, for accuracy.
    // Slower / smoother -> lower the speed or acceleration. Turret buzzes when still -> raise AIM_DEADBAND_DEG.
    public static double AIM_MAX_SPEED_DEG_S = 180.0;
    public static double AIM_ACCEL_DEG_S2 = 720.0;
    public static double AIM_DEADBAND_DEG = 1.0;
    // SIDE SWITCH (the wire limits): when the goal passes a wire limit, the aim flips to the same direction on
    // the other side (almost a full turn the other way, so the wires never wrap past the limit). That flip
    // is a jump of the goal of more than SIDE_SWITCH_DEG in one loop: it's done as a FAST snap (full power,
    // like before), then the smooth aim takes over again once the turret is within SNAP_DONE_DEG of the goal.
    public static boolean FAST_SIDE_SWITCH = true;
    public static double SIDE_SWITCH_DEG = 90.0;
    public static double SNAP_DONE_DEG = 10.0;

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
    public boolean aimProfile = false;           // slow, smooth aim (see AIM_*); not static: TeleOp only
    private double profileRad = Double.NaN;      // the profiled setpoint (NaN = start from the turret's angle)
    private double profileVel = 0.0;             // its speed, rad/s
    private double lastFollow = 0.0;             // the goal speed the profile followed last loop
    private boolean sideSwitching = false;       // a fast snap to the other side of the wire limits is running
    private double goalRateRadPerSec = Double.NaN; // goal speed from the Shooter (SPIN_COMP); NaN = not given
    private double batteryVolts = Double.NaN;    // for SPIN_VOLTAGE_COMP; NaN = unknown (no scaling)
    private double rateUsedRadPerSec = 0.0;      // goal speed used this loop (telemetry)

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
        profileRad = Double.NaN;   // the smooth aim restarts from the new angle
    }

    public void setTargetAngle(double rad) {
        targetRad = Range.clip(rad, softMinRad(), softMaxRad());
        enabled = true;
    }

    /**
     * How fast the goal is moving for the turret this loop, rad/s (from the robot's turn rate and driving
     * speed). NaN = not known: the turret works it out from how its target changes (slower to react).
     */
    public void setGoalRate(double radPerSec) {
        goalRateRadPerSec = radPerSec;
    }

    /** Battery voltage, for SPIN_VOLTAGE_COMP. */
    public void setBatteryVolts(double volts) {
        batteryVolts = volts;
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
            profileRad = Double.NaN;
            sideSwitching = false;
            writePower(0);
            return;
        }

        // wire side switch: the goal jumped to the other side of the limits this loop -> fast snap there
        if (FAST_SIDE_SWITCH && aimProfile && !Double.isNaN(lastTargetRad)
                && Math.abs(targetRad - lastTargetRad) > Math.toRadians(SIDE_SWITCH_DEG)) {
            sideSwitching = true;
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

        // the goal's speed: from the Shooter (robot spin + driving, no lag) when given, else the estimate above
        boolean spinComp = SPIN_COMP && !Double.isNaN(goalRateRadPerSec);
        double goalRate = spinComp ? goalRateRadPerSec : targetRateRadPerSec;
        rateUsedRadPerSec = goalRate;
        // aim a little ahead along the goal's motion, to make up for the loop / motor delay
        double goal = spinComp ? Range.clip(targetRad + goalRate * Math.max(SPIN_LEAD_S, 0.0), softMinRad(), softMaxRad())
                : targetRad;

        // what the turret drives to this loop: the goal itself, or the smooth profiled setpoint
        double setpoint = goal;
        double rate = TRACKING_FF ? goalRate : 0.0;
        double deadband = DEADBAND_DEG;
        if (aimProfile && sideSwitching && Math.abs(goal - angleRad) < Math.toRadians(SNAP_DONE_DEG)) {
            sideSwitching = false;   // arrived on the other side: smooth aim again, starting from here,
            profileRad = Double.NaN; // moving as the turret is now (so a fast spin isn't dropped to 0)
        }
        if (aimProfile && !sideSwitching) {
            updateProfile(dt, goal, goalRate);
            setpoint = profileRad;
            rate = TRACKING_FF ? profileVel : 0.0;
            deadband = AIM_DEADBAND_DEG;
        } else {
            // plain (fast) aim: no profile, or a side switch snap (straight at the goal, full speed)
            profileRad = Double.NaN;
            if (!aimProfile) sideSwitching = false;
        }
        // tired battery: the same power gives less speed, so scale the feedforward up (SPIN_VOLTAGE_COMP)
        double volt = (SPIN_VOLTAGE_COMP && batteryVolts > 6.0)
                ? Range.clip(SPIN_COMP_REF_VOLTS / batteryVolts, 0.8, 1.5) : 1.0;
        double ff = kV * rate * volt;                   // keep up with a moving target
        double error = setpoint - angleRad;
        double power;
        if (Math.abs(error) > Math.toRadians(deadband)) {
            // damping on the speed difference from the target: brakes as the target stops, doesn't fight tracking
            power = kP * error - kD * (velocityRadPerSec - rate) + kS * volt * Math.signum(error) + ff;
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

    /**
     * Moves the profiled setpoint toward the goal: the speed it wants is the goal's own speed (robot spinning /
     * driving, NOT limited) plus a catch-up speed that shrinks as it gets close (so it can stop exactly there
     * at AIM_ACCEL_DEG_S2), the catch-up capped at AIM_MAX_SPEED_DEG_S. So the turret aims slowly onto the
     * goal but follows a fast spin at full speed. The change in speed is limited to AIM_ACCEL_DEG_S2 plus
     * whatever the goal's own speed changed by (a sudden spin is followed at once).
     */
    private void updateProfile(double dt, double goal, double goalRate) {
        double vMax = Math.toRadians(Math.max(AIM_MAX_SPEED_DEG_S, 1.0));
        double acc = Math.toRadians(Math.max(AIM_ACCEL_DEG_S2, 1.0));
        double top = Math.max(MAX_POWER / Math.max(kV, 1e-3), vMax);   // the turret's own top speed, rad/s
        double follow = Range.clip(goalRate, -top, top);
        if (Double.isNaN(profileRad) || dt <= 0 || dt > 0.2) {
            // start from where the turret really is, moving as it is
            if (Double.isNaN(profileRad)) {
                profileRad = angleRad;
                profileVel = Range.clip(velocityRadPerSec, -top, top);
            }
            lastFollow = follow;
            return;
        }
        // the goal's own speed change is followed straight away; only the catch-up part is acceleration-limited
        profileVel += follow - lastFollow;
        lastFollow = follow;
        double err = goal - profileRad;
        double catchUp = Math.signum(err) * Math.min(vMax, Math.sqrt(2.0 * acc * Math.abs(err)));
        double want = Range.clip(follow + catchUp, -top, top);
        profileVel += Range.clip(want - profileVel, -acc * dt, acc * dt);
        double next = profileRad + profileVel * dt;
        // arrived (stepped over the goal): sit on it, moving with it
        if ((err > 0 && next >= goal) || (err < 0 && next <= goal) || err == 0) {
            next = goal;
            profileVel = follow;
        }
        profileRad = Range.clip(next, softMinRad(), softMaxRad());
    }

    /** The setpoint the turret is driving to this loop (the profiled one with aimProfile on). */
    public double getAimSetpointRad() { return aimProfile && !Double.isNaN(profileRad) ? profileRad : targetRad; }

    /** True while a fast snap to the other side of the wire limits is running (smooth aim off for it). */
    public boolean isSideSwitching() { return sideSwitching; }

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
    public double getTargetRateRadPerSec() { return rateUsedRadPerSec; }
    /** True when this loop's goal speed came from the Shooter (robot turn rate + driving), not the estimate. */
    public boolean isSpinCompActive() { return SPIN_COMP && !Double.isNaN(goalRateRadPerSec); }
    public boolean isAtSoftLimit()      { return atSoftLimit; }
}