package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Shooter;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * Where the turret must point to hit the target, from the robot pose, and the shot-map flywheel speed for
 * that distance. Shooter.USE_SHOT_MAP picks the shot map or the two constant speeds (CLOSE_RPM / FAR_RPM).
 */
@Configurable   // Panels: the shot map modifiers below show up under Configurables
@Config         // FTC Dashboard: same
public class ShooterCalculator {
    // ===== Turret position on the robot (inches from the robot's center) =====
    public static double TURRET_OFFSET_FORWARD_IN = -2.71;
    public static double TURRET_OFFSET_LEFT_IN = 0.0;

    // ===== TURRET TRAVEL: the wire limits. All editable live in Panels / Dashboard. =====
    // Turret angle 0 = where it is zeroed at INIT (home). TURRET_ZERO_OFFSET_DEG = 180 means the shooter
    // points straight BACK at 0, so turret 180 = straight forward and 0..360 = 180 deg each way from forward.
    // The turret aims by the SHORTEST turn from where it is now, but only to angles inside MIN..MAX: it
    // never goes past a limit, so the wires can't be pulled. When the goal moves past a limit, the only
    // aim inside the limits is almost a full turn the other way, and it takes that (it can't go through).
    public static double TURRET_MIN_DEG = 0.0;
    public static double TURRET_MAX_DEG = 360.0;
    public static double TURRET_ZERO_OFFSET_DEG = 180.0;
    // A goal up to this far past a limit is aimed at from the limit itself (still inside the CELL opening),
    // instead of swinging the long way round.
    public static double LIMIT_TOLERANCE_DEG = 1.766;

    // ===== Target size, for the aim tolerance =====
    public static double TARGET_HALF_WIDTH_IN = 10.0;
    public static double BALL_RADIUS_IN = 1.4;

    public static double turretMinRad()        { return Math.toRadians(TURRET_MIN_DEG); }
    public static double turretMaxRad()        { return Math.toRadians(TURRET_MAX_DEG); }
    public static double turretZeroOffsetRad() { return Math.toRadians(TURRET_ZERO_OFFSET_DEG); }
    public static double limitToleranceRad()   { return Math.toRadians(LIMIT_TOLERANCE_DEG); }

    // ===== SHOT MAP MODIFIERS: rpm taken off each band of the shot map. Editable live in Panels
    //       (Configurables) and FTC Dashboard; a change takes effect on the next loop. =====
    public static double MinusCloseShotMap = 265;     // rows 24-48 in
    public static double MinusMedShotMap = 160;    // rows 60-96 in
    public static double MinusFarShotMap = 110;    // rows 108-132 in

    // ===== TURRET ANGLE BIASES, TELEOP ONLY (degrees, + = aim more LEFT / CCW, - = more RIGHT) =====
    // One per band, same bands as the rpm modifiers above. Blended smoothly between rows, so there's no
    // jump at a band edge. Only used when Shooter.useTeleopAngleBias is true, which only TeleOp
    // (Robot.java) sets: the autos have their own trims. Editable live in Panels / Dashboard.
    public static double AngleCloseShotMap = 0.0;   // rows 24-48 in
    public static double AngleMedShotMap = 1;     // rows 60-96 in
    public static double AngleFarShotMap = 1;     // rows 108-132 in

    // ===== TOP CLOSE RPM TRIM, TELEOP ONLY =====
    // TeleOp was overshooting from close range on the TOP only (the bottom is right). This rpm is added to the
    // close rows (24-48 in) when TeleOp is aiming at the top CELL (cell B: the top for red, mirrored for blue),
    // fading to 0 by the 60 in row. Negative = less rpm. Editable live in Panels / Dashboard.
    public static double TopCloseRpmTrim = 20;

    /** TeleOp top-close rpm trim for this distance (rpm), blended between rows like the shot map. */
    public static double topCloseTrimRpm(double distanceIn) {
        double[][] t = new double[SHOT_TABLE.length][2];
        for (int i = 0; i < SHOT_TABLE.length; i++) {
            t[i][0] = SHOT_TABLE[i][0];
            t[i][1] = (int) SHOT_TABLE[i][2] == 0 ? TopCloseRpmTrim : 0.0;
        }
        return rpmAt(t, distanceIn);
    }

    /** The TeleOp turret angle bias for this distance, radians (+ = left / CCW), blended between rows. */
    public static double angleBiasRad(double distanceIn) {
        double[][] t = new double[SHOT_TABLE.length][2];
        for (int i = 0; i < SHOT_TABLE.length; i++) {
            int band = (int) SHOT_TABLE[i][2];
            t[i][0] = SHOT_TABLE[i][0];
            t[i][1] = band == 0 ? AngleCloseShotMap : band == 1 ? AngleMedShotMap : AngleFarShotMap;
        }
        return Math.toRadians(rpmAt(t, distanceIn));   // same row interpolation as the rpm
    }

    // ===== SHOT MAP: { distance to the target (in), BASE flywheel speed (TRUE wheel rpm), band } =====
    // band: 0 = close (minus MinusCloseShotMap), 1 = medium (MinusMedShotMap), 2 = far (MinusFarShotMap).
    // Linear interpolation between rows; below the first row / above the last, the end value is used.
    // Rows must be in order of distance. Keep speeds under Flywheel.MAX_RPM (4000).
    // Tune each row with ShotCalibration (telemetry "Distance" shows the distance to use).
    public static final double[][] SHOT_TABLE = {
            {  24, 3150, 0 },
            {  36, 3250, 0 },
            {  48, 3300, 0 },
            {  60, 3400, 1 },
            {  72, 3500, 1 },
            {  84, 3600, 1 },
            {  96, 3675, 1 },
            { 108, 3775, 2 },
            { 120, 3900, 2 },
            { 132, 4065, 2 },
    };

    /** The shot map with the CURRENT modifiers applied: { distance, rpm } rows. */
    public static double[][] shotTable() {
        double[][] t = new double[SHOT_TABLE.length][2];
        for (int i = 0; i < SHOT_TABLE.length; i++) {
            int band = (int) SHOT_TABLE[i][2];
            double minus = band == 0 ? MinusCloseShotMap : band == 1 ? MinusMedShotMap : MinusFarShotMap;
            t[i][0] = SHOT_TABLE[i][0];
            t[i][1] = SHOT_TABLE[i][1] - minus;
        }
        return t;
    }

    public ShooterCalculator() {}

    public static ShotSolution solve(double robotX, double robotY, double robotHeadingRad, double targetX, double targetY,
                                     double turretAngleNowRad, double aimTrimRad) {
        return compute(robotX, robotY, robotHeadingRad, targetX, targetY, turretAngleNowRad, aimTrimRad,
                TURRET_OFFSET_FORWARD_IN, TURRET_OFFSET_LEFT_IN, turretMinRad(), turretMaxRad(),
                turretZeroOffsetRad(), TARGET_HALF_WIDTH_IN, BALL_RADIUS_IN);
    }

    /** Old signature (with a rpm trim), kept so older OpModes such as ShotCalibration still compile. The rpm trim is ignored. */
    public static ShotSolution solve(double robotX, double robotY, double robotHeadingRad, double targetX, double targetY,
                                     double turretAngleNowRad, double aimTrimRad, double rpmTrimIgnored) {
        return solve(robotX, robotY, robotHeadingRad, targetX, targetY, turretAngleNowRad, aimTrimRad);
    }

    static ShotSolution compute(double robotX, double robotY, double robotHeadingRad, double targetX, double targetY, double turretAngleNowRad, double aimTrimRad, double offForwardIn, double offLeftIn, double minRad, double maxRad, double zeroOffsetRad, double halfWidthIn, double ballRadiusIn) {
        // Turret pivot in the field frame: rotate the robot-frame offset by the heading.
        double cos = Math.cos(robotHeadingRad);
        double sin = Math.sin(robotHeadingRad);
        double turretX = robotX + offForwardIn * cos - offLeftIn * sin;
        double turretY = robotY + offForwardIn * sin + offLeftIn * cos;

        double dx = targetX - turretX;
        double dy = targetY - turretY;
        double distance = Math.hypot(dx, dy);
        double fieldAngle = Math.atan2(dy, dx);

        // Where the turret should point, relative to the robot, within one turn. aimTrimRad holds EVERY
        // offset (vision, biases, trims, turning lead), so the limit check below is on the real setpoint.
        double desired = wrap(fieldAngle - robotHeadingRad - zeroOffsetRad + aimTrimRad);

        // The same direction repeats every full turn. Of the copies inside the travel limits, take the one
        // closest to where the turret is now: the shortest turn that never crosses a limit.
        double tol = limitToleranceRad();
        double best = Double.NaN;
        for (int k = -3; k <= 3; k++) {
            double c = desired + k * 2.0 * Math.PI;
            if (c >= minRad - tol && c <= maxRad + tol && (Double.isNaN(best) || Math.abs(c - turretAngleNowRad) < Math.abs(best - turretAngleNowRad))) {
                best = c;
            }
        }
        boolean reachable = !Double.isNaN(best);
        if (!reachable) best = desired;
        best = Math.max(minRad, Math.min(maxRad, best));

        // How far off the aim can be and still go in: the opening's half width minus the ball radius.
        double tolerance = Math.atan2(Math.max(0.0, halfWidthIn - ballRadiusIn), Math.max(distance, 1.0));

        double rpm = rpmAt(shotTable(), distance);   // modifiers read live every loop
        boolean inTableRange = SHOT_TABLE.length > 0
                && distance >= SHOT_TABLE[0][0] && distance <= SHOT_TABLE[SHOT_TABLE.length - 1][0];

        return new ShotSolution(best, fieldAngle, distance, rpm, tolerance, reachable, inTableRange);
    }

    /** Shot map interpolation: flywheel rpm for this distance. */
    public static double rpmAt(double[][] table, double d) {
        if (table.length == 0) return 0.0;
        if (d <= table[0][0]) return table[0][1];
        double[] last = table[table.length - 1];
        if (d >= last[0]) return last[1];
        for (int i = 0; i < table.length - 1; i++) {
            double[] a = table[i];
            double[] b = table[i + 1];
            if (d >= a[0] && d <= b[0]) {
                return a[1] + (d - a[0]) / (b[0] - a[0]) * (b[1] - a[1]);
            }
        }
        return last[1];
    }

    static double wrap(double a) {
        return a - 2.0 * Math.PI * Math.floor((a + Math.PI) / (2.0 * Math.PI));
    }

    public static boolean isAimed(ShotSolution s, double turretAngleNowRad) {
        return s.reachable && Math.abs(turretAngleNowRad - s.turretAngleRad) <= s.aimToleranceRad;
    }

    public static final class ShotSolution {
        public final double turretAngleRad;
        public final double fieldAngleRad;
        public final double distanceIn;
        public final double rpm;              // shot map speed for distanceIn (true wheel rpm)
        public final double aimToleranceRad;
        public final boolean reachable;
        public final boolean inTableRange;    // false: distance is outside the shot map, the end row's speed is used

        ShotSolution(double turretAngleRad, double fieldAngleRad, double distanceIn, double rpm,
                     double aimToleranceRad, boolean reachable, boolean inTableRange) {
            this.turretAngleRad = turretAngleRad;
            this.fieldAngleRad = fieldAngleRad;
            this.distanceIn = distanceIn;
            this.rpm = rpm;
            this.aimToleranceRad = aimToleranceRad;
            this.reachable = reachable;
            this.inTableRange = inTableRange;
        }
        public boolean valid() {
            return reachable;
        }
    }
}