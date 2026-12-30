package org.firstinspires.ftc.teamcode.Maverick;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * TESTING: Maverick's real size, so the odometry is based on THIS robot, not an 18 in square one.
 *
 * Every distance is measured from the ROBOT CENTER: the middle of the 4 mecanum wheels, which is the point
 * the robot spins about and the point the odometry (Pinpoint / Pedro) reports. Numbers taken from the CAD
 * ("Maverick Full Assembly.step"); tune them on the real robot.
 *
 * Used for:
 *   - the odometry pod offsets (pedro/Constants: the Pinpoint's X / Y pod positions), when USE_POD_OFFSETS
 *   - start poses against a wall (autos, TeleOp test start) and the D-pad down corner reset, when SIZE_BASED_POSES
 *   - the wall-touch odometry fix (WallOdometryFix)
 *   - the robot outline on the Panels field
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
public class RobotSize {

    // ===== Bumper distances: robot center -> outer edge (inches) =====
    public static double FRONT_IN = 8.225;            // intake funnels (flower arm UP)
    public static double FRONT_ARM_DOWN_IN = 12.149;  // flower arm DOWN (lying forward)
    public static double BACK_IN = 7.457;             // back plate
    public static double LEFT_IN = 6.982;             // outer drive plate
    public static double RIGHT_IN = 6.982;            // outer drive plate

    // ===== Odometry pods (inches from the robot center), Pinpoint convention =====
    // X pod = the one that measures FORWARD motion: how far LEFT of center it is (left = +).
    // Y pod = the one that measures SIDEWAYS motion: how far FORWARD of center it is (forward = +).
    // The CAD has the X pod 3.764 in left and the Y pod 3.240 in BEHIND center.
    // Old values (before this): X 2.9461084200641303, Y -2.3304221386045922.
    public static boolean USE_POD_OFFSETS = true;     // false = the old values in pedro/Constants
    public static double X_POD_LEFT_IN = 3.764;
    public static double Y_POD_FORWARD_IN = -3.240;
    // Pod resolution (encoder ticks per mm of pod travel, both pods). 0 = the goBILDA 4-bar pod default
    // (GOBILDA_4_BAR_TICKS_PER_MM). Set from the tuning OpMode's distance test if the pods count short / long.
    public static double POD_TICKS_PER_MM = 0.0;
    public static final double GOBILDA_4_BAR_TICKS_PER_MM = 19.89436789;

    /** The pod resolution in use (ticks per mm). */
    public static double podTicksPerMm() {
        return POD_TICKS_PER_MM > 0 ? POD_TICKS_PER_MM : GOBILDA_4_BAR_TICKS_PER_MM;
    }

    // ===== Poses against the walls =====
    // true = the wall-side coordinate of each start pose and of the corner reset is worked out from the size
    // above (wall + bumper distance). false = the old typed-in numbers.
    public static boolean SIZE_BASED_POSES = true;
    // Where the field walls are, Pedro frame (inches). The field is DRAWN 144 x 144, but the real walls are
    // 141.3 in apart, centered on 72 (FieldConstants). MEASURE yours: wall to wall = W, then MIN = 72 - W / 2 and
    // MAX = 72 + W / 2. (Before: 0 and 144, which put every wall-based pose 1.35 in off.)
    public static double WALL_MIN_IN = 1.35;
    public static double WALL_MAX_IN = 142.65;

    /** A field wall: which coordinate it fixes and which way is "into the wall" (outward from the field). */
    public enum Wall {
        X_MIN(true, 180),   // x = WALL_MIN_IN (red wall)
        X_MAX(true, 0),     // x = WALL_MAX_IN (blue wall)
        Y_MIN(false, 270),  // y = WALL_MIN_IN (audience side)
        Y_MAX(false, 90);   // y = WALL_MAX_IN

        public final boolean isX;          // true: the wall fixes x, false: y
        public final double outwardDeg;    // field direction pointing out through the wall

        Wall(boolean isX, double outwardDeg) { this.isX = isX; this.outwardDeg = outwardDeg; }

        public double position() {
            return (outwardDeg == 180 || outwardDeg == 270) ? WALL_MIN_IN : WALL_MAX_IN;
        }

        /** +1 if the wall is on the high side (x / y = WALL_MAX_IN), -1 on the low side. */
        public double sign() {
            return (outwardDeg == 0 || outwardDeg == 90) ? 1.0 : -1.0;
        }
    }

    /** Robot faces, by their direction relative to the robot's heading. */
    public enum Face { FRONT, LEFT, BACK, RIGHT }

    /** Which face points (closest to) this field direction when the robot has this heading. */
    public static Face faceToward(double fieldDirDeg, double headingDeg) {
        double rel = wrap360(fieldDirDeg - headingDeg);
        int q = (int) Math.round(rel / 90.0) % 4;
        return Face.values()[q];
    }

    /** How far off square (degrees, 0..45) that face is from pointing exactly at fieldDirDeg. */
    public static double offSquareDeg(double fieldDirDeg, double headingDeg) {
        double rel = wrap360(fieldDirDeg - headingDeg);
        return Math.abs(rel - 90.0 * Math.round(rel / 90.0));
    }

    /** Robot center -> that face's edge (inches). flowerArmDown: the front reaches FRONT_ARM_DOWN_IN. */
    public static double distance(Face f, boolean flowerArmDown) {
        switch (f) {
            case FRONT: return flowerArmDown ? FRONT_ARM_DOWN_IN : FRONT_IN;
            case LEFT:  return LEFT_IN;
            case BACK:  return BACK_IN;
            default:    return RIGHT_IN;
        }
    }

    /**
     * The robot center's x (X_* walls) or y (Y_* walls) when the robot, at this heading, is pressed flat
     * against that wall (flower arm up).
     */
    public static double againstWall(Wall wall, double headingDeg) {
        Face face = faceToward(wall.outwardDeg, headingDeg);
        return wall.position() - wall.sign() * distance(face, false);
    }

    /** Farthest corner from the center (inches): the robot's turning circle. */
    public static double cornerRadiusIn() {
        return Math.hypot(Math.max(FRONT_IN, BACK_IN), Math.max(LEFT_IN, RIGHT_IN));
    }

    static double wrap360(double deg) {
        double d = deg % 360.0;
        return d < 0 ? d + 360.0 : d;
    }
}
