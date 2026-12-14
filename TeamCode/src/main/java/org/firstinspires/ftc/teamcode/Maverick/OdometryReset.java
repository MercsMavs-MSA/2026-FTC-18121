package org.firstinspires.ftc.teamcode.Maverick;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;

/**
 * The corner odometry reset (TeleOp, driver's D-pad down): push the robot into the bottom corner of OUR
 * alliance's GARDEN, square to the walls, and press D-pad down. x, y and heading are all set to that
 * alliance's pose below.
 *
 * HOW TO SET IT FOR OUR ROBOT (Pedro frame, inches / degrees), once on RED and once on BLUE:
 *  1. Start TeleOp from a known start pose so the odometry is right, drive into the corner, square up.
 *  2. Read the "Corner reset: copy these" telemetry line (it names RED_* or BLUE_* for the alliance picked).
 *  3. Type them into Panels / Dashboard (OdometryReset) to try them right away.
 *  4. Panels edits are lost when the app restarts: copy the final numbers into this file too.
 *
 * TESTING: with RobotSize.SIZE_BASED_POSES the x and y are instead worked out from the robot's real size:
 * the corner's two walls (RED_CORNER_*_WALL) + the bumper distance of the face touching each wall
 * (RobotSize) + RED_CORNER_GAP_*_IN (any space left by a field element in the corner). The heading is
 * still RED_HEADING_DEG. BLUE is the same corner turned half a turn about the field center.
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
public class OdometryReset {

    // SIZE-BASED corner (RobotSize.SIZE_BASED_POSES): the two walls the robot is pushed into, on RED
    public static RobotSize.Wall RED_CORNER_X_WALL = RobotSize.Wall.X_MIN;
    public static RobotSize.Wall RED_CORNER_Y_WALL = RobotSize.Wall.Y_MAX;
    public static double RED_CORNER_GAP_X_IN = 0.0;   // extra space between the bumper and the x wall
    public static double RED_CORNER_GAP_Y_IN = 0.0;   // extra space between the bumper and the y wall

    // RED corner pose (typed-in numbers: used when RobotSize.SIZE_BASED_POSES is false)
    public static double RED_X = 8.3;
    public static double RED_Y = 133.3;
    public static double RED_HEADING_DEG = 270.0;

    // BLUE corner pose (starts as the RED pose turned half a turn about the field center)
    public static double BLUE_X = 135.7;
    public static double BLUE_Y = 10.7;
    public static double BLUE_HEADING_DEG = 90.0;

    private OdometryReset() {}

    public static double x(FieldConstants.Alliance a) {
        if (RobotSize.SIZE_BASED_POSES) {
            double red = sizeBasedRed(RED_CORNER_X_WALL, RED_CORNER_GAP_X_IN);
            return a == FieldConstants.Alliance.RED ? red : 2 * FieldConstants.FIELD_CENTER - red;
        }
        return a == FieldConstants.Alliance.RED ? RED_X : BLUE_X;
    }

    public static double y(FieldConstants.Alliance a) {
        if (RobotSize.SIZE_BASED_POSES) {
            double red = sizeBasedRed(RED_CORNER_Y_WALL, RED_CORNER_GAP_Y_IN);
            return a == FieldConstants.Alliance.RED ? red : 2 * FieldConstants.FIELD_CENTER - red;
        }
        return a == FieldConstants.Alliance.RED ? RED_Y : BLUE_Y;
    }

    public static double headingDeg(FieldConstants.Alliance a) {
        if (RobotSize.SIZE_BASED_POSES) {
            return a == FieldConstants.Alliance.RED ? RED_HEADING_DEG : RED_HEADING_DEG + 180.0;
        }
        return a == FieldConstants.Alliance.RED ? RED_HEADING_DEG : BLUE_HEADING_DEG;
    }

    /** RED: the robot center's coordinate when pushed into this wall at RED_HEADING_DEG, plus the gap. */
    private static double sizeBasedRed(RobotSize.Wall wall, double gapIn) {
        return RobotSize.againstWall(wall, RED_HEADING_DEG) - wall.sign() * gapIn;
    }

    /** Telemetry text: the robot's pose right now, written as the alliance's numbers to type in. */
    public static String copyLine(FieldConstants.Alliance a, double xIn, double yIn, double headingRad) {
        String p = a == FieldConstants.Alliance.RED ? "RED" : "BLUE";
        double deg = ((Math.toDegrees(headingRad) % 360.0) + 360.0) % 360.0;   // 0..360, like *_HEADING_DEG
        return String.format("%s_X = %.2f   %s_Y = %.2f   %s_HEADING_DEG = %.2f", p, xIn, p, yIn, p, deg);
    }
}
