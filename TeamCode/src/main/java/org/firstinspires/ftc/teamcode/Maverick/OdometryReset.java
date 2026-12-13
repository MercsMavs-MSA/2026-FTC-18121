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
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
public class OdometryReset {

    // RED corner pose
    public static double RED_X = 8.3;
    public static double RED_Y = 133.3;
    public static double RED_HEADING_DEG = 270.0;

    // BLUE corner pose (starts as the RED pose turned half a turn about the field center)
    public static double BLUE_X = 135.7;
    public static double BLUE_Y = 10.7;
    public static double BLUE_HEADING_DEG = 90.0;

    private OdometryReset() {}

    public static double x(FieldConstants.Alliance a) {
        return a == FieldConstants.Alliance.RED ? RED_X : BLUE_X;
    }

    public static double y(FieldConstants.Alliance a) {
        return a == FieldConstants.Alliance.RED ? RED_Y : BLUE_Y;
    }

    public static double headingDeg(FieldConstants.Alliance a) {
        return a == FieldConstants.Alliance.RED ? RED_HEADING_DEG : BLUE_HEADING_DEG;
    }

    /** Telemetry text: the robot's pose right now, written as the alliance's numbers to type in. */
    public static String copyLine(FieldConstants.Alliance a, double xIn, double yIn, double headingRad) {
        String p = a == FieldConstants.Alliance.RED ? "RED" : "BLUE";
        double deg = ((Math.toDegrees(headingRad) % 360.0) + 360.0) % 360.0;   // 0..360, like *_HEADING_DEG
        return String.format("%s_X = %.2f   %s_Y = %.2f   %s_HEADING_DEG = %.2f", p, xIn, p, yIn, p, deg);
    }
}
