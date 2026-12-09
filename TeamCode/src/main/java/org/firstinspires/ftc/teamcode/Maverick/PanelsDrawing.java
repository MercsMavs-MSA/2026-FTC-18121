package org.firstinspires.ftc.teamcode.Maverick;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;

/**
 * Draws the robot on the Panels Field widget (Pedro coordinates, inches). Shared by the autos and TeleOp.
 *   robot:   circle with a line showing which way the robot faces
 *   turret:  line showing where the shooter points
 *   target:  the HIVE aim point
 *   trail:   where the robot has been
 * Call init() once (INIT), then draw(...) once per loop.
 */
public final class PanelsDrawing {

    public static double ROBOT_RADIUS_IN = 8.0;     // 16 in robot
    public static double TURRET_LINE_IN = 24.0;     // length of the turret aim line
    public static int TRAIL_POINTS = 150;           // how many past poses to keep
    public static double TRAIL_STEP_IN = 1.0;       // only add a trail point after moving this far

    private static final FieldManager field = PanelsField.INSTANCE.getField();
    private static final double[] trailX = new double[Math.max(2, TRAIL_POINTS)];
    private static final double[] trailY = new double[Math.max(2, TRAIL_POINTS)];
    private static int trailCount = 0, trailHead = 0;

    private PanelsDrawing() {}

    /** Use Pedro's field layout and clear the trail. Call once in INIT. */
    public static void init() {
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        trailCount = 0;
        trailHead = 0;
    }

    /**
     * Draw everything and send it to Panels.
     * @param turretFieldRad  shooter direction on the field (radians), or NaN to skip the turret line
     * @param targetX         aim point, or NaN to skip it
     */
    public static void draw(double x, double y, double headingRad, double turretFieldRad,
                            double targetX, double targetY) {
        addTrail(x, y);

        // trail
        field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), "#4CAF50", 0.75);
        int n = Math.min(trailCount, trailX.length);
        for (int i = 1; i < n; i++) {
            int a = Math.floorMod(trailHead - n + i - 1, trailX.length);
            int b = Math.floorMod(trailHead - n + i, trailX.length);
            field.moveCursor(trailX[a], trailY[a]);
            field.line(trailX[b], trailY[b]);
        }

        // aim target
        if (!Double.isNaN(targetX) && !Double.isNaN(targetY)) {
            field.setStyle("#FFC107", "#FFC107", 0.5);
            field.moveCursor(targetX, targetY);
            field.circle(2.0);
        }

        // turret aim line
        if (!Double.isNaN(turretFieldRad)) {
            field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), "#FFC107", 1.0);
            field.moveCursor(x, y);
            field.line(x + TURRET_LINE_IN * Math.cos(turretFieldRad), y + TURRET_LINE_IN * Math.sin(turretFieldRad));
        }

        // robot + heading
        field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), "#3F51B5", 1.0);
        field.moveCursor(x, y);
        field.circle(ROBOT_RADIUS_IN);
        field.moveCursor(x, y);
        field.line(x + ROBOT_RADIUS_IN * Math.cos(headingRad), y + ROBOT_RADIUS_IN * Math.sin(headingRad));

        field.update();
    }

    private static void addTrail(double x, double y) {
        if (trailCount > 0) {
            int last = Math.floorMod(trailHead - 1, trailX.length);
            if (Math.hypot(x - trailX[last], y - trailY[last]) < TRAIL_STEP_IN) return;
        }
        trailX[trailHead] = x;
        trailY[trailHead] = y;
        trailHead = (trailHead + 1) % trailX.length;
        trailCount++;
    }
}
