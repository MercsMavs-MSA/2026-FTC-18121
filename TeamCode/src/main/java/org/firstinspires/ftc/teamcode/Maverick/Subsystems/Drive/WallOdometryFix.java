package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Maverick.FieldConstants;
import org.firstinspires.ftc.teamcode.Maverick.RobotSize;
import org.firstinspires.ftc.teamcode.Maverick.ShootingSpots;

/**
 * TESTING: wall-touch odometry fix (TeleOp). When the driver pushes the robot flat against a field wall,
 * the robot center's distance from that wall is known exactly (RobotSize bumper distance) and so is the
 * heading (a multiple of 90 deg). Only that coordinate and the heading are corrected; the coordinate ALONG
 * the wall is left alone. Pushed into a corner, both walls count, so x, y and heading are all corrected.
 *
 * A wall touch counts only when, for STILL_TIME_S in a row:
 *   - odometry puts the robot within MAX_FIX_IN of touching that wall, square to it within SQUARE_DEG
 *   - the left stick pushes INTO the wall (at least PUSH_STICK, within PUSH_MAX_ANGLE_DEG of straight in)
 *   - the right stick (turning) is under TURN_STICK_MAX, and the robot is still (under STILL_SPEED_IN_S)
 *   - the touching face isn't the front while the flower arm is down / blocking (it reaches further)
 *   - no flower sits on that stretch of wall (SKIP_NEAR_FLOWERS, boxes from ShootingSpots)
 * It fixes once per touch: back off the wall (or let go of the stick) before it can fix again.
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
public class WallOdometryFix {

    public static boolean ENABLED = true;
    public static boolean FIX_HEADING = true;          // also snap the heading to the wall
    public static double SQUARE_DEG = 8.0;             // the face must be this square to the wall
    public static double PUSH_STICK = 0.4;             // left stick at least this far...
    public static double PUSH_MAX_ANGLE_DEG = 50.0;    // ...pointing this close to straight into the wall
    public static double TURN_STICK_MAX = 0.15;        // turning stick must be under this
    public static double STILL_SPEED_IN_S = 1.0;       // robot speed (odometry) must be under this...
    public static double STILL_TIME_S = 0.3;           // ...for this long, with everything above true
    public static double MIN_FIX_IN = 0.3;             // smaller errors than these aren't worth a write
    public static double MIN_FIX_DEG = 0.5;
    public static double MAX_FIX_IN = 6.0;             // bigger "errors" mean it's not really the wall
    public static double MAX_FIX_DEG = 10.0;           //   (a ball / robot in the way): ignored
    public static boolean SKIP_NEAR_FLOWERS = true;
    public static double FLOWER_MARGIN_IN = 2.0;       // extra room past the robot's width along the wall
    public static double FLOWER_WALL_DIST_IN = 6.0;    // a box this close to a wall counts as "on" it
    public static double SPEED_SMOOTHING = 0.3;        // 0-1: share of each new speed reading used

    // ===== DEFENSE-PROOF: only accept a fix the odometry's own drift can explain =====
    // Odometry drifts slowly (about 1-2% of the distance driven; the Pinpoint's heading barely at all). A
    // defender, a ball or a robot part between us and the wall makes the "wall" look closer than the robot
    // really is to it, and a defender twisting us means we're not flat on the wall. So:
    //   - A fix that moves the robot TOWARD the wall (odometry says we're short of touching) is only taken
    //     if it's within the drift budget for that axis: DRIFT_BASE_IN + DRIFT_PER_100IN per 100 in driven
    //     since that axis was last fixed. Bigger = something is in the way: ignored.
    //   - A fix that moves the robot AWAY from the wall (odometry says we're inside it, which is impossible)
    //     is always a real error, so it's taken up to MAX_FIX_IN even under defense.
    //   - The heading may only snap by HEADING_BASE_DEG + HEADING_DRIFT_PER_TURN_DEG per full turn turned
    //     since the last heading fix. More = we're not flat on the wall (pushed / twisted): whole fix ignored.
    // The budgets start at START_DRIVEN_IN / START_TURNS (the auto's driving), and the D-pad down corner
    // reset zeroes them (everything is exact there).
    public static boolean DRIFT_CHECK = true;
    public static double DRIFT_BASE_IN = 1.0;
    public static double DRIFT_PER_100IN = 2.0;
    public static double START_DRIVEN_IN = 150.0;
    public static double HEADING_BASE_DEG = 1.0;
    public static double HEADING_DRIFT_PER_TURN_DEG = 1.0;
    public static double START_TURNS = 1.0;

    /** A correction to apply: new x, y (inches) and heading (degrees). */
    public static final class Fix {
        public final double x, y, headingDeg;
        public final double movedIn, turnedDeg;
        Fix(double x, double y, double headingDeg, double movedIn, double turnedDeg) {
            this.x = x; this.y = y; this.headingDeg = headingDeg; this.movedIn = movedIn; this.turnedDeg = turnedDeg;
        }
    }

    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime stillTimer = new ElapsedTime();
    private double lastX = Double.NaN, lastY, lastH, lastT, speed = 0.0;
    // driving since each axis / the heading was last set exactly (wall fix or corner reset): the drift budget
    private double drivenSinceX = START_DRIVEN_IN, drivenSinceY = START_DRIVEN_IN, turnsSinceHeading = START_TURNS;
    private boolean fixedThisTouch = false;
    private String status = "-";
    private String lastFix = "none yet";
    private int fixes = 0;

    /**
     * Call every TeleOp loop after the pose update. allowed = false while Pedro drives / holds (auto-drive,
     * A hold). flowerArmUp: the flower arm is up (not down, not BLOCKER). Returns a Fix to apply, or null.
     */
    public Fix update(Gamepad g, Drive drive, FieldConstants.Alliance alliance, boolean flowerArmUp, boolean allowed) {
        double now = clock.seconds();
        double x = drive.getX(), y = drive.getY(), h = drive.getHeadingRad();
        trackSpeed(now, x, y, h);

        if (!ENABLED || !allowed) {
            stillTimer.reset();
            fixedThisTouch = false;
            status = !ENABLED ? "OFF (WallOdometryFix.ENABLED)" : "paused (Pedro is driving / holding)";
            return null;
        }

        // the driver's push, as a field direction (field-centric: stick up = away from the drivers)
        double up = -g.left_stick_y, right = g.left_stick_x;
        double df = FieldConstants.driverForwardRad(alliance);
        double pushX = up * Math.cos(df) + right * Math.sin(df);
        double pushY = up * Math.sin(df) - right * Math.cos(df);
        double push = Math.hypot(pushX, pushY);
        double pushDeg = Math.toDegrees(Math.atan2(pushY, pushX));
        double hDeg = Math.toDegrees(h);

        double newX = x, newY = y;
        StringBuilder walls = new StringBuilder();
        boolean anyWall = false;
        String blocked = null;   // a wall touch ignored as "something in the way"
        for (RobotSize.Wall wall : RobotSize.Wall.values()) {
            if (RobotSize.offSquareDeg(wall.outwardDeg, hDeg) > SQUARE_DEG) continue;
            RobotSize.Face face = RobotSize.faceToward(wall.outwardDeg, hDeg);
            if (face == RobotSize.Face.FRONT && !flowerArmUp) continue;   // the arm reaches the wall first
            double expected = RobotSize.againstWall(wall, hDeg);
            double current = wall.isX ? x : y;
            if (Math.abs(expected - current) > MAX_FIX_IN) continue;      // not near this wall
            if (push < PUSH_STICK || angleBetween(pushDeg, wall.outwardDeg) > PUSH_MAX_ANGLE_DEG) continue;
            if (SKIP_NEAR_FLOWERS && flowerOnWall(wall, face, wall.isX ? y : x)) continue;
            // defense check: moving TOWARD the wall by more than the odometry could have drifted means
            // something (a robot, a ball) is between us and the wall
            boolean towardWall = (expected - current) * wall.sign() > 0;
            double budget = driftBudgetIn(wall.isX ? drivenSinceX : drivenSinceY);
            if (DRIFT_CHECK && towardWall && Math.abs(expected - current) > budget) {
                blocked = String.format("%s: %.1f in short of the wall, drift can only explain %.1f: something in the way, ignored",
                        wall, Math.abs(expected - current), budget);
                continue;
            }
            anyWall = true;
            if (wall.isX) newX = expected; else newY = expected;
            if (walls.length() > 0) walls.append(" + ");
            walls.append(wall).append(" (").append(face).append(")");
        }

        if (!anyWall) {
            stillTimer.reset();
            fixedThisTouch = false;   // off the wall / stick let go: the next touch may fix again
            status = blocked != null ? blocked : "no wall touch";
            return null;
        }
        boolean still = speed < STILL_SPEED_IN_S && Math.abs(g.right_stick_x) < TURN_STICK_MAX;
        if (!still) stillTimer.reset();
        if (fixedThisTouch) { status = "touching " + walls + ": already fixed"; return null; }
        if (stillTimer.seconds() < STILL_TIME_S) {
            status = String.format("touching %s, %s %.1f / %.1f s", walls, still ? "holding" : "not still",
                    stillTimer.seconds(), STILL_TIME_S);
            return null;
        }

        fixedThisTouch = true;
        double snapped = FIX_HEADING ? 90.0 * Math.round(hDeg / 90.0) : hDeg;
        double turned = snapped - hDeg;
        double moved = Math.hypot(newX - x, newY - y);
        if (Math.abs(turned) > MAX_FIX_DEG) {
            status = String.format("touching %s: heading off by %.1f deg, ignored", walls, turned);
            return null;
        }
        double headingBudget = HEADING_BASE_DEG + HEADING_DRIFT_PER_TURN_DEG * turnsSinceHeading;
        if (DRIFT_CHECK && FIX_HEADING && Math.abs(turned) > headingBudget) {
            // the gyro can't have drifted this much: the robot isn't flat on the wall (twisted / pushed)
            status = String.format("touching %s: not flat (heading %.1f deg off, gyro drift only %.1f), ignored",
                    walls, turned, headingBudget);
            return null;
        }
        if (moved < MIN_FIX_IN && Math.abs(turned) < MIN_FIX_DEG) {
            status = "touching " + walls + ": odometry already right";
            return null;
        }
        fixes++;
        if (newX != x) drivenSinceX = 0.0;   // that axis is exact again
        if (newY != y) drivenSinceY = 0.0;
        if (FIX_HEADING) turnsSinceHeading = 0.0;
        lastFix = String.format("%s: x %.1f -> %.1f, y %.1f -> %.1f, heading %.1f -> %.1f deg",
                walls, x, newX, y, newY, hDeg, snapped);
        status = "FIXED " + walls;
        return new Fix(newX, newY, snapped, moved, Math.abs(turned));
    }

    /** A flower (or other wall box) on the stretch of this wall the robot is touching. */
    private static boolean flowerOnWall(RobotSize.Wall wall, RobotSize.Face face, double along) {
        // the robot's half-length along the wall: the two faces at right angles to the touching one
        boolean frontBack = face == RobotSize.Face.FRONT || face == RobotSize.Face.BACK;
        double half = (frontBack ? Math.max(RobotSize.LEFT_IN, RobotSize.RIGHT_IN)
                : Math.max(RobotSize.FRONT_IN, RobotSize.BACK_IN)) + FLOWER_MARGIN_IN;
        double w = wall.position();
        for (double[] b : ShootingSpots.obstacles()) {   // {minX, maxX, minY, maxY}
            double lo = wall.isX ? b[0] : b[2], hi = wall.isX ? b[1] : b[3];   // across the wall
            boolean onWall = wall.sign() > 0 ? hi >= w - FLOWER_WALL_DIST_IN : lo <= w + FLOWER_WALL_DIST_IN;
            if (!onWall) continue;
            double aLo = wall.isX ? b[2] : b[0], aHi = wall.isX ? b[3] : b[1];  // along the wall
            if (aHi >= along - half && aLo <= along + half) return true;
        }
        return false;
    }

    private void trackSpeed(double now, double x, double y, double h) {
        if (!Double.isNaN(lastX)) {
            double dt = now - lastT;
            if (dt < 1e-3) return;
            double step = Math.hypot(x - lastX, y - lastY);
            double v = step / dt;
            if (v > 150) {
                v = 0;   // a pose reset jump, not motion
            } else {
                drivenSinceX += step;   // drift grows with distance driven
                drivenSinceY += step;
                double turn = Math.abs(Math.atan2(Math.sin(h - lastH), Math.cos(h - lastH)));
                turnsSinceHeading += turn / (2.0 * Math.PI);
            }
            double a = Math.max(0, Math.min(1, SPEED_SMOOTHING));
            speed += a * (v - speed);
        }
        lastX = x; lastY = y; lastH = h; lastT = now;
    }

    /** How far odometry can have drifted on one axis after driving this far since it was last exact (in). */
    private static double driftBudgetIn(double drivenIn) {
        return Math.min(MAX_FIX_IN, DRIFT_BASE_IN + DRIFT_PER_100IN * drivenIn / 100.0);
    }

    /** The corner reset (D-pad down) set x, y and heading exactly: the drift budgets start from zero. */
    public void resetDrift() {
        drivenSinceX = 0.0;
        drivenSinceY = 0.0;
        turnsSinceHeading = 0.0;
    }

    /** After any other pose reset (D-pad down): the jump isn't motion, and a touch in progress starts over. */
    public void reset() {
        lastX = Double.NaN;
        speed = 0;
        stillTimer.reset();
    }

    private static double angleBetween(double aDeg, double bDeg) {
        double d = ((aDeg - bDeg) % 360 + 540) % 360 - 180;
        return Math.abs(d);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Wall fix", status);
        telemetry.addData("Wall fix last", "%s (%d this run)", lastFix, fixes);
        if (DRIFT_CHECK) telemetry.addData("Wall fix allows", "toward wall: x %.1f in, y %.1f in | heading %.1f deg",
                driftBudgetIn(drivenSinceX), driftBudgetIn(drivenSinceY),
                HEADING_BASE_DEG + HEADING_DRIFT_PER_TURN_DEG * turnsSinceHeading);
    }
}
