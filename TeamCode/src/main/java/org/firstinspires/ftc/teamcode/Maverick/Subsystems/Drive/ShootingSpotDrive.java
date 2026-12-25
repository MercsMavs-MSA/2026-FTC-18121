package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive;

import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Maverick.FieldConstants;
import org.firstinspires.ftc.teamcode.Maverick.ShootingSpots;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;

/**
 * TESTING: TeleOp auto-drive to a shooting spot. Settings and controls: ShootingSpots (Panels).
 *
 * Hold the drive button: Pedro drives to the chosen spot (the straight line, or around the HIVE stands and
 * FLOWERS by the shortest way), turning to the spot's heading on the way, then holds it while the button
 * stays held. It revs on the way but only feeds once it has really arrived and stopped (see wantsFeed). Releasing the button, moving a stick, the timeout or getting stuck
 * cancels it and gives the drivetrain back to the sticks. No rumble (rumble is for shooting only).
 */
public class ShootingSpotDrive {

    private enum State { IDLE, DRIVING, HOLDING, CANCELLED }

    private State state = State.IDLE;
    private final ElapsedTime clock = new ElapsedTime();
    private final ElapsedTime tripTimer = new ElapsedTime();
    private final ElapsedTime slowTimer = new ElapsedTime();
    private double pressStartS = 0, lastTapReleaseS = -1e9;
    private boolean pending = false;    // drive button down, not yet held long enough to start
    private boolean tapArmed = false;   // this press came right after a tap
    private boolean lastDriveHeld = false, lastOtherHeld = false;
    private boolean doubleTap = false;
    private boolean otherSide = false;
    private double smoothVolts = Double.NaN, lockedVolts = Double.NaN;
    private double lastX = Double.NaN, lastY, lastH, lastT, speedInS = 0, turnDegS = 0;
    private double distIn = Double.NaN, offDeg = Double.NaN;   // from the spot this loop
    private boolean settled = false;                           // on the spot and stopped (since settleTimer)
    private final ElapsedTime settleTimer = new ElapsedTime();

    private Pose goal = null;
    private String goalName = "-";
    private double goalRpm = Double.NaN;            // this trip's flywheel rpm (ShootingSpots.*_RPM)
    private final ElapsedTime holdTimer = new ElapsedTime();   // time since arriving
    private boolean feeding = false;                // latched once feeding starts, until X is let go
    private String route = "-";
    private String status = "idle";

    /**
     * Call every loop, after drive.updatePose(). Returns true while auto-drive is driving / holding the robot:
     * then the caller must NOT drive with the sticks (and should use Pedro's motor directions).
     */
    public boolean update(Gamepad g, Drive drive, Follower follower, FieldConstants.Alliance alliance, double batteryVolts) {
        double now = clock.seconds();
        if (batteryVolts > 6) {
            smoothVolts = Double.isNaN(smoothVolts) ? batteryVolts
                    : smoothVolts + Math.max(0, Math.min(1, ShootingSpots.BATTERY_SMOOTHING)) * (batteryVolts - smoothVolts);
        }
        trackSpeed(now, drive.getX(), drive.getY(), drive.getHeadingRad());

        boolean driveHeld = ShootingSpots.held(g, ShootingSpots.DRIVE_BUTTON);
        boolean otherHeld = ShootingSpots.held(g, ShootingSpots.OTHER_SIDE_BUTTON);
        boolean drivePressed = driveHeld && !lastDriveHeld;
        boolean otherPressed = otherHeld && !lastOtherHeld;
        lastDriveHeld = driveHeld;
        lastOtherHeld = otherHeld;

        if (!ShootingSpots.ENABLED) {
            if (isActive()) stop(follower, "OFF");
            state = State.IDLE;
            status = "OFF (ShootingSpots.ENABLED)";
            return false;
        }

        if (otherPressed) {
            otherSide = !otherSide;   // press again to undo
            if (state == State.DRIVING || state == State.HOLDING) start(drive, follower, alliance);   // re-plan
        }

        // Tap X once, then hold = double-tap spot. Just hold = normal spot. The drive starts once the
        // button has been held TAP_MAX_MS, so a tap never moves the robot.
        if (drivePressed && !isActive() && state != State.CANCELLED) {
            pending = true;
            pressStartS = now;
            tapArmed = now - lastTapReleaseS <= ShootingSpots.TAP_WINDOW_MS / 1000.0;
            status = tapArmed ? "X: tap seen, keep holding for the double-tap spot" : "X: hold to drive";
        }
        if (pending && !driveHeld) {            // let go before the drive started: that was a tap
            pending = false;
            lastTapReleaseS = tapArmed ? -1e9 : now;   // a 2nd tap doesn't chain
            status = tapArmed ? "idle" : "X: tapped, now press and hold for the double-tap spot";
            return false;
        }
        if (pending && now - pressStartS >= ShootingSpots.TAP_MAX_MS / 1000.0) {
            pending = false;
            doubleTap = tapArmed;
            lastTapReleaseS = -1e9;
            lockedVolts = smoothVolts;   // the battery reading is locked for this trip
            start(drive, follower, alliance);
        }

        switch (state) {
            case DRIVING:
            case HOLDING:
                if (!driveHeld) {
                    stop(follower, "done (button released)");
                    state = State.IDLE;
                    otherSide = false;
                    return false;
                }
                if (sticksMoved(g)) { cancel(follower, "CANCELLED: stick moved"); return false; }
                double dist = Math.hypot(goal.x() - drive.getX(), goal.y() - drive.getY());
                double turnDeg = Math.abs(Math.toDegrees(wrap(goal.heading() - drive.getHeadingRad())));
                distIn = dist;
                offDeg = turnDeg;
                if (state == State.DRIVING) {
                    // Pedro's path is over (or the robot is on the spot): Pedro HOLDS the spot from here. This is
                    // not "arrived" for shooting: wantsFeed also waits for the robot to be on it and stopped.
                    if ((dist <= ShootingSpots.ARRIVE_IN && turnDeg <= ShootingSpots.ARRIVE_DEG) || follower.atParametricEnd()) {
                        follower.hold(goal);
                        state = State.HOLDING;
                        holdTimer.reset();
                        feeding = false;
                        settled = false;
                        status = "HOLDING " + goalName + ", settling";
                    } else if (tripTimer.seconds() > ShootingSpots.TIMEOUT_S) {
                        cancel(follower, String.format("CANCELLED: timeout (%.1f in left)", dist));
                        return false;
                    } else {
                        if (speedInS >= ShootingSpots.STUCK_SPEED_IN_S || tripTimer.seconds() < ShootingSpots.STUCK_GRACE_S) {
                            slowTimer.reset();
                        }
                        if (slowTimer.seconds() > ShootingSpots.STUCK_TIME_S) {
                            cancel(follower, String.format("CANCELLED: stuck (%.1f in left)", dist));
                            return false;
                        }
                        status = String.format("DRIVING to %s, %.1f in left", goalName, dist);
                    }
                }
                follower.update();
                return true;
            case CANCELLED:
                if (!driveHeld) { state = State.IDLE; otherSide = false; }
                return false;
            default:
                boolean tapWaiting = pending || now - lastTapReleaseS <= ShootingSpots.TAP_WINDOW_MS / 1000.0;
                if (!tapWaiting && !status.startsWith("CANCELLED") && !status.startsWith("NO ROUTE")) status = "idle";
                return false;
        }
    }

    /** True while the trip should have the flywheel revved to spotRpm() and the turret aiming. */
    public boolean wantsShooter() {
        return ShootingSpots.SHOOT_AT_SPOT && isActive();
    }

    /** This trip's flywheel rpm (only meaningful while wantsShooter()). */
    public double spotRpm() {
        return goalRpm;
    }

    /** The spot's y (Pedro), so the caller can aim at that side's CELL. NaN when not active. */
    public double goalY() {
        return isActive() && goal != null ? goal.y() : Double.NaN;
    }

    /**
     * True while the balls should be fed. Never on the way: only once Pedro is holding the spot AND the robot
     * is really there (SHOOT_POS_TOL_IN / SHOOT_HEADING_TOL_DEG) AND stopped (STOPPED_SPEED_IN_S /
     * STOPPED_TURN_DEG_S: no skid, slide or turn) for FEED_SETTLE_S, the flywheel at speed (or settled
     * FEED_SPEED_TIMEOUT_S) and the turret aimed (FEED_AIM_TIMEOUT_S, 0 = always wait for aim). Once it starts
     * it keeps feeding until X is let go, unless the robot is pushed off the spot: then it pauses and starts
     * again once settled back on it.
     */
    public boolean wantsFeed(boolean flywheelAtSpeed, boolean turretAimed) {
        if (!wantsShooter() || state != State.HOLDING || Double.isNaN(distIn)) {
            feeding = false;
            settled = false;
            return false;
        }
        double tol = ShootingSpots.SHOOT_POS_TOL_IN, tolDeg = ShootingSpots.SHOOT_HEADING_TOL_DEG;
        boolean stopped = speedInS <= ShootingSpots.STOPPED_SPEED_IN_S && Math.abs(turnDegS) <= ShootingSpots.STOPPED_TURN_DEG_S;
        boolean onSpot = (distIn <= tol && offDeg <= tolDeg)
                || (holdTimer.seconds() >= ShootingSpots.POS_TOL_TIMEOUT_S && distIn <= 2 * tol && offDeg <= 2 * tolDeg);
        if (feeding && (distIn > ShootingSpots.PUSHED_OFF_IN || speedInS > 3 * ShootingSpots.STOPPED_SPEED_IN_S)) {
            feeding = false;   // pushed off the spot: stop feeding until it has settled back
            settled = false;
        }
        if (!feeding) {
            if (stopped && onSpot) {
                if (!settled) { settled = true; settleTimer.reset(); }
            } else {
                settled = false;
            }
            double t = settled ? settleTimer.seconds() : 0.0;
            boolean speedOk = !ShootingSpots.FEED_WAIT_FOR_SPEED || flywheelAtSpeed
                    || (settled && t >= ShootingSpots.FEED_SPEED_TIMEOUT_S);
            boolean aimOk = !ShootingSpots.FEED_WAIT_FOR_AIM || turretAimed
                    || (ShootingSpots.FEED_AIM_TIMEOUT_S > 0 && settled && t >= ShootingSpots.FEED_AIM_TIMEOUT_S);
            if (settled && t >= ShootingSpots.FEED_SETTLE_S && speedOk && aimOk) {
                feeding = true;
            } else {
                List<String> wait = new ArrayList<>();
                if (!onSpot) wait.add(String.format("on spot (%.1f in, %.0f deg off)", distIn, offDeg));
                if (!stopped) wait.add(String.format("stop (%.0f in/s, %.0f deg/s)", speedInS, Math.abs(turnDegS)));
                if (settled && t < ShootingSpots.FEED_SETTLE_S) wait.add("settle");
                if (!speedOk) wait.add("speed");
                if (!aimOk) wait.add("aim");
                status = "HOLDING " + goalName + ", revved, waiting for " + String.join(" + ", wait);
            }
        }
        if (feeding) status = "FEEDING at " + goalName;
        return feeding;
    }

    /** True while driving to the spot (not yet holding it). */
    public boolean isDriving() {
        return state == State.DRIVING;
    }

    public boolean isActive() {
        return state == State.DRIVING || state == State.HOLDING;
    }

    /** Stop auto-driving right away (e.g. the OpMode stops or the pose is reset). */
    public void cancelNow(Follower follower) {
        pending = false;
        if (isActive()) cancel(follower, "CANCELLED");
    }

    public void addTelemetry(Telemetry telemetry, Drive drive, FieldConstants.Alliance alliance) {
        telemetry.addData("Auto-drive", status);
        telemetry.addData("Auto-drive spot", "%s | side: %s%s | battery %.2f V (low < %.1f)",
                goalName, sideIsTop(drive, alliance) ? "TOP" : "BOTTOM",
                otherSide ? " (OTHER SIDE: right stick)" : " (own side)",
                Double.isNaN(smoothVolts) ? 0.0 : smoothVolts, ShootingSpots.LOW_BATTERY_VOLTS);
        telemetry.addData("Auto-drive route", route);
        if (isActive() && !Double.isNaN(distIn)) {
            telemetry.addData("Auto-drive arrival", "%.1f in, %.0f deg off | %.0f in/s, %.0f deg/s%s",
                    distIn, offDeg, speedInS, Math.abs(turnDegS), settled ? " | SETTLED" : "");
        }
        telemetry.addData("Auto-drive shot", !ShootingSpots.SHOOT_AT_SPOT ? "OFF (ShootingSpots.SHOOT_AT_SPOT)"
                : isActive() ? String.format("%.0f rpm%s", goalRpm, feeding ? ", FEEDING" : "") : "-");
    }

    // ===== trip =====

    private void start(Drive drive, Follower follower, FieldConstants.Alliance alliance) {
        boolean redTop = sideIsTop(drive, alliance);
        ShootingSpots.Kind kind;
        if (doubleTap) {
            kind = ShootingSpots.Kind.DOUBLE_TAP;
        } else if (!Double.isNaN(lockedVolts) && lockedVolts < ShootingSpots.LOW_BATTERY_VOLTS) {
            kind = ShootingSpots.Kind.LOW_BATTERY;
        } else {
            double[] s1 = ShootingSpots.spot(alliance, redTop, ShootingSpots.Kind.NORMAL_1);
            double[] s2 = ShootingSpots.spot(alliance, redTop, ShootingSpots.Kind.NORMAL_2);
            double d1 = Math.hypot(s1[0] - drive.getX(), s1[1] - drive.getY());
            double d2 = Math.hypot(s2[0] - drive.getX(), s2[1] - drive.getY());
            kind = d1 <= d2 ? ShootingSpots.Kind.NORMAL_1 : ShootingSpots.Kind.NORMAL_2;
        }
        double[] s = ShootingSpots.spot(alliance, redTop, kind);
        goal = new Pose(s[0], s[1], s[2]);
        goalRpm = s[3];
        feeding = false;
        goalName = (redTop ? "TOP " : "BOTTOM ") + kind;

        Pose startPose = new Pose(drive.getX(), drive.getY(), drive.getHeadingRad());
        List<double[]> pts = plan(startPose.x(), startPose.y(), goal.x(), goal.y());
        if (pts == null) {
            state = State.CANCELLED;
            route = "-";
            status = "NO ROUTE to " + goalName + " (obstacles in the way)";
            follower.stop();
            return;
        }
        if (!drive.usingPedroLocalizer()) follower.setPose(startPose);   // Pedro needs the current pose
        follower.follow(buildPath(startPose, pts, goal));
        distIn = Double.NaN;
        settled = false;
        route = describe(pts);
        state = State.DRIVING;
        tripTimer.reset();
        slowTimer.reset();
        status = "DRIVING to " + goalName;
    }

    private void cancel(Follower follower, String why) {
        stop(follower, why);
        state = State.CANCELLED;   // stays cancelled until the button is let go
        otherSide = false;
    }

    private void stop(Follower follower, String why) {
        follower.stop();
        feeding = false;
        settled = false;
        status = why;
    }

    /** Side of the field (in RED terms: true = top) for this trip. */
    private boolean sideIsTop(Drive drive, FieldConstants.Alliance alliance) {
        double redY = alliance == FieldConstants.Alliance.RED ? drive.getY() : 2 * FieldConstants.FIELD_CENTER - drive.getY();
        boolean top = redY > ShootingSpots.SIDE_SPLIT_Y;
        return otherSide != top;
    }

    private boolean sticksMoved(Gamepad g) {
        double t = ShootingSpots.STICK_CANCEL;
        return Math.abs(g.left_stick_x) > t || Math.abs(g.left_stick_y) > t || Math.abs(g.right_stick_x) > t;
    }

    private void trackSpeed(double now, double x, double y, double h) {
        if (!Double.isNaN(lastX) && now - lastT > 1e-3) {
            double v = Math.hypot(x - lastX, y - lastY) / (now - lastT);
            double w = Math.toDegrees(wrap(h - lastH)) / (now - lastT);
            speedInS += 0.3 * (v - speedInS);
            turnDegS += 0.3 * (w - turnDegS);
        }
        lastX = x; lastY = y; lastH = h; lastT = now;
    }

    // ===== path =====

    /**
     * A Pedro path from start to goal that goes around the field obstacles (ShootingSpots), turning to the
     * goal's heading on the way, or null if there is no route. Used by the tuning OpMode too.
     */
    public static Path routePath(Pose start, Pose goal) {
        List<double[]> pts = plan(start.x(), start.y(), goal.x(), goal.y());
        return pts == null ? null : buildPath(start, pts, goal);
    }

    /**
     * Lines through the waypoints. The heading turns (the shortest way) from the start heading to the goal's
     * WHILE driving, by distance, and is done by TURN_DONE_FRACTION of the way, so the robot arrives already
     * facing the spot's heading (no turning on the spot). The line where the turn ends is split there.
     */
    private static Path buildPath(Pose start, List<double[]> pts, Pose goal) {
        double total = 0;
        double px = start.x(), py = start.y();
        for (double[] p : pts) { total += Math.hypot(p[0] - px, p[1] - py); px = p[0]; py = p[1]; }
        double h0 = start.heading();
        double dh = wrap(goal.heading() - h0);   // shortest turn
        double turnEnd = total * Math.max(0.05, Math.min(1.0, ShootingSpots.TURN_DONE_FRACTION));   // distance where the turn ends
        List<Path> segs = new ArrayList<>();
        double done = 0;
        Pose a = start;
        for (double[] p : pts) {
            double len = Math.hypot(p[0] - a.x(), p[1] - a.y());
            double sA = done, sB = done + len;
            if (turnEnd > sA + 0.5 && turnEnd < sB - 0.5) {   // the turn ends inside this line: split it there
                double f = (turnEnd - sA) / len;
                Pose m = new Pose(a.x() + f * (p[0] - a.x()), a.y() + f * (p[1] - a.y()), headingAt(h0, dh, turnEnd, turnEnd));
                segs.add(Paths.line(a, m).linear(headingAt(h0, dh, sA, turnEnd), m.heading()));
                a = m;
                sA = turnEnd;
            }
            double hA = headingAt(h0, dh, sA, turnEnd), hB = headingAt(h0, dh, sB, turnEnd);
            Pose b = new Pose(p[0], p[1], hB);
            segs.add(Paths.line(a, b).linear(hA, hB));
            a = b;
            done = sB;
        }
        Path path = segs.size() == 1 ? segs.get(0) : Paths.path(segs.toArray(new Path[0]));
        return path.with(speedLimits());
    }

    /**
     * Pedro speed / acceleration caps for the trip (SPOT_MAX_*), so the wheels don't slip and skid. Pedro
     * modifiers: on only while this path is followed, then Pedro's own values are back by themselves (the A
     * hold and the autos are not changed).
     */
    private static List<Modifier> speedLimits() {
        List<Modifier> m = new ArrayList<>();
        if (ShootingSpots.SPOT_MAX_SPEED_IN_S > 0) m.add(Constants.foresightConfig.maxPathSpeed.at(ShootingSpots.SPOT_MAX_SPEED_IN_S));
        if (ShootingSpots.SPOT_MAX_ACCEL_IN_S2 > 0) m.add(Constants.foresightConfig.maxAccelerationConstraint.at(ShootingSpots.SPOT_MAX_ACCEL_IN_S2));
        if (ShootingSpots.SPOT_MAX_DECEL_IN_S2 > 0) m.add(Constants.foresightConfig.maxDecelerationConstraint.at(ShootingSpots.SPOT_MAX_DECEL_IN_S2));
        return m;
    }

    /** Heading after driving s inches of the route: turning by distance, finished at turnEnd. */
    private static double headingAt(double h0, double dh, double s, double turnEnd) {
        return h0 + dh * (turnEnd > 1e-6 ? Math.min(1.0, Math.max(0.0, s / turnEnd)) : 1.0);
    }

    /**
     * Points to drive through, ending at the goal: straight if clear, else around obstacle corners (1 or 2
     * detour points, shortest). Obstacles are grown by the robot's size. If the start or the goal is already
     * inside a grown obstacle (robot parked next to it / a spot by a FLOWER), only the obstacle itself blocks
     * the line there, so the robot can leave / reach that spot but still never drives through the obstacle.
     * null = no route found.
     */
    static List<double[]> plan(double sx, double sy, double gx, double gy) {
        double grow = ShootingSpots.ROBOT_RADIUS_IN + ShootingSpots.CLEARANCE_IN;
        List<double[]> boxes = new ArrayList<>();   // what a line may not cross
        List<double[]> grown = new ArrayList<>();   // where detour corners go
        for (double[] o : ShootingSpots.obstacles()) {
            double[] g = {o[0] - grow, o[1] + grow, o[2] - grow, o[3] + grow};
            grown.add(g);
            boxes.add(inside(g, sx, sy) || inside(g, gx, gy) ? new double[]{o[0], o[1], o[2], o[3]} : g);
        }
        List<double[]> out = new ArrayList<>();
        if (clear(boxes, sx, sy, gx, gy)) { out.add(new double[]{gx, gy}); return out; }

        // detour points: just outside each grown box's corners, inside the field, not inside a blocking box
        double push = ShootingSpots.CORNER_PUSH_IN, r = ShootingSpots.ROBOT_RADIUS_IN;
        List<double[]> corners = new ArrayList<>();
        for (double[] b : grown) {
            double[][] cs = {{b[0] - push, b[2] - push}, {b[0] - push, b[3] + push}, {b[1] + push, b[2] - push}, {b[1] + push, b[3] + push}};
            for (double[] c : cs) {
                if (c[0] < r || c[0] > 144 - r || c[1] < r || c[1] > 144 - r) continue;
                boolean free = true;
                for (double[] o : boxes) if (inside(o, c[0], c[1])) { free = false; break; }
                if (free) corners.add(c);
            }
        }
        double best = Double.MAX_VALUE;
        double[] b1 = null, b2 = null;
        for (double[] c : corners) {   // one detour point
            if (!clear(boxes, sx, sy, c[0], c[1]) || !clear(boxes, c[0], c[1], gx, gy)) continue;
            double len = Math.hypot(c[0] - sx, c[1] - sy) + Math.hypot(gx - c[0], gy - c[1]);
            if (len < best) { best = len; b1 = c; b2 = null; }
        }
        if (b1 == null) {
            for (double[] c : corners) {   // two detour points
                if (!clear(boxes, sx, sy, c[0], c[1])) continue;
                for (double[] d : corners) {
                    if (c == d || !clear(boxes, c[0], c[1], d[0], d[1]) || !clear(boxes, d[0], d[1], gx, gy)) continue;
                    double len = Math.hypot(c[0] - sx, c[1] - sy) + Math.hypot(d[0] - c[0], d[1] - c[1]) + Math.hypot(gx - d[0], gy - d[1]);
                    if (len < best) { best = len; b1 = c; b2 = d; }
                }
            }
        }
        if (b1 == null) return null;
        out.add(b1);
        if (b2 != null) out.add(b2);
        out.add(new double[]{gx, gy});
        return out;
    }

    private static boolean inside(double[] b, double x, double y) {
        return x > b[0] && x < b[1] && y > b[2] && y < b[3];
    }

    /** True if the segment misses every box (Liang-Barsky clip). */
    private static boolean clear(List<double[]> boxes, double x0, double y0, double x1, double y1) {
        for (double[] b : boxes) if (hits(b, x0, y0, x1, y1)) return false;
        return true;
    }

    private static boolean hits(double[] b, double x0, double y0, double x1, double y1) {
        double dx = x1 - x0, dy = y1 - y0;
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {x0 - b[0], b[1] - x0, y0 - b[2], b[3] - y0};
        double t0 = 0, t1 = 1;
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-12) {
                if (q[i] <= 0) return false;   // parallel and outside (or on the edge)
            } else {
                double t = q[i] / p[i];
                if (p[i] < 0) { if (t > t0) t0 = t; } else { if (t < t1) t1 = t; }
                if (t0 >= t1) return false;
            }
        }
        return t1 - t0 > 1e-9;
    }

    private static String describe(List<double[]> pts) {
        if (pts.size() == 1) return "straight";
        StringBuilder sb = new StringBuilder("around via");
        for (int i = 0; i < pts.size() - 1; i++) sb.append(String.format(" (%.0f, %.0f)", pts.get(i)[0], pts.get(i)[1]));
        return sb.toString();
    }

    private static double wrap(double a) {
        return a - 2.0 * Math.PI * Math.floor((a + Math.PI) / (2.0 * Math.PI));
    }
}
