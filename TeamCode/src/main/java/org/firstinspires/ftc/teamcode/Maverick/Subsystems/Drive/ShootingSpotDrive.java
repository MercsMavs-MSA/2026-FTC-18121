package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Maverick.FieldConstants;
import org.firstinspires.ftc.teamcode.Maverick.RobotSize;
import org.firstinspires.ftc.teamcode.Maverick.ShootingSpots;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * TESTING: TeleOp auto-drive to a shooting spot. Settings and controls: ShootingSpots (Panels).
 *
 * Hold the drive button: Pedro drives to the chosen spot (going around the HIVE stands and FLOWERS), then
 * holds it while the button stays held. Releasing the button, moving a stick, the timeout or getting stuck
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
    private double spotDistIn = Double.NaN, spotOffDeg = Double.NaN;   // how far off the spot, this loop
    private boolean stopped = false;                                  // stopped (see STOPPED_*) since stoppedTimer
    private final ElapsedTime stoppedTimer = new ElapsedTime();

    private Pose goal = null;
    private String goalName = "-";
    private double goalRpm = Double.NaN;            // this trip's flywheel rpm (ShootingSpots.*_RPM)
    private final ElapsedTime holdTimer = new ElapsedTime();   // time since arriving
    private boolean feeding = false;                // latched once feeding starts, until X is let go
    private String route = "-";
    private String status = "idle";
    private Runnable takeOver = null;               // hands the drive motors to Pedro (Robot.giveDriveToPedro)
    private boolean noRoute = false;                // the last trip had no route (see tookNoRoute)
    private boolean sticksReleased = false;         // the sticks have been let go since the trip started

    /** Run right before Pedro starts driving a trip: must hand it the drive motors. */
    public void setTakeOver(Runnable r) { takeOver = r; }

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
        if (goal != null) {
            spotDistIn = Math.hypot(goal.x() - drive.getX(), goal.y() - drive.getY());
            spotOffDeg = Math.abs(Math.toDegrees(wrap(goal.heading() - drive.getHeadingRad())));
        }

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
                // a stick still held from driving when X was pressed doesn't cancel: only a NEW push does
                if (!sticksMoved(g)) sticksReleased = true;
                else if (sticksReleased) { cancel(follower, "CANCELLED: stick moved"); return false; }
                if (state == State.DRIVING) {
                    double dist = Math.hypot(goal.x() - drive.getX(), goal.y() - drive.getY());
                    double turnDeg = Math.abs(Math.toDegrees(wrap(goal.heading() - drive.getHeadingRad())));
                    if ((dist <= ShootingSpots.ARRIVE_IN && turnDeg <= ShootingSpots.ARRIVE_DEG) || follower.atParametricEnd()) {
                        follower.hold(goal);
                        state = State.HOLDING;
                        holdTimer.reset();
                        feeding = false;
                        status = "HOLDING " + goalName;
                    } else if (tripTimer.seconds() > ShootingSpots.TIMEOUT_S) {
                        cancel(follower, String.format("CANCELLED: timeout (%.1f in left)", dist));
                        return false;
                    } else {
                        if (speedInS >= ShootingSpots.STUCK_SPEED_IN_S || Math.abs(turnDegS) >= ShootingSpots.STUCK_TURN_DEG_S
                                || tripTimer.seconds() < ShootingSpots.STUCK_GRACE_S) {   // turning on the spot isn't stuck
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
     * True while the balls should be fed: holding the spot AND STOPPED (slower than STOPPED_SPEED_IN_S and
     * turning slower than STOPPED_TURN_DEG_S) for FEED_SETTLE_S, on the spot (SHOOT_POS_TOL_IN /
     * SHOOT_HEADING_TOL_DEG, or stopped OFF_SPOT_OK_S anywhere), the flywheel at speed (or stopped
     * FEED_SPEED_TIMEOUT_S) and the turret aimed (or stopped FEED_AIM_TIMEOUT_S). So it never feeds while the
     * robot is still sliding into the spot. Once it starts it keeps feeding until X is let go.
     */
    public boolean wantsFeed(boolean flywheelAtSpeed, boolean turretAimed) {
        if (!wantsShooter() || state != State.HOLDING) { feeding = false; stopped = false; return false; }
        if (!feeding) {
            boolean still = speedInS <= ShootingSpots.STOPPED_SPEED_IN_S && Math.abs(turnDegS) <= ShootingSpots.STOPPED_TURN_DEG_S;
            if (!still) {
                stopped = false;
            } else if (!stopped) {
                stopped = true;
                stoppedTimer.reset();
            }
            double t = stopped ? stoppedTimer.seconds() : 0.0;
            boolean onSpot = (spotDistIn <= ShootingSpots.SHOOT_POS_TOL_IN && spotOffDeg <= ShootingSpots.SHOOT_HEADING_TOL_DEG)
                    || (stopped && t >= ShootingSpots.OFF_SPOT_OK_S);
            boolean speedOk = !ShootingSpots.FEED_WAIT_FOR_SPEED || flywheelAtSpeed || (stopped && t >= ShootingSpots.FEED_SPEED_TIMEOUT_S);
            boolean aimOk = !ShootingSpots.FEED_WAIT_FOR_AIM || turretAimed || (stopped && t >= ShootingSpots.FEED_AIM_TIMEOUT_S);
            if (stopped && t >= ShootingSpots.FEED_SETTLE_S && onSpot && speedOk && aimOk) {
                feeding = true;
            } else {
                List<String> wait = new ArrayList<>();
                if (!stopped) wait.add(String.format("stop (%.0f in/s, %.0f deg/s)", speedInS, Math.abs(turnDegS)));
                else if (t < ShootingSpots.FEED_SETTLE_S) wait.add("settle");
                if (!onSpot) wait.add(String.format("on spot (%.1f in, %.0f deg off)", spotDistIn, spotOffDeg));
                if (!speedOk) wait.add("speed");
                if (!aimOk) wait.add("aim");
                status = "HOLDING " + goalName + ", waiting for " + String.join(" + ", wait);
            }
        }
        if (feeding) status = "FEEDING at " + goalName;
        return feeding;
    }

    /** True once after a NO ROUTE: Pedro was stopped, so any A hold is gone and the motors are on coast. */
    public boolean tookNoRoute() {
        boolean was = noRoute;
        noRoute = false;
        return was;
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
        goal = offObstacles(new Pose(s[0], s[1], s[2]));
        goalRpm = s[3];
        feeding = false;
        goalName = (redTop ? "TOP " : "BOTTOM ") + kind;

        stopped = false;
        Pose startPose = new Pose(drive.getX(), drive.getY(), drive.getHeadingRad());
        double offIn = Math.hypot(goal.x() - startPose.x(), goal.y() - startPose.y());
        // already on the spot: nothing to drive, just hold it
        boolean there = offIn < 1.5 && Math.abs(wrap(goal.heading() - startPose.heading())) < Math.toRadians(10.0);
        drive.stop();   // planning can take a moment: don't keep rolling on the last stick power
        Route r = there ? null : planRoute(startPose, goal);
        if (r == null && !there) {
            state = State.CANCELLED;
            route = "-";
            status = "NO ROUTE to " + goalName + " (can't get there without touching something)";
            follower.stop();
            noRoute = true;
            return;
        }
        if (!drive.usingPedroLocalizer()) follower.setPose(startPose);   // Pedro needs the current pose
        if (takeOver != null) takeOver.run();
        if (there) follower.hold(goal);
        else follower.follow(r.path);
        route = there ? "already there" : r.text;
        sticksReleased = false;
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
        Route r = planRoute(start, goal);
        return r == null ? null : r.path;
    }

    /** A planned trip: the Pedro path and a description for telemetry. */
    private static final class Route {
        final Path path;
        final String text;
        Route(Path path, String text) { this.path = path; this.text = text; }
    }

    // ----- the robot's real size (RobotSize), flower arm DOWN: its biggest outline -----
    private static double frontIn() { return Math.max(RobotSize.FRONT_IN, RobotSize.FRONT_ARM_DOWN_IN); }

    /** Robot center -> its furthest corner: the circle it sweeps when it turns on the spot. */
    private static double turnRadiusIn() {
        return Math.hypot(Math.max(frontIn(), RobotSize.BACK_IN), Math.max(RobotSize.LEFT_IN, RobotSize.RIGHT_IN));
    }

    /**
     * The trip: the most direct route that keeps the robot's real rectangle off everything. Straight to the spot,
     * turning on the way, if that's clear (most trips); else around 1 or 2 obstacle corners; only if none of
     * those fit, the careful open-space route (drive out, turn, drive in). null = no safe route.
     */
    private static Route planRoute(Pose start, Pose goal) {
        Route r = directRoute(start, goal);
        double straight = Math.hypot(goal.x() - start.x(), goal.y() - start.y());
        if (r != null && r.path.curve.length() <= 1.3 * straight + 2.0) return r;
        Route o = openSpaceRoute(start, goal);   // the way round is long: is the careful route shorter?
        if (r == null || o == null) return r != null ? r : o;
        return o.path.curve.length() < r.path.curve.length() ? o : r;
    }

    /** When to turn, as shares of the way {start turning, done turning}: tried in this order. */
    private static final double[][] TURN_WINDOWS = {
            {0.0, 0.6}, {0.0, 0.8}, {0.2, 0.8}, {0.4, 0.9}, {0.0, 0.4}, {0.0, 0.25}, {0.5, 1.0}, {0.7, 1.0}, {0.0, 1.0}};

    private static Route directRoute(Pose start, Pose goal) {
        double c = Math.max(0.0, ShootingSpots.CLEARANCE_IN);
        double[] s = {start.x(), start.y()}, g = {goal.x(), goal.y()};
        Route r = tryRoute(start, goal, new double[][]{s, g}, c);
        if (r != null) return r;

        // detour points: around each obstacle's corners, close in (sideways past it) to far out (turning past it)
        List<double[]> boxes = new ArrayList<>();
        for (double[] o : ShootingSpots.obstacles()) boxes.add(o);
        List<double[]> corners = new ArrayList<>();
        for (double[] o : boxes) {
            for (double grow : new double[]{10.0, 13.0, turnRadiusIn() + c + 1.0}) {
                for (double x : new double[]{o[0] - grow, o[1] + grow}) {
                    for (double y : new double[]{o[2] - grow, o[3] + grow}) {
                        if (x > 9 && x < 135 && y > 9 && y < 135) corners.add(new double[]{x, y});
                    }
                }
            }
        }
        double thin = 6.0;   // the robot is wider than this everywhere: a line closer than this can't work
        List<double[][]> routes = new ArrayList<>();
        for (double[] a : corners) {
            if (clear(boxes, thin, s[0], s[1], a[0], a[1]) && clear(boxes, thin, a[0], a[1], g[0], g[1])) {
                routes.add(new double[][]{s, a, g});
            }
        }
        r = firstThatFits(start, goal, routes, c);
        double straight = Math.hypot(g[0] - s[0], g[1] - s[1]);
        double best = r != null ? r.path.curve.length() : 1e9;
        if (best <= 1.3 * straight + 2.0) return r;
        routes.clear();   // none, or a long way round: 2 corners, only if that's shorter
        for (double[] a : corners) {
            if (!clear(boxes, thin, s[0], s[1], a[0], a[1])) continue;
            for (double[] b : corners) {
                if (a == b || length(new double[][]{s, a, b, g}) >= best) continue;
                if (clear(boxes, thin, a[0], a[1], b[0], b[1]) && clear(boxes, thin, b[0], b[1], g[0], g[1])) {
                    routes.add(new double[][]{s, a, b, g});
                }
            }
        }
        Route two = firstThatFits(start, goal, routes, c);
        return two != null ? two : r;
    }

    /** The shortest of these routes the robot fits through (with 2 in more room if possible: Pedro cuts corners). */
    private static Route firstThatFits(Pose start, Pose goal, List<double[][]> routes, double c) {
        Collections.sort(routes, (p, q) -> Double.compare(length(p), length(q)));
        for (double room : new double[]{c + 2.0, c}) {
            for (int i = 0; i < routes.size() && i < 30; i++) {
                Route r = tryRoute(start, goal, routes.get(i), room);
                if (r != null) return r;
            }
        }
        return null;
    }

    private static double length(double[][] pts) {
        double d = 0;
        for (int i = 1; i < pts.length; i++) d += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
        return d;
    }

    /** This route, with the first turn window that keeps the robot clear the whole way; null if none does. */
    private static Route tryRoute(Pose start, Pose goal, double[][] pts, double room) {
        double total = length(pts), h0 = start.heading(), dh = wrap(goal.heading() - h0);
        if (total < 0.5) return null;
        double needTurnIn = Math.abs(Math.toDegrees(dh)) / 10.0;   // room to turn in while driving: 1 in per 10 deg
        double startRoom = roomAt(start.x(), start.y(), h0), goalRoom = roomAt(goal.x(), goal.y(), goal.heading());
        for (double[] w : TURN_WINDOWS) {
            double t0 = w[0] * total, t1 = w[1] * total;
            if (t1 - t0 < needTurnIn) continue;
            if (!fits(pts, total, h0, dh, t0, t1, room, startRoom, goalRoom)) continue;
            // one line per leg, the heading worked out from the distance driven: no extra stops or splits
            Path[] legs = new Path[pts.length - 1];
            double done = 0;
            for (int i = 0; i < legs.length; i++) {
                double[] a = pts[i], b = pts[i + 1];
                double from = done, len = Math.hypot(b[0] - a[0], b[1] - a[1]);
                legs[i] = Paths.line(new Pose(a[0], a[1], turnAt(h0, dh, from, t0, t1)),
                                new Pose(b[0], b[1], turnAt(h0, dh, from + len, t0, t1)))
                        .heading((curve, t) -> turnAt(h0, dh, from + len * t, t0, t1));
                done += len;
            }
            StringBuilder text = new StringBuilder(pts.length == 2 ? "straight" : "around via");
            for (int i = 1; i < pts.length - 1; i++) text.append(String.format(" (%.0f, %.0f)", pts[i][0], pts[i][1]));
            return new Route(legs.length == 1 ? legs[0] : Paths.path(legs), text.toString());
        }
        return null;
    }

    /** Heading after s inches: turns by dh between t0 and t1 inches (0 to 2 pi, like Pedro's own). */
    private static double turnAt(double h0, double dh, double s, double t0, double t1) {
        double k = t1 - t0 < 1e-6 ? (s >= t1 ? 1.0 : 0.0) : Math.max(0.0, Math.min(1.0, (s - t0) / (t1 - t0)));
        double h = (h0 + dh * k) % (2.0 * Math.PI);
        return h < 0 ? h + 2.0 * Math.PI : h;
    }

    /**
     * True if the robot stays at least room away from everything all along the route. Checked every inch at the
     * planned heading, and also up to 20 deg behind / 10 deg ahead of it (the real robot lags while turning).
     * Next to the start and the spot less room is allowed: never (much) closer than the robot already is there.
     */
    private static boolean fits(double[][] pts, double total, double h0, double dh, double t0, double t1,
                                double room, double startRoom, double goalRoom) {
        double sign = Math.signum(dh), size = Math.abs(dh), done = 0;
        for (int i = 1; i < pts.length; i++) {
            double[] a = pts[i - 1], b = pts[i];
            double len = Math.hypot(b[0] - a[0], b[1] - a[1]);
            int n = Math.max(1, (int) Math.ceil(len));
            for (int j = 0; j <= n; j++) {
                double f = (double) j / n, s = done + f * len;
                double x = a[0] + f * (b[0] - a[0]), y = a[1] + f * (b[1] - a[1]);
                double need = Math.min(room, Math.min(startRoom - 0.1 + (startRoom < 0.25 ? 0.2 : 0.05) * s,
                        goalRoom - 0.1 + 0.2 * (total - s)));
                double turned = size * Math.max(0.0, Math.min(1.0, (s - t0) / Math.max(t1 - t0, 1e-6)));
                double lag = Math.toRadians(20.0) * Math.max(0.0, Math.min(1.0, 1.0 - (s - t1) / 8.0));
                double ahead = s >= t0 ? Math.toRadians(10.0) : 0.0;
                if (roomAt(x, y, h0 + sign * turned) < need) return false;
                if (turned > 0 && lag > 0 && roomAt(x, y, h0 + sign * Math.max(0.0, turned - lag)) < need) return false;
                if (turned < size && ahead > 0 && roomAt(x, y, h0 + sign * Math.min(size, turned + ahead)) < need) return false;
            }
            done += len;
        }
        return true;
    }

    /**
     * Room (inches) between the robot's rectangle at (x, y, h) and the nearest obstacle; negative = overlapping
     * by that much. Walls count too, scaled so that WALL_CLEARANCE_IN from a wall reads as CLEARANCE_IN.
     */
    private static double roomAt(double x, double y, double h) {
        double f = frontIn(), b = RobotSize.BACK_IN, l = RobotSize.LEFT_IN, r = RobotSize.RIGHT_IN;
        double cos = Math.cos(h), sin = Math.sin(h);
        double minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9;
        for (int i = 0; i < 4; i++) {
            double u = i < 2 ? f : -b, v = i == 0 || i == 3 ? l : -r;   // corner: forward, left
            double cx = x + u * cos - v * sin, cy = y + u * sin + v * cos;
            minX = Math.min(minX, cx); maxX = Math.max(maxX, cx);
            minY = Math.min(minY, cy); maxY = Math.max(maxY, cy);
        }
        double wall = Math.min(Math.min(minX - RobotSize.WALL_MIN_IN, RobotSize.WALL_MAX_IN - maxX),
                Math.min(minY - RobotSize.WALL_MIN_IN, RobotSize.WALL_MAX_IN - maxY));
        double c = Math.max(0.0, ShootingSpots.CLEARANCE_IN), wc = ShootingSpots.WALL_CLEARANCE_IN;
        double best = wall < 0 ? wall : wc < 0.01 ? 1e9 : wall * Math.max(1.0, c / wc);
        double cu = x * cos + y * sin, cv = -x * sin + y * cos;   // robot center on its own axes
        for (double[] o : ShootingSpots.obstacles()) {
            double gap = Math.max(Math.max(o[0] - maxX, minX - o[1]), Math.max(o[2] - maxY, minY - o[3]));
            double bu0 = 1e9, bu1 = -1e9, bv0 = 1e9, bv1 = -1e9;
            for (int i = 0; i < 4; i++) {
                double px = i < 2 ? o[0] : o[1], py = i % 2 == 0 ? o[2] : o[3];
                double u = px * cos + py * sin, v = -px * sin + py * cos;
                bu0 = Math.min(bu0, u); bu1 = Math.max(bu1, u);
                bv0 = Math.min(bv0, v); bv1 = Math.max(bv1, v);
            }
            gap = Math.max(gap, Math.max(bu0 - (cu + f), (cu - b) - bu1));
            gap = Math.max(gap, Math.max(bv0 - (cv + l), (cv - r) - bv1));
            best = Math.min(best, gap);
        }
        return best;
    }

    /** The spot, moved the least it takes (up to 3 in) so the parked robot doesn't touch an obstacle or a wall. */
    private static Pose offObstacles(Pose p) {
        if (roomAt(p.x(), p.y(), p.heading()) >= 0.25) return p;
        for (double d = 0.25; d <= 3.0; d += 0.25) {
            for (int k = 0; k < 24; k++) {
                double x = p.x() + d * Math.cos(k * Math.PI / 12.0), y = p.y() + d * Math.sin(k * Math.PI / 12.0);
                if (roomAt(x, y, p.heading()) >= 0.25) return new Pose(x, y, p.heading());
            }
        }
        return p;
    }

    /** Plans a few trips and throws them away: the first plan is slow (code loading), so do it in INIT, not on X. */
    public static void warmUp() {
        for (int i = 0; i < 3; i++) {
            planRoute(new Pose(56, 70, Math.PI / 2), new Pose(30.7, 14.8, Math.PI / 2));
            planRoute(new Pose(72, 72, 0), new Pose(54.7, 8.2, Math.PI / 2));
        }
    }

    /**
     * The careful route, for tight places: planned so the robot's rectangle never touches anything:
     *  1. ESCAPE: if the robot can't turn where it is (its turning circle would touch something), it first
     *     drives straight out, keeping its heading, to the nearest place where it can turn freely;
     *  2. OPEN SPACE: from there it drives (straight, or around obstacle corners) to a place near the spot where
     *     it can also turn freely, TURNING on the way (done by TURN_DONE_FRACTION of this part). Everything here
     *     stays a full turning circle (+ CLEARANCE_IN) away from every obstacle and wall, so any heading is safe;
     *  3. APPROACH: the last straight bit into the spot, already at the spot's heading.
     * Escape and approach are checked as the real rectangle, every half inch. null = no safe route.
     */
    private static Route openSpaceRoute(Pose start, Pose goal) {
        double h0 = start.heading();
        double dh = wrap(goal.heading() - h0);   // shortest turn
        double h1 = h0 + dh;                     // the spot's heading, reached the short way
        double free = turnRadiusIn() + Math.max(0.0, ShootingSpots.CLEARANCE_IN);
        List<double[]> escapes = legEnds(start.x(), start.y(), h0, free);       // {x, y, length}
        List<double[]> approaches = legEnds(goal.x(), goal.y(), h1, free);
        if (escapes.isEmpty() || approaches.isEmpty()) return null;

        // try (escape, approach) pairs, shortest total first
        List<double[]> pairs = new ArrayList<>();   // {escape index, approach index, length}
        for (int i = 0; i < escapes.size(); i++) {
            for (int j = 0; j < approaches.size(); j++) {
                double[] e = escapes.get(i), a = approaches.get(j);
                pairs.add(new double[]{i, j, e[2] + Math.hypot(a[0] - e[0], a[1] - e[1]) + a[2]});
            }
        }
        Collections.sort(pairs, (p, q) -> Double.compare(p[2], q[2]));
        int tries = 0;
        for (double[] pr : pairs) {
            if (++tries > 60) break;
            double[] e = escapes.get((int) pr[0]), a = approaches.get((int) pr[1]);
            List<double[]> mid = plan(e[0], e[1], a[0], a[1], free);
            if (mid == null) continue;
            double midLen = 0, px = e[0], py = e[1];
            for (double[] p : mid) { midLen += Math.hypot(p[0] - px, p[1] - py); px = p[0]; py = p[1]; }
            // Before a tight last bit (an approach), a big turn needs some open-space driving to happen in, so it
            // is finished before going in. With no approach the spot itself is open space: turning there is safe.
            if (a[2] > 0.3 && (midLen < 0.5 ? Math.abs(dh) > Math.toRadians(2.0)
                    : Math.abs(dh) > Math.toRadians(10.0) && midLen < ShootingSpots.MIN_TURN_IN)) continue;
            Path path = buildPath(start, e, mid, midLen, a, goal, h0, dh);
            String text = (e[2] > 0.3 ? String.format("out %.0f in, ", e[2]) : "")
                    + describe(mid) + (a[2] > 0.3 ? String.format(", in %.0f in", a[2]) : "");
            return new Route(path, text);
        }
        return null;
    }

    /**
     * From (x, y) at heading h, places where the robot can turn freely (turning circle + clearance clear of
     * everything), each reached by a straight drive at heading h that never touches anything: {x, y, length}.
     * (x, y) itself (length 0) if it can turn right there; else the nearest such place in each of 24 directions,
     * up to ESCAPE_MAX_IN away.
     */
    private static List<double[]> legEnds(double x, double y, double h, double free) {
        List<double[]> out = new ArrayList<>();
        if (canTurnAt(x, y, free)) { out.add(new double[]{x, y, 0.0}); return out; }
        double c = Math.max(0.0, ShootingSpots.CLEARANCE_IN);
        double[] levels = {c, c / 2.0, 0.0};   // spots sit close to walls / FLOWERS: allow less room on this bit
        double step = 0.5, max = Math.max(1.0, ShootingSpots.ESCAPE_MAX_IN);
        double here = roomAt(x, y, h);   // may be negative: parked against a wall, odometry a bit off
        for (int k = 0; k < 24; k++) {
            double ang = k * Math.PI / 12.0, ux = Math.cos(ang), uy = Math.sin(ang);
            for (double lv : levels) {
                boolean found = false, blocked = false;
                for (double s = step; s <= max + 1e-9; s += step) {
                    double qx = x + ux * s, qy = y + uy * s;
                    // already close to / touching something here: fine as long as it keeps getting further away
                    if (roomAt(qx, qy, h) < Math.min(lv, here - 0.1 + 0.2 * s)) { blocked = true; break; }
                    if (canTurnAt(qx, qy, free)) { out.add(new double[]{qx, qy, s}); found = true; break; }
                }
                if (found || !blocked) break;   // found, or nothing in that direction: no need for less room
            }
        }
        return out;
    }

    /** True if the robot can turn on the spot at (x, y): its turning circle (+ room) misses every obstacle and wall. */
    private static boolean canTurnAt(double x, double y, double free) {
        double wall = turnRadiusIn() + Math.max(0.0, ShootingSpots.WALL_CLEARANCE_IN);
        double lo = RobotSize.WALL_MIN_IN + wall, hi = RobotSize.WALL_MAX_IN - wall;
        if (x < lo || x > hi || y < lo || y > hi) return false;
        for (double[] o : ShootingSpots.obstacles()) {
            double dx = Math.max(Math.max(o[0] - x, 0.0), x - o[1]);
            double dy = Math.max(Math.max(o[2] - y, 0.0), y - o[3]);
            if (Math.hypot(dx, dy) < free) return false;
        }
        return true;
    }
    /**
     * The Pedro path: the escape (start heading held), the open-space part (turning to the spot's heading by
     * distance, done by TURN_DONE_FRACTION of it, the line where the turn ends is split there), the approach
     * (spot heading held).
     */
    private static Path buildPath(Pose start, double[] esc, List<double[]> mid, double midLen, double[] app,
                                  Pose goal, double h0, double dh) {
        double h1 = h0 + dh;
        List<Path> segs = new ArrayList<>();
        Pose a = start;
        if (esc[2] > 0.3) {
            Pose b = new Pose(esc[0], esc[1], h0);
            segs.add(Paths.line(a, b).linear(h0, h0));
            a = b;
        }
        if (midLen >= 0.5) {
            double turnEnd = midLen * Math.max(0.05, Math.min(1.0, ShootingSpots.TURN_DONE_FRACTION));
            double done = 0;
            for (double[] p : mid) {
                double len = Math.hypot(p[0] - a.x(), p[1] - a.y());
                if (len < 1e-6) continue;
                double sA = done, sB = done + len;
                if (turnEnd > sA + 0.5 && turnEnd < sB - 0.5) {   // the turn ends inside this line: split it there
                    double t = (turnEnd - sA) / len;
                    Pose m = new Pose(a.x() + t * (p[0] - a.x()), a.y() + t * (p[1] - a.y()), h1);
                    segs.add(Paths.line(a, m).linear(headingAt(h0, dh, sA, turnEnd), h1));
                    a = m;
                    sA = turnEnd;
                }
                double hA = headingAt(h0, dh, sA, turnEnd), hB = headingAt(h0, dh, sB, turnEnd);
                Pose b = new Pose(p[0], p[1], hB);
                segs.add(Paths.line(a, b).linear(hA, hB));
                a = b;
                done = sB;
            }
        }
        double hNow = midLen >= 0.5 ? h1 : h0;   // heading at a
        double left = Math.hypot(goal.x() - a.x(), goal.y() - a.y());
        if (app[2] > 0.3 || segs.isEmpty() || left > 0.05) {
            Pose b = new Pose(goal.x(), goal.y(), h1);
            // approach: already facing the spot (planRoute made sure the turn is done). Otherwise this last bit is
            // open space (the robot can turn at the spot), so any turn still left happens here.
            double hA = app[2] > 0.3 ? h1 : hNow;
            segs.add(Paths.line(a, b).linear(hA, h1));
        }
        return segs.size() == 1 ? segs.get(0) : Paths.path(segs.toArray(new Path[0]));
    }

    /** Heading after driving s inches of the open-space part: turning by distance, finished at turnEnd. */
    private static double headingAt(double h0, double dh, double s, double turnEnd) {
        return h0 + dh * (turnEnd > 1e-6 ? Math.min(1.0, Math.max(0.0, s / turnEnd)) : 1.0);
    }

    /**
     * Points to drive through, ending at the goal: straight if clear, else around obstacle corners (1 or 2
     * detour points, shortest). Every point of every line stays at least grow (the turning circle + room) from
     * every obstacle, so the robot can turn anywhere on these lines. null = no route found.
     */
    static List<double[]> plan(double sx, double sy, double gx, double gy, double grow) {
        List<double[]> boxes = new ArrayList<>();   // the obstacles themselves: a line must stay grow away
        for (double[] o : ShootingSpots.obstacles()) boxes.add(new double[]{o[0], o[1], o[2], o[3]});
        List<double[]> out = new ArrayList<>();
        if (clear(boxes, grow, sx, sy, gx, gy)) { out.add(new double[]{gx, gy}); return out; }

        // detour points: just outside each grown box's corners, where the robot can also turn (walls included)
        double push = ShootingSpots.CORNER_PUSH_IN;
        List<double[]> corners = new ArrayList<>();
        for (double[] o : boxes) {
            double[] b = {o[0] - grow, o[1] + grow, o[2] - grow, o[3] + grow};
            double[][] cs = {{b[0] - push, b[2] - push}, {b[0] - push, b[3] + push}, {b[1] + push, b[2] - push}, {b[1] + push, b[3] + push}};
            for (double[] c : cs) if (canTurnAt(c[0], c[1], grow)) corners.add(c);
        }
        double best = Double.MAX_VALUE;
        double[] b1 = null, b2 = null;
        for (double[] c : corners) {   // one detour point
            if (!clear(boxes, grow, sx, sy, c[0], c[1]) || !clear(boxes, grow, c[0], c[1], gx, gy)) continue;
            double len = Math.hypot(c[0] - sx, c[1] - sy) + Math.hypot(gx - c[0], gy - c[1]);
            if (len < best) { best = len; b1 = c; b2 = null; }
        }
        if (b1 == null) {
            for (double[] c : corners) {   // two detour points
                if (!clear(boxes, grow, sx, sy, c[0], c[1])) continue;
                for (double[] d : corners) {
                    if (c == d || !clear(boxes, grow, c[0], c[1], d[0], d[1]) || !clear(boxes, grow, d[0], d[1], gx, gy)) continue;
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

    /** True if every point of the segment is at least dist from every box (real distance: rounded corners). */
    private static boolean clear(List<double[]> boxes, double dist, double x0, double y0, double x1, double y1) {
        for (double[] b : boxes) if (hits(b, x0, y0, x1, y1) || segBoxDist(b, x0, y0, x1, y1) < dist - 1e-6) return false;
        return true;
    }

    /** Shortest distance between a segment and a box it doesn't cross. */
    private static double segBoxDist(double[] b, double x0, double y0, double x1, double y1) {
        double d = Math.min(pointBoxDist(b, x0, y0), pointBoxDist(b, x1, y1));
        double[][] cs = {{b[0], b[2]}, {b[0], b[3]}, {b[1], b[2]}, {b[1], b[3]}};
        double dx = x1 - x0, dy = y1 - y0, l2 = dx * dx + dy * dy;
        for (double[] c : cs) {
            double t = l2 < 1e-12 ? 0 : Math.max(0, Math.min(1, ((c[0] - x0) * dx + (c[1] - y0) * dy) / l2));
            d = Math.min(d, Math.hypot(x0 + t * dx - c[0], y0 + t * dy - c[1]));
        }
        return d;
    }

    private static double pointBoxDist(double[] b, double x, double y) {
        return Math.hypot(Math.max(Math.max(b[0] - x, 0.0), x - b[1]), Math.max(Math.max(b[2] - y, 0.0), y - b[3]));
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
