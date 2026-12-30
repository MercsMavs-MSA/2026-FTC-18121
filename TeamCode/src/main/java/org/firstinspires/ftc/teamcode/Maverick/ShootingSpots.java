package org.firstinspires.ftc.teamcode.Maverick;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * TESTING: settings for the TeleOp auto-drive to a shooting spot (Subsystems/Drive/ShootingSpotDrive).
 * Everything here is editable live in Panels / Dashboard. Panels edits are lost when the app restarts:
 * copy final numbers into this file.
 *
 * CONTROLS (driver, gamepad 1; buttons below):
 *   X (hold)                    drive to the best normal spot on our side, then hold it while X is held
 *   X tap once, then hold       drive to the DOUBLE-TAP spot instead (tap = shorter than TAP_MAX_MS; then
 *                               press and hold within TAP_WINDOW_MS of letting go)
 *   Right stick press           this trip goes to the OTHER side (the robot is on the side where the HIVE is
 *                               tipped DOWN). Press before or while holding X; it clears when X is released.
 *   Let go of X / move a stick  cancel: back to normal driving
 *
 * SHOOTING (SHOOT_AT_SPOT): the flywheel revs up to the spot's own rpm (the *_RPM below, NOT the shot map) as
 * soon as the trip starts, and the turret aims. Once the robot is holding the spot (and the flywheel is at
 * speed and the turret aimed, see FEED_*), it feeds until X is let go. Letting go of X stops everything: full driver control.
 *
 * WHICH SPOT: tap then hold -> the double-tap spot. Otherwise battery under LOW_BATTERY_VOLTS -> the low-battery
 * spot, always. Otherwise the nearer of the 2 normal spots. Side: the robot's own half (y below / above
 * SIDE_SPLIT_Y), or the other half after a right stick press.
 *
 * All spots are RED, Pedro frame (inches / degrees). BLUE uses them turned half a turn about the field center:
 * (144 - x, 144 - y, heading + 180).
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
public class ShootingSpots {

    // ===== Main toggle =====
    public static boolean ENABLED = true;

    // ===== Controls =====
    public enum Button {
        NONE, A, B, X, Y, DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT,
        LEFT_BUMPER, RIGHT_BUMPER, LEFT_STICK_BUTTON, RIGHT_STICK_BUTTON, BACK, START, TOUCHPAD
    }
    public static Button DRIVE_BUTTON = Button.X;                       // hold = drive to a spot
    public static Button OTHER_SIDE_BUTTON = Button.RIGHT_STICK_BUTTON; // press = this trip goes to the other side
    public static double TAP_MAX_MS = 200.0;      // a press shorter than this is a TAP. Holding longer starts the
                                                  // drive (so the robot waits this long after X before moving)
    public static double TAP_WINDOW_MS = 400.0;   // after a tap, press and hold within this = the double-tap spot

    // ===== Shooting at the spot =====
    public static boolean SHOOT_AT_SPOT = true;       // false = only drive and hold, no rev / feed
    public static double FEED_SETTLE_S = 0.15;        // after arriving, wait this long before feeding
    public static boolean FEED_WAIT_FOR_SPEED = true; // also wait for the flywheel to reach the spot rpm...
    public static double FEED_SPEED_TIMEOUT_S = 1.0;  // ...but feed anyway after this long holding the spot
    public static boolean FEED_WAIT_FOR_AIM = true;   // also wait for the turret to be aimed (ShooterCalculator.isAimed)...
    public static double FEED_AIM_TIMEOUT_S = 1.0;    // ...but feed anyway after this long holding the spot
    // STOPPED before feeding (no skid-and-shoot): the robot must be slower than both of these for FEED_SETTLE_S.
    // The speed / aim timeouts above also only count while it's stopped. Never feeds while it's sliding.
    public static double STOPPED_SPEED_IN_S = 2.5;    // moving slower than this...
    public static double STOPPED_TURN_DEG_S = 15.0;   // ...and turning slower than this
    public static double SHOOT_POS_TOL_IN = 2.0;      // and this close to the spot / facing within SHOOT_HEADING_TOL_DEG...
    public static double SHOOT_HEADING_TOL_DEG = 5.0;
    public static double OFF_SPOT_OK_S = 1.0;         // ...unless it's been stopped this long (Pedro's hold sits a bit off)

    // ===== Spot rpm (true wheel rpm). Worked out from the shot map as it is now (modifiers 265 / 160 / 110,
    //       top-close trim +20) at each spot's distance to its CELL. Same for blue (mirrored). =====
    public static double RED_BOTTOM_DOUBLE_RPM = 3161;    // 55.4 in
    public static double RED_BOTTOM_1_RPM = 3073;         // 50.2 in
    public static double RED_BOTTOM_2_RPM = 3102;         // 51.9 in
    public static double RED_BOTTOM_LOW_BATT_RPM = 2964;  // 33.5 in
    public static double RED_TOP_DOUBLE_RPM = 3054;       // 47.7 in
    public static double RED_TOP_1_RPM = 3077;            // 49.4 in
    public static double RED_TOP_2_RPM = 3044;            // 45.2 in
    public static double RED_TOP_LOW_BATT_RPM = 2979;     // 32.8 in

    // ===== RED BOTTOM side spots (heading 90) =====
    public static double RED_BOTTOM_DOUBLE_X = 82.9699738903394,   RED_BOTTOM_DOUBLE_Y = 8.18472584856397,   RED_BOTTOM_DOUBLE_DEG = 90;
    public static double RED_BOTTOM_1_X = 54.70691906005221,       RED_BOTTOM_1_Y = 8.18472584856397,        RED_BOTTOM_1_DEG = 90;
    public static double RED_BOTTOM_2_X = 30.69255874673628,       RED_BOTTOM_2_Y = 14.834856396866842,      RED_BOTTOM_2_DEG = 90;
    public static double RED_BOTTOM_LOW_BATT_X = 56.923629242819835, RED_BOTTOM_LOW_BATT_Y = 24.81005221932115, RED_BOTTOM_LOW_BATT_DEG = 90;

    // ===== RED TOP side spots (heading 270) =====
    public static double RED_TOP_DOUBLE_X = 58.58616187989556,     RED_TOP_DOUBLE_Y = 133.42885117493472,    RED_TOP_DOUBLE_DEG = 270;
    public static double RED_TOP_1_X = 86.29503916449087,          RED_TOP_1_Y = 127.14817232375978,         RED_TOP_1_DEG = 270;
    public static double RED_TOP_2_X = 30.507832898172335,         RED_TOP_2_Y = 120.68276762402087,         RED_TOP_2_DEG = 270;
    public static double RED_TOP_LOW_BATT_X = 56.184725848563964,  RED_TOP_LOW_BATT_Y = 118.46605744125327,  RED_TOP_LOW_BATT_DEG = 270;

    // ===== Spot choice =====
    public static double LOW_BATTERY_VOLTS = 11.0;     // battery below this: always the low-battery spot (read while driving
                                                       // with the flywheel on, so well under the resting voltage)
    public static double BATTERY_SMOOTHING = 0.1;      // 0-1: share of each new battery reading used (lower = steadier)
    public static double SIDE_SPLIT_Y = 72.0;          // RED frame: robot below this = bottom side, above = top side

    // ===== Going around (field obstacles, Pedro frame, the SAME for both alliances) =====
    // Each is a box: min x, max x, min y, max y. The robot is checked as its REAL rectangle (RobotSize, with the
    // flower arm DOWN), at the heading it has at each point of the route, against these boxes and the walls:
    //  - straight to the spot, turning on the way, whenever the robot fits (most trips);
    //  - else around 1 or 2 obstacle corners, turning where there's room for it;
    //  - only if neither fits: straight out WITHOUT turning to open space, turn there, straight in.
    // A spot that would park the robot touching something is moved off it (up to 3 in).
    // No route that keeps the robot off everything -> "NO ROUTE" and it doesn't move.
    public static double ROBOT_RADIUS_IN = 9.0;        // NOT used any more for planning (the real rectangle is)
    public static double CLEARANCE_IN = 1.5;           // room kept between the robot and an obstacle
    public static double WALL_CLEARANCE_IN = 0.25;     // room kept between the robot and a wall (spots sit by walls)
    public static double CORNER_PUSH_IN = 1.0;         // detour points sit this far outside a grown corner
    public static double TURN_DONE_FRACTION = 0.8;     // finish turning by this share of the open-space part
    public static double MIN_TURN_IN = 4.0;            // a big turn needs at least this much open-space driving
    public static double ESCAPE_MAX_IN = 36.0;         // furthest it looks for a place to turn, from the start / spot
    // Same frame as the walls (RobotSize.WALL_MIN_IN / WALL_MAX_IN) and the aim points: centered on 72.
    public static double RED_HIVE_MIN_X = 46.75,   RED_HIVE_MAX_X = 49.35,   RED_HIVE_MIN_Y = 51.30,   RED_HIVE_MAX_Y = 92.70;
    public static double BLUE_HIVE_MIN_X = 94.65,  BLUE_HIVE_MAX_X = 97.25,  BLUE_HIVE_MIN_Y = 51.30,  BLUE_HIVE_MAX_Y = 92.70;
    public static double SCORING_FLOWER_MIN_X = 44.80,  SCORING_FLOWER_MAX_X = 51.50,  SCORING_FLOWER_MIN_Y = 138.95, SCORING_FLOWER_MAX_Y = 142.75;
    public static double AUDIENCE_FLOWER_MIN_X = 92.55, AUDIENCE_FLOWER_MAX_X = 99.20, AUDIENCE_FLOWER_MIN_Y = 1.25, AUDIENCE_FLOWER_MAX_Y = 5.05;
    public static double RED_FLOWER_MIN_X = 1.25,   RED_FLOWER_MAX_X = 5.05,   RED_FLOWER_MIN_Y = 44.75, RED_FLOWER_MAX_Y = 51.45;
    public static double BLUE_FLOWER_MIN_X = 138.95, BLUE_FLOWER_MAX_X = 142.75, BLUE_FLOWER_MIN_Y = 92.50, BLUE_FLOWER_MAX_Y = 99.20;

    // ===== Cancel =====
    public static double STICK_CANCEL = 0.3;           // any drive stick pushed past this cancels (one still held
                                                       // from driving when X is pressed doesn't, until it's let go)
    public static double TIMEOUT_S = 8.0;              // not arrived by then: cancel (stuck is caught much sooner, below)
    public static double STUCK_SPEED_IN_S = 2.0;       // slower than this...
    public static double STUCK_TURN_DEG_S = 20.0;      // ...and turning slower than this...
    public static double STUCK_TIME_S = 0.5;           // ...for this long (before arriving): cancel
    public static double STUCK_GRACE_S = 0.4;          // no stuck check right after starting (it's speeding up)

    // ===== Arriving =====
    public static double ARRIVE_IN = 1.0;              // this close (and the heading below) = arrived: hold the spot
    public static double ARRIVE_DEG = 3.0;

    // ===== Helpers =====

    /** True while the given button is held. */
    public static boolean held(Gamepad g, Button b) {
        switch (b) {
            case A: return g.a;
            case B: return g.b;
            case X: return g.x;
            case Y: return g.y;
            case DPAD_UP: return g.dpad_up;
            case DPAD_DOWN: return g.dpad_down;
            case DPAD_LEFT: return g.dpad_left;
            case DPAD_RIGHT: return g.dpad_right;
            case LEFT_BUMPER: return g.left_bumper;
            case RIGHT_BUMPER: return g.right_bumper;
            case LEFT_STICK_BUTTON: return g.left_stick_button;
            case RIGHT_STICK_BUTTON: return g.right_stick_button;
            case BACK: return g.back;
            case START: return g.start;
            case TOUCHPAD: return g.touchpad;
            default: return false;
        }
    }

    public enum Kind { DOUBLE_TAP, NORMAL_1, NORMAL_2, LOW_BATTERY }

    /** A spot in RED coordinates: {x, y, heading deg, rpm}. */
    public static double[] redSpot(boolean top, Kind k) {
        if (top) {
            switch (k) {
                case DOUBLE_TAP: return new double[]{RED_TOP_DOUBLE_X, RED_TOP_DOUBLE_Y, RED_TOP_DOUBLE_DEG, RED_TOP_DOUBLE_RPM};
                case NORMAL_1: return new double[]{RED_TOP_1_X, RED_TOP_1_Y, RED_TOP_1_DEG, RED_TOP_1_RPM};
                case NORMAL_2: return new double[]{RED_TOP_2_X, RED_TOP_2_Y, RED_TOP_2_DEG, RED_TOP_2_RPM};
                default: return new double[]{RED_TOP_LOW_BATT_X, RED_TOP_LOW_BATT_Y, RED_TOP_LOW_BATT_DEG, RED_TOP_LOW_BATT_RPM};
            }
        }
        switch (k) {
            case DOUBLE_TAP: return new double[]{RED_BOTTOM_DOUBLE_X, RED_BOTTOM_DOUBLE_Y, RED_BOTTOM_DOUBLE_DEG, RED_BOTTOM_DOUBLE_RPM};
            case NORMAL_1: return new double[]{RED_BOTTOM_1_X, RED_BOTTOM_1_Y, RED_BOTTOM_1_DEG, RED_BOTTOM_1_RPM};
            case NORMAL_2: return new double[]{RED_BOTTOM_2_X, RED_BOTTOM_2_Y, RED_BOTTOM_2_DEG, RED_BOTTOM_2_RPM};
            default: return new double[]{RED_BOTTOM_LOW_BATT_X, RED_BOTTOM_LOW_BATT_Y, RED_BOTTOM_LOW_BATT_DEG, RED_BOTTOM_LOW_BATT_RPM};
        }
    }

    /** The spot for this alliance: {x, y, heading rad, rpm}. Blue = red turned half a turn (same rpm). */
    public static double[] spot(FieldConstants.Alliance a, boolean redTop, Kind k) {
        double[] r = redSpot(redTop, k);
        if (a == FieldConstants.Alliance.RED) return new double[]{r[0], r[1], Math.toRadians(r[2]), r[3]};
        return new double[]{2 * FieldConstants.FIELD_CENTER - r[0], 2 * FieldConstants.FIELD_CENTER - r[1],
                Math.toRadians(r[2] + 180.0), r[3]};
    }

    /** Obstacle boxes {minX, maxX, minY, maxY}, NOT grown. */
    public static double[][] obstacles() {
        return new double[][]{
                {RED_HIVE_MIN_X, RED_HIVE_MAX_X, RED_HIVE_MIN_Y, RED_HIVE_MAX_Y},
                {BLUE_HIVE_MIN_X, BLUE_HIVE_MAX_X, BLUE_HIVE_MIN_Y, BLUE_HIVE_MAX_Y},
                {SCORING_FLOWER_MIN_X, SCORING_FLOWER_MAX_X, SCORING_FLOWER_MIN_Y, SCORING_FLOWER_MAX_Y},
                {AUDIENCE_FLOWER_MIN_X, AUDIENCE_FLOWER_MAX_X, AUDIENCE_FLOWER_MIN_Y, AUDIENCE_FLOWER_MAX_Y},
                {RED_FLOWER_MIN_X, RED_FLOWER_MAX_X, RED_FLOWER_MIN_Y, RED_FLOWER_MAX_Y},
                {BLUE_FLOWER_MIN_X, BLUE_FLOWER_MAX_X, BLUE_FLOWER_MIN_Y, BLUE_FLOWER_MAX_Y},
        };
    }
}
