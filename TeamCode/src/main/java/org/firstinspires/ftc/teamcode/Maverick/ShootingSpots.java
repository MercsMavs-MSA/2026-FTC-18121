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
 * soon as the trip starts, and the turret aims, but NOTHING is fed on the way. It only feeds once the robot
 * has really ARRIVED: on the spot (SHOOT_POS_TOL_IN / SHOOT_HEADING_TOL_DEG), stopped (STOPPED_*: no sliding,
 * no turning) for FEED_SETTLE_S, the flywheel at speed and the turret aimed (see FEED_*). Then it feeds until
 * X is let go. If it gets pushed off the spot while feeding, feeding pauses until it has settled back on it.
 * Letting go of X stops everything: full driver control.
 *
 * DRIVING: the straight line to the spot when nothing is in the way, else around the obstacle corners (the
 * shortest way). The robot turns to the spot's heading WHILE driving and is done turning by TURN_DONE_FRACTION
 * of the way, so it arrives already facing the right way. Pedro's speed / acceleration are capped on the trip
 * (SPOT_MAX_*) so the wheels don't slip and skid.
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
    public static double FEED_SETTLE_S = 0.15;        // arrived AND stopped for this long before feeding
    public static boolean FEED_WAIT_FOR_SPEED = true; // also wait for the flywheel to reach the spot rpm...
    public static double FEED_SPEED_TIMEOUT_S = 1.0;  // ...but feed anyway after this long settled on the spot
    public static boolean FEED_WAIT_FOR_AIM = true;   // also wait for the turret to be aimed (ShooterCalculator.isAimed)...
    public static double FEED_AIM_TIMEOUT_S = 0.0;    // ...but feed anyway after this long settled (0 = never: always aimed)
    // "Arrived" for shooting: all of these at once (not just Pedro saying its path is over)
    public static double SHOOT_POS_TOL_IN = 1.5;      // this close to the spot...
    public static double SHOOT_HEADING_TOL_DEG = 4.0; // ...facing within this...
    public static double STOPPED_SPEED_IN_S = 2.0;    // ...moving slower than this (no skid / slide)...
    public static double STOPPED_TURN_DEG_S = 15.0;   // ...and turning slower than this
    public static double POS_TOL_TIMEOUT_S = 1.0;     // Pedro's hold can sit a bit off the spot: after holding this
                                                      // long, stopped near it (2 x SHOOT_POS_TOL_IN) is enough
    public static double PUSHED_OFF_IN = 3.0;         // feeding and pushed further than this off the spot (or moving
                                                      // faster than 3 x STOPPED_SPEED_IN_S): pause until settled again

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
    public static double LOW_BATTERY_VOLTS = 12.0;     // battery below this: always the low-battery spot
    public static double BATTERY_SMOOTHING = 0.1;      // 0-1: share of each new battery reading used (lower = steadier)
    public static double SIDE_SPLIT_Y = 72.0;          // RED frame: robot below this = bottom side, above = top side

    // ===== Going around (field obstacles, Pedro frame, the SAME for both alliances) =====
    // Each is a box: min x, max x, min y, max y. Grown by ROBOT_RADIUS_IN + CLEARANCE_IN before planning.
    public static double ROBOT_RADIUS_IN = 9.0;        // about half the robot's size
    public static double CLEARANCE_IN = 1.5;           // extra room past that
    public static double CORNER_PUSH_IN = 1.0;         // detour points sit this far outside a grown corner
    public static double RED_HIVE_MIN_X = 46.0,   RED_HIVE_MAX_X = 48.6,   RED_HIVE_MIN_Y = 50.0,   RED_HIVE_MAX_Y = 91.4;
    public static double BLUE_HIVE_MIN_X = 93.9,  BLUE_HIVE_MAX_X = 96.5,  BLUE_HIVE_MIN_Y = 50.0,  BLUE_HIVE_MAX_Y = 91.4;
    public static double SCORING_FLOWER_MIN_X = 43.4,  SCORING_FLOWER_MAX_X = 50.1,  SCORING_FLOWER_MIN_Y = 137.7, SCORING_FLOWER_MAX_Y = 141.5;
    public static double AUDIENCE_FLOWER_MIN_X = 91.15, AUDIENCE_FLOWER_MAX_X = 97.8, AUDIENCE_FLOWER_MIN_Y = 0.0, AUDIENCE_FLOWER_MAX_Y = 3.8;
    public static double RED_FLOWER_MIN_X = 0.0,   RED_FLOWER_MAX_X = 3.8,   RED_FLOWER_MIN_Y = 43.65, RED_FLOWER_MAX_Y = 50.35;
    public static double BLUE_FLOWER_MIN_X = 137.7, BLUE_FLOWER_MAX_X = 141.5, BLUE_FLOWER_MIN_Y = 91.4, BLUE_FLOWER_MAX_Y = 98.1;

    // ===== Cancel =====
    public static double STICK_CANCEL = 0.3;           // any drive stick past this cancels
    public static double TIMEOUT_S = 4.0;              // not arrived by then: cancel
    public static double STUCK_SPEED_IN_S = 2.0;       // slower than this...
    public static double STUCK_TIME_S = 0.5;           // ...for this long (before arriving): cancel
    public static double STUCK_GRACE_S = 0.4;          // no stuck check right after starting (it's speeding up)

    // ===== Driving there =====
    public static double TURN_DONE_FRACTION = 0.6;     // finish turning to the spot's heading by this share of the way
                                                       // (1 = turn the whole way, ends turning right at the spot)
    public static double SPOT_MAX_SPEED_IN_S = 55.0;   // Pedro top speed on the trip (0 = no limit). Skids / overshoots
                                                       // the spot -> lower; too slow -> raise (robot max ~85)
    public static double SPOT_MAX_ACCEL_IN_S2 = 100.0; // Pedro speed-up limit (0 = no limit): wheels spin at the start -> lower
    public static double SPOT_MAX_DECEL_IN_S2 = 0.0;   // Pedro slow-down limit (0 = Pedro's own, from tuning)

    // ===== Arriving =====
    public static double ARRIVE_IN = 1.0;              // this close (and the heading below) = Pedro switches from the path
    public static double ARRIVE_DEG = 3.0;             // to holding the spot (shooting waits for SHOOT_* / STOPPED_* above)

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
