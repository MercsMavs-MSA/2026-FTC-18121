package org.firstinspires.ftc.teamcode.Maverick;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Autos: puts the start pose into Pedro's localizer and checks that the Pinpoint really took it.
 *
 * The Pinpoint drops a pose written while it is still calibrating (right after INIT). Writing it once at
 * START, as the autos used to, could leave the robot thinking it is at (0, 0) if START came quickly.
 * Call apply() every INIT loop (and in the first moments after START, before the robot moves): it re-writes
 * the pose every WRITE_EVERY_MS until the Pinpoint reads it back. Same idea as TeleOp's applyStartPose.
 */
public final class StartPose {

    public static final double TOL_IN = 0.5, TOL_DEG = 1.0;
    private static final double WRITE_EVERY_MS = 100.0;

    private final Follower follower;
    private final GoBildaPinpointDriver pinpoint;
    private final ElapsedTime writeTimer = new ElapsedTime();
    private boolean set = false;

    public StartPose(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
        this.pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.localizerConfig.name.get());
    }

    /**
     * Reads the localizer and, if it isn't at want, writes want (once the Pinpoint is READY, at most every
     * WRITE_EVERY_MS, or right away with force). Returns true when the Pinpoint reads back want.
     * Only updates the localizer: it never drives the motors.
     */
    public boolean apply(Pose want, boolean force) {
        follower.localizer.update();
        Pose now = follower.pose();
        boolean ready = isReady();
        double errIn = Math.hypot(now.x() - want.x(), now.y() - want.y());
        double errDeg = Math.abs(Math.toDegrees(AngleUnit.normalizeRadians(now.heading() - want.heading())));
        set = ready && errIn <= TOL_IN && errDeg <= TOL_DEG;
        if (!set && (force || (ready && writeTimer.milliseconds() >= WRITE_EVERY_MS))) {
            follower.setPose(want);
            writeTimer.reset();
        }
        return set;
    }

    public boolean isSet() { return set; }

    public boolean isReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /** For telemetry: SET, setting..., or why it is waiting. */
    public String status() {
        if (set) return "SET";
        return isReady() ? "setting..." : "Pinpoint " + pinpoint.getDeviceStatus() + ": waiting";
    }
}
