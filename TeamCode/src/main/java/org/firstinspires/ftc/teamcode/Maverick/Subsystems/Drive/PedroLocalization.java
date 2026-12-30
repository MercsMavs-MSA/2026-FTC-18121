package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Everything about using PedroPathing as the robot's localizer, kept out of Drive.
 *
 * Drive owns one of these. When PedroPathing_Localization is true and an OpMode has handed over Pedro's
 * localizer (attach(follower.localizer)), Drive's pose comes from here; otherwise Drive reads the Pinpoint
 * directly. Both read the same Pinpoint with the same pod settings (applyPodSettings), so switching mid-run
 * doesn't jump the pose.
 */
@Configurable   // Panels: PedroPathing_Localization is editable live
public class PedroLocalization {

    // true:  the pose comes from PedroPathing's localizer (the same one the autos drive with).
    // false: Drive reads the Pinpoint directly.
    // Only matters where Pedro is running (TeleOp); OpModes without Pedro always read the Pinpoint directly.
    public static boolean PedroPathing_Localization = true;

    private Localizer localizer = null;   // null = no Pedro in this OpMode

    /** Hand over Pedro's localizer (follower.localizer). */
    public void attach(Localizer pedroLocalizer) {
        localizer = pedroLocalizer;
    }

    /** True when the pose should come from Pedro's localizer this loop. */
    public boolean isActive() {
        return PedroPathing_Localization && localizer != null;
    }

    /** Update Pedro's localizer and return its pose (inches, radians). Call only when isActive(). */
    public Pose2D update() {
        // Only the localizer: follower.update() would also command the drive motors (it stops them when idle)
        localizer.update();
        Pose p = localizer.pose();
        return new Pose2D(DistanceUnit.INCH, p.x(), p.y(), AngleUnit.RADIANS, p.heading());
    }

    /** Set the pose through Pedro's localizer. Call only when isActive(). */
    public void setPose(Pose2D newPose) {
        // writes the Pinpoint too, and keeps Pedro's own copy of the pose in step
        localizer.setPose(new Pose(newPose.getX(DistanceUnit.INCH), newPose.getY(DistanceUnit.INCH),
                newPose.getHeading(AngleUnit.RADIANS)));
    }

    /**
     * ONE set of pod settings for the whole robot: PedroPathing's (pedro/Constants.localizerConfig), the
     * same ones the autos drive with. Change pod offsets / directions in pedro/Constants.java only.
     * reset = true: resets the pose to 0,0,0 and recalibrates the IMU (the robot must be still during init).
     * reset = false: keeps the pose the Pinpoint has been counting (TeleOp right after an auto).
     */
    public static void applyPodSettings(GoBildaPinpointDriver pinpoint) {
        applyPodSettings(pinpoint, true);
    }

    public static void applyPodSettings(GoBildaPinpointDriver pinpoint, boolean reset) {
        Constants.applyPodOffsets();   // RobotSize pod offsets (or the old ones)
        PinpointConfig c = Constants.localizerConfig;
        pinpoint.setOffsets(c.xPodOffset.get(), c.yPodOffset.get(), c.offsetUnits.get());
        if (c.ticksPerUnit.get().isPresent()) {
            pinpoint.setEncoderResolution(c.ticksPerUnit.get().getAsDouble(), c.encoderResolutionUnit.get());
        } else {
            pinpoint.setEncoderResolution(c.podType.get());
        }
        pinpoint.setEncoderDirections(c.xPodDirection.get(), c.yPodDirection.get());
        Constants.applyYawScalar(pinpoint);
        if (reset) pinpoint.resetPosAndIMU();
    }
}
