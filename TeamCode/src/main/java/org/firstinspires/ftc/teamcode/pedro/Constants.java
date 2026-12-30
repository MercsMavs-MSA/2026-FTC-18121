package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Maverick.RobotSize;

public class Constants {
    // The pod offsets used before RobotSize (inches): X pod left of center, Y pod forward of center.
    public static final double OLD_X_POD_OFFSET = 2.9461084200641303;
    public static final double OLD_Y_POD_OFFSET = -2.3304221386045922;

    // ===== The two IMUs (Pinpoint and Control Hub). Copy these 5 lines from the "IMU Compare Tuner" OpMode =====
    // The HUB_ ones and IMU_WARN_DEG are only used by that tuner so far, not by TeleOp or the autos.
    public static LogoFacingDirection HUB_IMU_LOGO = LogoFacingDirection.UP;
    public static UsbFacingDirection HUB_IMU_USB = UsbFacingDirection.FORWARD;
    public static double HUB_IMU_SCALE = 1.00000;         // real degrees per degree the hub IMU reads
    public static double PINPOINT_YAW_SCALAR = 0.00000;   // 0 = goBILDA's own calibration (going back to 0 needs a robot power cycle)
    public static double IMU_WARN_DEG = 3.0;              // the two further apart than this = something is wrong

    /** Tuned Pinpoint heading scale, if there is one. Used everywhere the Pinpoint is set up. */
    public static void applyYawScalar(GoBildaPinpointDriver pinpoint) {
        if (PINPOINT_YAW_SCALAR > 0) pinpoint.setYawScalar(PINPOINT_YAW_SCALAR);
    }

    /**
     * Puts the pod offsets into localizerConfig: from RobotSize (the robot's real size, from the CAD) when
     * RobotSize.USE_POD_OFFSETS, else the old ones. Called before anything sets up the Pinpoint.
     */
    public static void applyPodOffsets() {
        localizerConfig.xPodOffset.set(RobotSize.USE_POD_OFFSETS ? RobotSize.X_POD_LEFT_IN : OLD_X_POD_OFFSET);
        localizerConfig.yPodOffset.set(RobotSize.USE_POD_OFFSETS ? RobotSize.Y_POD_FORWARD_IN : OLD_Y_POD_OFFSET);
        if (RobotSize.POD_TICKS_PER_MM > 0) {   // tuned pod resolution; 0 = the pod type's default
            localizerConfig.ticksPerUnit.set(java.util.OptionalDouble.of(RobotSize.POD_TICKS_PER_MM));
            localizerConfig.encoderResolutionUnit.set(DistanceUnit.MM);
        } else {
            localizerConfig.ticksPerUnit.set(java.util.OptionalDouble.empty());
        }
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeftDrive");
        c.frontRightName.set("frontRightDrive");
        c.backLeftName.set("backLeftDrive");
        c.backRightName.set("backRightDrive");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(OLD_X_POD_OFFSET);   // replaced by RobotSize at create() when RobotSize.USE_POD_OFFSETS
        c.yPodOffset.set(OLD_Y_POD_OFFSET);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5522162849334673);
                Controller secondaryTranslationalForward = Controller.proportional(0.20402916179202696);
                Controller primaryTranslationalLateral = Controller.proportional(1.4973323186039245);
                Controller secondaryTranslationalLateral = Controller.proportional(0.5532242822677323);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01090842568623537));
                c.brake.set(Controller.proportionalFeedforward(0.009272161833300064));

                c.headingFeedback.set(Controller.proportional(8.482303416661612));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07164244706259056, 0.005774828583504946));

                c.linearBrakeCoefficients.set(Matrix.diag(0.17273364788063364, 0.10397939518252078));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002513321709790408, 0.002206744160692868));

                c.maxAchievableForwardVelocity.set(85.21704829447586);
                c.maxAchievableStrafeVelocity.set(66.09769365133599);
                c.naturalForwardDeceleration.set(32.08040668082083);
                c.naturalStrafeDeceleration.set(71.95096347062336);
            }
    );

    public static Follower create(HardwareMap h) {
        return create(h, false);
    }

    /**
     * keepPose = true: the Pinpoint is NOT reset or recalibrated, so it keeps the pose it has been counting
     * (TeleOp right after an auto: the odometry carries on from the auto's live count).
     */
    public static Follower create(HardwareMap h, boolean keepPose) {
        applyPodOffsets();
        PinpointLocalizer.ResetMode normal = localizerConfig.resetMode.get();
        if (keepPose) localizerConfig.resetMode.set(PinpointLocalizer.ResetMode.NONE);
        try {
            Mecanum drivetrain = new ScaledMecanum(h, drivetrainConfig);   // BrownoutGuard can turn it down
            applyYawScalar(h.get(GoBildaPinpointDriver.class, localizerConfig.name.get()));
            PinpointLocalizer localizer = new PinpointLocalizer(h, localizerConfig);
            Foresight algorithm = new Foresight(foresightConfig);
            return new Follower(localizer, drivetrain, algorithm);
        } finally {
            localizerConfig.resetMode.set(normal);   // the next OpMode resets as usual
        }
    }
}