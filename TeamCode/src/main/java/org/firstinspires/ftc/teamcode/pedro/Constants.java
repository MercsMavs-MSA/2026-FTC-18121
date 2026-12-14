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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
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
        c.xPodOffset.set(2.9461084200641303);
        c.yPodOffset.set(-2.3304221386045922);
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
        PinpointLocalizer.ResetMode normal = localizerConfig.resetMode.get();
        if (keepPose) localizerConfig.resetMode.set(PinpointLocalizer.ResetMode.NONE);
        try {
            Mecanum drivetrain = new Mecanum(h, drivetrainConfig);
            PinpointLocalizer localizer = new PinpointLocalizer(h, localizerConfig);
            Foresight algorithm = new Foresight(foresightConfig);
            return new Follower(localizer, drivetrain, algorithm);
        } finally {
            localizerConfig.resetMode.set(normal);   // the next OpMode resets as usual
        }
    }
}