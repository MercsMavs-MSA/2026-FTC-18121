package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.Localizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Maverick.PoseHandoff;
import org.firstinspires.ftc.teamcode.Maverick.Robot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

@Configurable   // Panels: the drive powers are editable live
public class Drive {

    // The PedroPathing localizer and its on/off switch (PedroPathing_Localization) live in PedroLocalization.java
    public static double MAX_DRIVE_POWER = 0.8;
    public static double SLOW_DRIVE_POWER = 0.3;
    public static double TURN_SCALE = 0.9;
    public static double STICK_EXPONENT = 1;    // 1 = linear, 2 = squared, 3 = cubic

    private final DcMotor frontLeftDrive;
    private final DcMotor frontRightDrive;
    private final DcMotor backLeftDrive;
    private final DcMotor backRightDrive;
    private final GoBildaPinpointDriver pinpoint;
    private final PedroLocalization pedro = new PedroLocalization();

    private Pose2D pose = new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0);

    // Field heading pointing straight away from the drivers (Pedro frame: red 0, blue 180 deg)
    private double driverForwardRad = 0.0;

    public Drive(HardwareMap hardwareMap) {
        this(hardwareMap, false);
    }

    /** keepPose = true: don't reset the Pinpoint (TeleOp after an auto keeps the auto's live odometry count). */
    public Drive(HardwareMap hardwareMap, boolean keepPose) {
        frontLeftDrive = hardwareMap.get(DcMotor.class, "frontLeftDrive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "frontRightDrive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "backLeftDrive");
        backRightDrive = hardwareMap.get(DcMotor.class, "backRightDrive");

        backRightDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.REVERSE);

        // Direct power, not the hub's velocity loop: the velocity loop's soft default tuning ramps the
        // wheels toward the target speed, which makes starting and stopping feel slow and slippery.
        // With BRAKE below, letting go of the stick now stops the robot hard.
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        PedroLocalization.applyPodSettings(pinpoint, !keepPose);   // pod settings come from pedro/Constants.java
    }


    /** Give Drive Pedro's localizer (follower.localizer), so PedroPathing_Localization can use it. */
    public void usePedroLocalizer(Localizer localizer) {
        pedro.attach(localizer);
    }

    /** True when this loop's pose comes from Pedro's localizer. */
    public boolean usingPedroLocalizer() {
        return pedro.isActive();
    }

    public void updatePose() {
        if (pedro.isActive()) {
            pose = pedro.update();
        } else {
            pinpoint.update();
            pose = pinpoint.getPosition();
        }
    }

    public void setPose(Pose2D newPose) {
        if (pedro.isActive()) {
            pedro.setPose(newPose);
        } else {
            pinpoint.setPosition(newPose);
        }
        pose = newPose;
    }

    /**
     * For autos where Pedro owns the odometry: refresh the cached pose (used by the Shooter to aim and by
     * saveForTeleop) WITHOUT touching the Pinpoint. Pedro's frame is the same field frame as FieldConstants.
     */
    public void setCachedPose(double xIn, double yIn, double headingRad) {
        pose = new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.RADIANS, headingRad);
    }

    public void setDriverForward(double rad) {
        driverForwardRad = rad;
    }

    /** Press with the robot facing straight away from the drivers. */
    public void resetHeading() {
        pinpoint.setHeading(driverForwardRad, AngleUnit.RADIANS);
    }

    /** Old autos only (TestCode): the current autos call PoseHandoff.save every loop instead. */
    public void saveForTeleop() {
        PoseHandoff.saveNow(getX(), getY(), getHeadingRad(), 0.0, Robot.ALLIANCE);
    }

    /** The Pinpoint has finished calibrating and is tracking (only then does setPose stick). */
    public boolean isOdometryReady() {
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    public String odometryStatus() {
        return String.valueOf(pinpoint.getDeviceStatus());
    }

    public Pose2D getPose() { return pose; }
    public double getX() { return pose.getX(DistanceUnit.INCH); }
    public double getY() { return pose.getY(DistanceUnit.INCH); }
    public double getHeadingRad() { return pose.getHeading(AngleUnit.RADIANS); }

    /**
     * How fast the robot is turning right now, rad/s (+ = CCW), straight from the Pinpoint (its IMU), so it has
     * none of the lag of working it out from the heading change. Fresh in both localizer modes: Pedro's
     * localizer reads the same Pinpoint every loop. NaN if the reading isn't usable.
     */
    public double getTurnRateRadS() {
        try {
            double w = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
            return Double.isFinite(w) && Math.abs(w) < 4 * Math.PI ? w : Double.NaN;
        } catch (RuntimeException e) {
            return Double.NaN;
        }
    }

    public void teleopDrive(double leftStickY, double leftStickX, double rightStickX,
                            boolean robotRelative, boolean slowMode) {
        double forward = leftStickY; //shape(leftStickY);
        double right = -leftStickX; //shape(-leftStickX);
        double rotate = shape(-rightStickX) * TURN_SCALE;
        double cap = (slowMode ? SLOW_DRIVE_POWER : MAX_DRIVE_POWER) * BrownoutGuard.driveScale();   // TESTING: brownout guard

        if (robotRelative) {
            drive(forward, right, rotate, cap);
        } else {
            driveFieldRelative(forward, right, rotate, cap);
        }
    }

    public void stop() {
        drive(0, 0, 0, 0);
    }

    private void driveFieldRelative(double forward, double right, double rotate, double maxSpeed) {
        // First, convert direction being asked to drive to polar coordinates (0 deg = Forward)
        double theta = Math.atan2(right, forward);
        double r = Math.hypot(right, forward);

        // Second, rotate angle by the angle the robot is pointing
        theta = AngleUnit.normalizeRadians(theta + getHeadingRad() - driverForwardRad);

        // Third, convert back to Cartesian (cos for forward, sin for right)
        double newForward = r * Math.cos(theta);
        double newRight = r * Math.sin(theta);

        // Finally, call the drive method with robot relative forward and right amounts
        drive(newForward, newRight, rotate, maxSpeed);
    }

    public void drive(double forward, double right, double rotate, double maxSpeed) {
        // This calculates the power needed for each wheel based on the amount of forward,
        // strafe right, and rotate
        double frontLeftPower = forward + right + rotate;
        double frontRightPower = forward - right - rotate;
        double backRightPower = forward + right - rotate;
        double backLeftPower = forward - right + rotate;

        double maxPower = 1.0;

        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));

        frontLeftDrive.setPower(maxSpeed * (frontLeftPower / maxPower));
        frontRightDrive.setPower(maxSpeed * (frontRightPower / maxPower));
        backLeftDrive.setPower(maxSpeed * (backLeftPower / maxPower));
        backRightDrive.setPower(maxSpeed * (backRightPower / maxPower));
    }

    // Keeps the sign, bends the response so small stick movements give small powers.
    private static double shape(double x) {
        return Math.signum(x) * Math.pow(Math.abs(x), STICK_EXPONENT);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Pose", "x %.1f in  y %.1f in  h %.1f deg  (%s)",
                getX(), getY(), pose.getHeading(AngleUnit.DEGREES),
                usingPedroLocalizer() ? "PedroPathing localizer" : "Pinpoint direct");
    }
}