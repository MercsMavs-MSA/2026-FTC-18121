package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Drive.BrownoutGuard;

/**
 * Pedro's mecanum drivetrain, but every wheel power is multiplied by BrownoutGuard.driveScale() (1.0 unless
 * TeleOp's brownout guard has turned the drive down). Autos never update the guard, so it stays 1.0 there.
 */
public class ScaledMecanum extends Mecanum {

    public ScaledMecanum(HardwareMap map, MecanumConfig config) {
        super(map, config);
    }

    @Override
    public void drive(DrivePowers powers, boolean manual) {
        double s = BrownoutGuard.driveScale();
        if (s < 0.999) {
            // Pedro normalizes wheel powers to at most 1, so scaling the inputs alone could be undone.
            // Scale so the biggest wheel ends up at exactly s times what it would have been.
            double max = 1.0;
            for (double w : computeWheelPowersUnnormalized(powers)) max = Math.max(max, Math.abs(w));
            double k = s / max;
            powers = new DrivePowers(powers.forward() * k, powers.strafe() * k, powers.turn() * k);
        }
        super.drive(powers, manual);
    }
}
