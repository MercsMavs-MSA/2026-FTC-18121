package org.firstinspires.ftc.teamcode.Maverick.Tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Maverick.Subsystems.Intake.Intake;

/**
 * Find the real flower UP / DOWN servo positions.
 *
 * Nothing moves until you press a button. Nudge the servo until the flower is just UP (not straining
 * against anything), note the number, then do the same for DOWN. If the servo buzzes / hums, it's
 * pushing a hard stop: back off 0.02-0.03.
 *
 * CONTROLS (gamepad1)
 *   D-pad up / down       +0.01 / -0.01
 *   D-pad right / left    +0.05 / -0.05
 *   Triangle (Y)          go to Intake.FLOWER_OPEN_POSITION
 *   Cross (A)             go to Intake.FLOWER_CLOSED_POSITION
 *   Square (X)            save current position as OPEN (this run only)
 *   Circle (B)            save current position as CLOSED (this run only)
 *
 * Copy the final numbers into Intake.FLOWER_OPEN_POSITION / FLOWER_CLOSED_POSITION.
 */
@TeleOp(name = "Flower Servo Tuner", group = "Tuning")
public class FlowerServoTuner extends LinearOpMode {

    @Override
    public void runOpMode() {
        Servo flower = hardwareMap.get(Servo.class, "flowerServo");
        double position = 0.5;
        boolean moved = false;

        telemetry.addLine("Press START. Servo won't move until you press a button.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpadUpWasPressed())    { position += 0.01; moved = true; }
            if (gamepad1.dpadDownWasPressed())  { position -= 0.01; moved = true; }
            if (gamepad1.dpadRightWasPressed()) { position += 0.05; moved = true; }
            if (gamepad1.dpadLeftWasPressed())  { position -= 0.05; moved = true; }
            if (gamepad1.yWasPressed()) { position = Intake.FLOWER_OPEN_POSITION; moved = true; }
            if (gamepad1.aWasPressed()) { position = Intake.FLOWER_CLOSED_POSITION; moved = true; }
            if (gamepad1.xWasPressed()) Intake.FLOWER_OPEN_POSITION = position;
            if (gamepad1.bWasPressed()) Intake.FLOWER_CLOSED_POSITION = position;

            position = Math.max(0.0, Math.min(1.0, position));
            position = Math.round(position * 100.0) / 100.0;
            if (moved) flower.setPosition(position);

            telemetry.addData("Servo position", moved ? String.format("%.2f", position) : "not moved yet (0.50 next)");
            telemetry.addData("OPEN  (Triangle go / Square save)", "%.2f", Intake.FLOWER_OPEN_POSITION);
            telemetry.addData("CLOSED (Cross go / Circle save)", "%.2f", Intake.FLOWER_CLOSED_POSITION);
            telemetry.addLine("D-pad up/down ±0.01, right/left ±0.05");
            telemetry.addLine("Buzzing = pushing a hard stop: back off a bit");
            telemetry.update();
        }
    }
}
