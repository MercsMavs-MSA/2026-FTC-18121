package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config   // FLOWER_OPEN_POSITION / FLOWER_CLOSED_POSITION can be changed live from FTC Dashboard
public class Intake {

    public enum State {
        OFF,
        INTAKING,
        REVERSING
    }

    public static double INTAKE_MAX_POWER = -1.0;
    public static double REVERSE_POWER = 1.0;

    public static double FLOWER_OPEN_POSITION = 0.348;
    public static double FLOWER_CLOSED_POSITION = 0.65;
    // BLOCKER: the arm a little down from OPEN (up), to block other robots' shots. 0.415 = about 20 deg
    // toward CLOSED on a 300 deg servo (0.067 of its travel). Tune live from FTC Dashboard.
    public static double FLOWER_BLOCKER_POSITION = 0.5467;
    private final DcMotor intake;
    private final Servo flowerServo;

    private State state = State.OFF;
    private double lastPower = Double.NaN;

    private boolean flowerOpen = true;       // OPEN / CLOSED: the position it goes back to when BLOCKER ends
    private boolean flowerBlocker = false;   // true = BLOCKER position (overrides OPEN / CLOSED)
    private boolean flowerEnabled = false;   // false until start(): nothing moves in INIT
    private double lastFlowerPosition = Double.NaN;

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intakeMotor");
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setPower(0);

        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
    }

    //call at START, not INIT
    public void start() {
        flowerEnabled = true;
        flowerOpen = true;
        flowerBlocker = false;
    }

    public void setState(State newState) {
        state = newState;
    }

    public State getState() {
        return state;
    }

    /** OPEN or CLOSED (also ends BLOCKER). */
    public void setFlowerOpen(boolean open) {
        flowerOpen = open;
        flowerBlocker = false;
    }

    /** OPEN <-> CLOSED. From BLOCKER: ends it and flips the position it came from. */
    public void toggleFlower() {
        flowerOpen = !flowerOpen;
        flowerBlocker = false;
    }

    /** Into BLOCKER, or back out of it to the OPEN / CLOSED position it came from. */
    public void toggleFlowerBlocker() {
        flowerBlocker = !flowerBlocker;
    }

    /** OPEN / CLOSED, ignoring BLOCKER (BLOCKER sits near OPEN). */
    public boolean isFlowerOpen() {
        return flowerOpen;
    }

    public boolean isFlowerBlocking() {
        return flowerBlocker;
    }

    private double flowerTargetPosition() {
        if (flowerBlocker) return FLOWER_BLOCKER_POSITION;
        return flowerOpen ? FLOWER_OPEN_POSITION : FLOWER_CLOSED_POSITION;
    }

    private double intakeScale = 1.0;   // fraction of INTAKE_MAX_POWER used while INTAKING

    /** INTAKING runs at this fraction of INTAKE_MAX_POWER (0..1) until clearIntakeScale() (autos: per flower). */
    public void setIntakeScale(double scale) {
        intakeScale = scale;
    }

    /** Back to full INTAKE_MAX_POWER. */
    public void clearIntakeScale() {
        intakeScale = 1.0;
    }

    public void update() {
        double power;
        switch (state) {
            case INTAKING:
                power = INTAKE_MAX_POWER * intakeScale;
                break;
            case REVERSING:
                power = REVERSE_POWER;
                break;
            default:
                power = 0.0;
                break;
        }
        if (power != lastPower) {
            intake.setPower(power);
            lastPower = power;
        }

        if (flowerEnabled) {
            double position = flowerTargetPosition();
            if (position != lastFlowerPosition) {
                flowerServo.setPosition(position);
                lastFlowerPosition = position;
            }
        }
    }

    public void stop() {
        state = State.OFF;
        update();
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake", state);
        telemetry.addData("Flower", "%s (servo %.3f)",
                flowerBlocker ? "BLOCKER" : flowerOpen ? "OPEN" : "CLOSED", flowerTargetPosition());
    }
}