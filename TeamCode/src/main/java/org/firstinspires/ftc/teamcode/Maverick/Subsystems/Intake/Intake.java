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
    // BLOCKER (D-pad right): blocks other robots' shots. Tune live from FTC Dashboard.
    public static double FLOWER_BLOCKER_POSITION = 0.65;
    // LIFT (D-pad left): slightly past CLOSED (0.65), to free the arm when it's stuck over the wall.
    // 0.05 = about 15 deg on a 300 deg servo. Tune live from FTC Dashboard.
    public static double FLOWER_LIFT_POSITION = 0.70;
    private final DcMotor intake;
    private final Servo flowerServo;

    private State state = State.OFF;
    private double lastPower = Double.NaN;

    /** BLOCKER / LIFT override OPEN / CLOSED while on; NONE = OPEN / CLOSED. */
    private enum FlowerOverride { NONE, BLOCKER, LIFT }

    private boolean flowerOpen = true;       // OPEN / CLOSED: the position it goes back to when BLOCKER / LIFT ends
    private FlowerOverride flowerOverride = FlowerOverride.NONE;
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
        flowerOverride = FlowerOverride.NONE;
    }

    public void setState(State newState) {
        state = newState;
    }

    public State getState() {
        return state;
    }

    /** OPEN or CLOSED (also ends BLOCKER / LIFT). */
    public void setFlowerOpen(boolean open) {
        flowerOpen = open;
        flowerOverride = FlowerOverride.NONE;
    }

    /** OPEN <-> CLOSED. From BLOCKER / LIFT: ends it and flips the position it came from. */
    public void toggleFlower() {
        flowerOpen = !flowerOpen;
        flowerOverride = FlowerOverride.NONE;
    }

    /** Into BLOCKER, or back out of it to the OPEN / CLOSED position it came from. From LIFT: into BLOCKER. */
    public void toggleFlowerBlocker() {
        flowerOverride = flowerOverride == FlowerOverride.BLOCKER ? FlowerOverride.NONE : FlowerOverride.BLOCKER;
    }

    /** Into LIFT, or back out of it to the OPEN / CLOSED position it came from. From BLOCKER: into LIFT. */
    public void toggleFlowerLift() {
        flowerOverride = flowerOverride == FlowerOverride.LIFT ? FlowerOverride.NONE : FlowerOverride.LIFT;
    }

    /** OPEN / CLOSED, ignoring BLOCKER / LIFT. */
    public boolean isFlowerOpen() {
        return flowerOpen;
    }

    public boolean isFlowerBlocking() {
        return flowerOverride == FlowerOverride.BLOCKER;
    }

    public boolean isFlowerLifted() {
        return flowerOverride == FlowerOverride.LIFT;
    }

    private double flowerTargetPosition() {
        switch (flowerOverride) {
            case BLOCKER: return FLOWER_BLOCKER_POSITION;
            case LIFT:    return FLOWER_LIFT_POSITION;
            default:      return flowerOpen ? FLOWER_OPEN_POSITION : FLOWER_CLOSED_POSITION;
        }
    }

    private String flowerName() {
        switch (flowerOverride) {
            case BLOCKER: return "BLOCKER";
            case LIFT:    return "LIFT";
            default:      return flowerOpen ? "OPEN" : "CLOSED";
        }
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
        telemetry.addData("Flower", "%s (servo %.3f)", flowerName(), flowerTargetPosition());
    }
}