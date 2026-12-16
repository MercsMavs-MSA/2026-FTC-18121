package org.firstinspires.ftc.teamcode.Maverick.Subsystems.Intake;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config   // FLOWER_OPEN_POSITION / FLOWER_CLOSED_POSITION can be changed live from FTC Dashboard
@Configurable   // Panels: settings editable live
public class Intake {

    public enum State {
        OFF,
        INTAKING,
        REVERSING
    }

    public static double INTAKE_MAX_POWER = -1.0;
    public static double REVERSE_POWER = 1.0;

    // BATTERY COMPENSATION: power is a fraction of the battery voltage, so the same power runs the intake
    // ~10% slower on a tired battery. With this on, the power is scaled by COMP_REF_VOLTS / battery volts,
    // so the motor gets the same voltage on any battery. Power can't go past 1.0, so below COMP_REF_VOLTS
    // a full-power command stays at full power (it can only turn DOWN a fresher battery, never boost a tired
    // one). Pick COMP_REF_VOLTS a little under a charged battery. Intake only (the transfer is not changed).
    public static boolean VOLTAGE_COMP = true;
    public static double COMP_REF_VOLTS = 12.0;
    public static double VOLTS_READ_MS = 250.0;   // battery read this often (each read is a slow hub call)

    public static double FLOWER_OPEN_POSITION = 0.348;
    public static double FLOWER_CLOSED_POSITION = 0.65;
    // BLOCKER: the arm a little down from OPEN (up), to block other robots' shots. 0.415 = about 20 deg
    // toward CLOSED on a 300 deg servo (0.067 of its travel). Tune live from FTC Dashboard.
    public static double FLOWER_BLOCKER_POSITION = 0.5467;
    private final DcMotor intake;
    private final Servo flowerServo;
    private VoltageSensor battery = null;   // null: no sensor found, no compensation
    private double volts = Double.NaN;
    private final ElapsedTime voltTimer = new ElapsedTime();
    private double appliedPower = 0.0;      // after compensation, for telemetry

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

        for (VoltageSensor v : hardwareMap.voltageSensor) {
            if (v.getVoltage() > 0) { battery = v; break; }
        }
        if (battery != null) volts = battery.getVoltage();
        voltTimer.reset();
    }

    /** power scaled so the motor sees COMP_REF_VOLTS whatever the battery is at (see VOLTAGE_COMP). */
    private double compensate(double power) {
        if (!VOLTAGE_COMP || power == 0.0 || battery == null) return power;
        if (voltTimer.milliseconds() >= VOLTS_READ_MS) {
            double v = battery.getVoltage();
            if (v > 1.0) volts = v;            // ignore a bad 0 reading
            voltTimer.reset();
        }
        if (Double.isNaN(volts) || volts < 1.0) return power;
        return Range.clip(power * COMP_REF_VOLTS / volts, -1.0, 1.0);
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
        power = compensate(power);
        appliedPower = power;
        // only re-send on a real change (the voltage moves the power a little every read)
        if (Double.isNaN(lastPower) || Math.abs(power - lastPower) > 0.005 || (power == 0.0) != (lastPower == 0.0)) {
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
        telemetry.addData("Intake", VOLTAGE_COMP && battery != null
                ? String.format("%s (power %.2f, battery %.2f V, comp to %.1f V)", state, appliedPower, volts, COMP_REF_VOLTS)
                : String.format("%s (power %.2f, no battery comp)", state, appliedPower));
        telemetry.addData("Flower", "%s (servo %.3f)",
                flowerBlocker ? "BLOCKER" : flowerOpen ? "OPEN" : "CLOSED", flowerTargetPosition());
    }
}