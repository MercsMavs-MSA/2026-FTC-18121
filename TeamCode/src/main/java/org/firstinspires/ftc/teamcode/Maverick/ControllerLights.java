package org.firstinspires.ftc.teamcode.Maverick;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.Gamepad;

/**
 * TESTING: the PS4 / PS5 controller light bar shows what the robot is doing, so the driver doesn't have to
 * read telemetry. Highest priority first:
 *   PURPLE    auto-drive (X) is driving to a shooting spot
 *   GREEN     shooting, flywheel at speed AND turret aimed: safe to feed
 *   YELLOW    shooting, still revving or aiming
 *   ALLIANCE  (red / blue) anything else: driving, intaking
 * Logitech / Xbox controllers have no light bar: nothing happens on those. A new color is only sent when
 * it changes (each send is a message to the controller). Every color is editable in Panels (0-1 each).
 */
@Config         // FTC Dashboard
@Configurable   // Panels: editable live
public class ControllerLights {

    public static boolean ENABLED = true;

    public static double RED_R = 1.0,     RED_G = 0.0,     RED_B = 0.0;
    public static double BLUE_R = 0.0,    BLUE_G = 0.0,    BLUE_B = 1.0;
    public static double REV_R = 1.0,     REV_G = 0.75,    REV_B = 0.0;    // yellow
    public static double READY_R = 0.0,   READY_G = 1.0,   READY_B = 0.0;  // green
    public static double DRIVE_R = 0.6,   DRIVE_G = 0.0,   DRIVE_B = 1.0;  // purple

    public enum Look { ALLIANCE, REVVING, READY, AUTO_DRIVE }

    private final double[] sent1 = {Double.NaN, Double.NaN, Double.NaN};
    private final double[] sent2 = {Double.NaN, Double.NaN, Double.NaN};
    private Look look = Look.ALLIANCE;

    /** Call every loop. g2 may be null. */
    public void update(Gamepad g1, Gamepad g2, FieldConstants.Alliance alliance,
                       boolean autoDriving, boolean shooting, boolean readyToFeed) {
        if (!ENABLED) return;
        if (autoDriving) look = Look.AUTO_DRIVE;
        else if (shooting && readyToFeed) look = Look.READY;
        else if (shooting) look = Look.REVVING;
        else look = Look.ALLIANCE;

        double[] c = color(look, alliance);
        send(g1, sent1, c);
        if (g2 != null) send(g2, sent2, c);
    }

    public Look getLook() { return look; }

    private static double[] color(Look l, FieldConstants.Alliance a) {
        switch (l) {
            case AUTO_DRIVE: return new double[]{DRIVE_R, DRIVE_G, DRIVE_B};
            case READY:      return new double[]{READY_R, READY_G, READY_B};
            case REVVING:    return new double[]{REV_R, REV_G, REV_B};
            default:
                return a == FieldConstants.Alliance.RED
                        ? new double[]{RED_R, RED_G, RED_B} : new double[]{BLUE_R, BLUE_G, BLUE_B};
        }
    }

    private static void send(Gamepad g, double[] sent, double[] c) {
        if (c[0] == sent[0] && c[1] == sent[1] && c[2] == sent[2]) return;   // unchanged: don't resend
        g.setLedColor(c[0], c[1], c[2], Gamepad.LED_DURATION_CONTINUOUS);
        System.arraycopy(c, 0, sent, 0, 3);
    }
}
