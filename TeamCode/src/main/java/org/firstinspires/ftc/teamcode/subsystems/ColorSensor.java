package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * REV Color Sensor V3, named {@value #DEVICE_NAME} in the Driver Station configuration (type "REV Color Sensor V3").
 * Tells which ball is in front of it: POLLEN (yellow, 2.8 in) or NECTAR (red / blue, 3.6 in, needs a faster flywheel).
 * The limits are starting guesses: check the telemetry with no ball and with each color, and move them if it's wrong.
 * If it isn't in the configuration, the OpMode still runs and telemetry says so.
 */
public class ColorSensor extends SubsystemBase {
    public static final String DEVICE_NAME = "sensor";
    private static final double READ_EVERY_MS = 50; // each read takes a few ms of loop time, so not every loop
    public static double BALL_DISTANCE_IN = 2;      // closer than this = a ball is there
    // Hue limits. This sensor's green reads strong: yellow is usually ~85, red ~15, blue ~180
    public static double RED_YELLOW_HUE = 45;
    public static double YELLOW_BLUE_HUE = 150;
    public static double BLUE_RED_HUE = 300;

    public enum Ball { NONE, YELLOW, RED, BLUE }

    private final Telemetry telemetry;
    private final RevColorSensorV3 sensor; // null when not configured
    private final ElapsedTime timer = new ElapsedTime();
    private boolean hasReading = false;
    private double distanceIn = Double.NaN;
    private double hue = Double.NaN;
    private Ball current = Ball.NONE;
    private Ball lastBall = Ball.NONE;

    public ColorSensor(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        sensor = hardwareMap.tryGet(RevColorSensorV3.class, DEVICE_NAME);
    }

    /** Distance to whatever is in front of the sensor, in inches. NaN before the first reading. Only good up close (~2 in). */
    public double getDistance() {
        return distanceIn;
    }

    /** Color as a hue, 0-360 (0 red, 60 yellow, 120 green, 240 blue). NaN before the first reading. */
    public double getHue() {
        return hue;
    }

    /**
     * The last ball seen was a red / blue one (NECTAR). Remembered until a different ball is seen, because the ball has
     * already passed the sensor while the flywheel is shooting it.
     */
    public boolean isNectar() {
        return lastBall == Ball.RED || lastBall == Ball.BLUE;
    }

    /** A ball of the other alliance is at the sensor now. Holding those is a foul (G408). */
    public boolean seesOpponentBall() {
        return current == lastBall && current == (Limelight.redAlliance ? Ball.BLUE : Ball.RED);
    }

    /** Hue from red/green/blue amounts in any scale, NaN when there's no color. */
    static double hueOf(double r, double g, double b) {
        double max = Math.max(r, Math.max(g, b)), range = max - Math.min(r, Math.min(g, b));
        if (!(range > 0)) return Double.NaN;
        double h = max == r ? (g - b) / range : max == g ? 2 + (b - r) / range : 4 + (r - g) / range;
        return (h * 60 + 360) % 360;
    }

    static Ball classify(double distanceIn, double hue) {
        if (!(distanceIn < BALL_DISTANCE_IN) || Double.isNaN(hue)) return Ball.NONE;
        if (hue < RED_YELLOW_HUE || hue >= BLUE_RED_HUE) return Ball.RED;
        return hue < YELLOW_BLUE_HUE ? Ball.YELLOW : Ball.BLUE;
    }

    @Override
    public void periodic() {
        if (sensor == null) {
            telemetry.addData("Color sensor", "not in the configuration (name \"%s\", type REV Color Sensor V3)", DEVICE_NAME);
            return;
        }
        if (!hasReading || timer.milliseconds() >= READ_EVERY_MS) {
            timer.reset();
            hasReading = true;
            NormalizedRGBA color = sensor.getNormalizedColors();
            hue = hueOf(color.red, color.green, color.blue);
            distanceIn = sensor.getDistance(DistanceUnit.INCH);

            Ball seen = classify(distanceIn, hue);
            // Two readings in a row, so the edge of a passing ball doesn't count as another color
            if (seen != Ball.NONE && seen == current) lastBall = seen;
            current = seen;
        }
        telemetry.addData("Color sensor", "%s  (distance %.2f in  hue %.0f)", current, distanceIn, hue);
        if (seesOpponentBall()) telemetry.addLine("WRONG BALL: that's the other alliance's color");
        telemetry.addData("Last ball", "%s%s", lastBall, isNectar() ? "  -> faster shot" : "");
    }
}
