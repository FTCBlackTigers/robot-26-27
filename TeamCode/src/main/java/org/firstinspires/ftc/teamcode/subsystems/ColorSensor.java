package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.JavaUtil;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * REV Color Sensor V3, named {@value #DEVICE_NAME} in the Driver Station configuration (type "REV Color Sensor V3").
 * For now it only shows its readings. To detect balls, write down distance and hue with and without a ball in
 * front of it, then pick a limit between them.
 * If it isn't in the configuration, the OpMode still runs and telemetry says so.
 */
public class ColorSensor extends SubsystemBase {
    public static final String DEVICE_NAME = "sensor";
    private static final double READ_EVERY_MS = 50; // each read takes a few ms of loop time, so not every loop
    private static final float GAIN = 10;           // color brightness only, doesn't change the distance

    private final Telemetry telemetry;
    private final RevColorSensorV3 sensor; // null when not configured
    private final ElapsedTime timer = new ElapsedTime();
    private boolean hasReading = false;
    private double distanceIn = Double.NaN;
    private double hue = Double.NaN;

    public ColorSensor(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        sensor = hardwareMap.tryGet(RevColorSensorV3.class, DEVICE_NAME);
        if (sensor != null) sensor.setGain(GAIN);
    }

    /** Distance to whatever is in front of the sensor, in inches. NaN before the first reading. Only good up close (~2 in). */
    public double getDistance() {
        return distanceIn;
    }

    /** Color as a hue, 0-360 (0 red, 60 yellow, 120 green, 240 blue). NaN before the first reading. */
    public double getHue() {
        return hue;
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
            hue = JavaUtil.colorToHue(color.toColor());
            distanceIn = sensor.getDistance(DistanceUnit.INCH);
        }
        telemetry.addData("Color sensor", "distance %.2f in  hue %.0f", distanceIn, hue);
    }
}
