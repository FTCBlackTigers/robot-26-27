package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Shooter (flywheel). Motor "SHOOTER" (6000 RPM, gearbox removed = 1:1), its encoder cable in the
 * encoder port with the same number.
 * <p>
 * Speed control runs here, not in the hub. Before 2026-11-30 the hub's own speed control
 * (setVelocity) sped up all the way to ~6000 RPM no matter the target. That happens when the
 * hub reads no encoder speed, or reads it with the wrong sign, so it keeps adding power. Now:
 * <ul>
 *     <li>Feedforward: power for the target RPM from the motor's no-load speed, adjusted for the
 *     battery voltage. This alone already gives a steady speed, even with no encoder.</li>
 *     <li>A small correction from the encoder on top, ignoring its sign: KP reacts at once, KI removes what's left.</li>
 *     <li>If the motor gets real power but the encoder still reads ~0, the correction is switched off
 *     and telemetry says ENCODER NOT READING (check the cable and that it's in the SHOOTER port).
 *     It switches back on by itself once the encoder reads a real speed again.</li>
 * </ul>
 */
public class Shooter extends SubsystemBase {
    // 28 encoder ticks per motor turn x gearbox ratio. Gearbox removed (1:1) -> 28.
    public static double TICKS_PER_FLYWHEEL_REV = 28;
    // goBILDA 5203 no-load speed at 12 V with no gearbox. Can't be held under load, hence MAX_RPM.
    public static double FREE_SPEED_RPM = 6000;
    // A flywheel under load can't actually reach 6000, and asking for it means full power with nothing
    // left to recover the speed after a shot. Keep the top target below it.
    public static double MAX_RPM = 5500;

    // Flywheel RPM. Tune on the field with operator dpad up/down, then copy the telemetry number here.
    public static double TARGET_RPM = 2200; // 2400 until 2026-12-23: too strong
    public static final double RPM_STEP = 100;

    // Power per RPM of error, on top of the feedforward. Raise if it settles below the target, lower if
    // the speed wobbles up and down.
    public static double KP = 0.0004;
    // Slowly adds power while it stays below the target (and removes it above), so it ends up exactly on it.
    // Without this it sat at 2229 with a 2400 target (2026-12-16). Lower if the speed swings slowly up and down.
    public static double KI = 0.0005;             // power per RPM of error per second
    // Extra push on top of KP, only while it is below the target after having been at speed: a ball just slowed it. KP alone took
    // over a second to get back in a simulation (2026-12-26), and the next ball waits for that. Not yet run on the robot. Lower it if
    // the speed jumps well above the target after a ball.
    public static double RECOVERY_KP = 0.0008;
    private static final double MAX_TRIM = 0.2;   // most power KI may add or remove
    private static final double TRIM_ZONE_RPM = 500; // only near the target, so it doesn't build up while spinning up

    // A ball slows the flywheel for a moment. KI must not build up during that, or the flywheel overshoots once the balls
    // stop and the next one flies too high (suspected 2026-12-21, 4th ball). Still slow after this long = a real gap, so KI works again.
    private static final double BALL_DROP_RPM = 100;
    private static final double BALL_DROP_SECONDS = 1.5;

    // Extra power multiplier on the feedforward (load + friction). Raise if it settles below the
    // target even with the encoder broken.
    // 2026-12-18: 1.05 gave power 0.40 -> ~1865 RPM for a 2300 target with no correction, so 1.25 gets
    // much closer on its own (KI trims the rest). Lower it if the speed overshoots the target on spin-up.
    public static double KF_SCALE = 1.25;
    public static double REVERSE_POWER = 0.4; // for EjectAll
    private static final double ENCODER_OK_RPM = 300; // a reading this high means the encoder works again

    private static final double NOMINAL_VOLTAGE = 12.0;
    private static final double VOLTAGE_EVERY_MS = 100;

    private final Telemetry telemetry;
    private final DcMotorEx flywheel;
    private final VoltageSensor battery;
    private final ElapsedTime noEncoderTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime dropTimer = new ElapsedTime(); // since the speed was last near the target

    private boolean running = false;
    private boolean reachedSpeed = false; // since the last start
    private boolean encoderBroken = false;
    private double targetRpm = TARGET_RPM;
    private double power = 0;
    private double rpm = 0;
    private double voltage = NOMINAL_VOLTAGE;
    private double trim = 0; // what KI has added so far
    private String speedSource = "manual";
    private String lastShot = "none yet";

    public Shooter(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        flywheel = hardwareMap.get(DcMotorEx.class, "SHOOTER");
        battery = hardwareMap.voltageSensor.iterator().next();
        voltage = battery.getVoltage();
        // We set the power ourselves; getVelocity() still reads the encoder in this mode
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** Spin at the manual speed {@link #TARGET_RPM} (dpad tunes it). */
    public void spinUp() {
        setTargetRpm(TARGET_RPM, "manual");
    }

    public void setShootingRPM(double RPM) {
        setTargetRpm(RPM, "manual");
    }

    /** Spin at a given speed, e.g. from the camera. {@code source} is shown on telemetry. */
    public void setTargetRpm(double rpm, String source) {
        if (!running) {
            noEncoderTimer.reset();
            trim = 0;
            reachedSpeed = false;
        }
        running = true;
        targetRpm = clamp(rpm, 0, MAX_RPM);
        speedSource = source;
    }

    public void stop() {
        running = false;
        power = 0;
        flywheel.setPower(0);
    }

    /** Slowly backward, to push a ball back out toward the funnel. Runs until {@link #stop()}. */
    public void reverse() {
        running = false;
        power = -REVERSE_POWER;
        flywheel.setPower(power);
    }

    /** Shown on telemetry: how long the last one-button shot took, and where the time went. */
    public void setLastShot(String text) {
        lastShot = text;
    }

    /** Changes the manual target by {@code deltaRpm}; applies right away if spinning manually. */
    public void adjustRpm(double deltaRpm) {
        TARGET_RPM = clamp(TARGET_RPM + deltaRpm, 0, MAX_RPM);
        if (running && speedSource.equals("manual")) spinUp();
    }

    /** Measured flywheel RPM. Sign ignored: the flywheel only spins one way, and a reversed encoder
     * reading negative is what made the old speed control run away. Read once per loop: every read of the hub takes a few ms,
     * and a slower loop reacts later to a ball and aims worse. */
    public double getRpm() {
        return rpm;
    }

    /** Battery voltage, read every {@link #VOLTAGE_EVERY_MS} while the flywheel runs. */
    public double getVoltage() {
        return voltage;
    }

    public double getTargetRpm() {
        return running ? targetRpm : 0;
    }

    /** True when spinning and within {@code toleranceRpm} of the target. */
    public boolean atSpeed(double toleranceRpm) {
        return running && Math.abs(getRpm() - targetRpm) < toleranceRpm;
    }

    /** True when the motor got real power but the encoder read ~0, so {@link #atSpeed} can't be trusted. */
    public boolean isEncoderBroken() {
        return encoderBroken;
    }

    @Override
    public void periodic() {
        rpm = Math.abs(flywheel.getVelocity()) * 60.0 / TICKS_PER_FLYWHEEL_REV;
        double dt = Math.min(loopTimer.seconds(), 0.1); // a slow loop must not make one big step
        loopTimer.reset();

        if (running) {
            if (voltageTimer.milliseconds() >= VOLTAGE_EVERY_MS) { // also a slow hub read
                voltageTimer.reset();
                voltage = battery.getVoltage();
            }
            double feedforward = targetRpm / FREE_SPEED_RPM * KF_SCALE
                    * NOMINAL_VOLTAGE / Math.max(voltage, 8.0);

            // Encoder check: real power for half a second but almost no reported speed.
            // Not permanent: a hub dropout ("Expansion Hub 2 temporarily stopped responding") also reads 0
            // for a moment. On 2026-12-18 that left it stuck here while the encoder read 1886 RPM, so
            // the flywheel ran ~20% slow on feedforward alone for the rest of the match.
            if (power > 0.25 && rpm < 100) {
                if (noEncoderTimer.seconds() > 0.5) encoderBroken = true;
            } else {
                noEncoderTimer.reset();
                if (rpm > ENCODER_OK_RPM) encoderBroken = false;
            }

            double error = targetRpm - rpm;
            if (Math.abs(error) < BALL_DROP_RPM) {
                reachedSpeed = true;
                dropTimer.reset();
            }
            boolean ballDrop = reachedSpeed && error >= BALL_DROP_RPM && dropTimer.seconds() < BALL_DROP_SECONDS;
            if (Math.abs(error) < TRIM_ZONE_RPM && !ballDrop) trim = clamp(trim + KI * error * dt, -MAX_TRIM, MAX_TRIM);
            double correction = encoderBroken ? 0 : correction(error, trim, reachedSpeed);
            power = clamp(feedforward + correction, 0, 1);
            flywheel.setPower(power);
        }

        telemetry.addData("Shooter", "%s  target %.0f  actual %.0f RPM  power %.2f",
                running ? speedSource : "off", getTargetRpm(), rpm, power);
        telemetry.addData("Shooter manual RPM (dpad)", "%.0f", TARGET_RPM);
        telemetry.addData("Last shot", lastShot);
        if (encoderBroken) {
            telemetry.addLine("SHOOTER ENCODER NOT READING: check its cable / port. Running without correction.");
        }
    }

    /** Power added to the feedforward. Pure math, unit tested. */
    static double correction(double error, double trim, boolean reachedSpeed) {
        return KP * error + trim + (reachedSpeed && error > 0 ? RECOVERY_KP * error : 0);
    }

    private static double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}
