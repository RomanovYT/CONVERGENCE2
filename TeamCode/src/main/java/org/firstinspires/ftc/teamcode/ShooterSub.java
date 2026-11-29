package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Shooter flywheel: hardware setup, velocity PIDF, and RPM helpers in one place.
 * Replaces the shooter constants / configureShooter() that were copy-pasted into every opmode.
 */
public class ShooterSub {
    public static final double TICKS_PER_REV = 28.0;
    public static final double DEFAULT_TARGET_RPM = 3900.0;

    private static final double KP = 36;
    private static final double KI = 0.0;
    private static final double KD = 2.0;
    private static final double TPS_LOW = 280.0;
    private static final double KF_LOW = 20.83;
    private static final double TPS_HIGH = (5000.0 * TICKS_PER_REV) / 60.0;
    private static final double KF_HIGH = 12.68;

    private DcMotorEx motor;
    private double targetRpm = 0.0;

    public void init(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "shooter");
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        configurePidf(rpmToTps(DEFAULT_TARGET_RPM));
    }

    // kF is derived for one target velocity (same behavior as before the refactor:
    // computed once at init for DEFAULT_TARGET_RPM).
    private void configurePidf(double targetTps) {
        double kV = (KF_HIGH * TPS_HIGH - KF_LOW * TPS_LOW) / (TPS_HIGH - TPS_LOW);
        double kS = (KF_LOW - kV) * TPS_LOW;
        double dynamicKF = kV + (kS / targetTps);

        motor.setVelocityPIDFCoefficients(KP, KI, KD, dynamicKF);
    }

    public static double rpmToTps(double rpm) {
        return (rpm * TICKS_PER_REV) / 60.0;
    }

    public void setRpm(double rpm) {
        targetRpm = rpm;
        motor.setVelocity(rpmToTps(rpm));
    }

    public void spinUp() {
        setRpm(DEFAULT_TARGET_RPM);
    }

    public void stop() {
        targetRpm = 0.0;
        motor.setVelocity(0.0);
    }

    /** The RPM last commanded (0 after stop). */
    public double getTargetRpm() {
        return targetRpm;
    }

    /** Measured flywheel speed in RPM. */
    public double getRpm() {
        return motor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public boolean isAtRpm(double targetRpm, double toleranceRpm) {
        return Math.abs(getRpm() - targetRpm) <= toleranceRpm;
    }
}
