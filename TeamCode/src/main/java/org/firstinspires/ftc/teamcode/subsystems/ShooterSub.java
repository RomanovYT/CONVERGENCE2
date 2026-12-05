package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Shooter subsystem controlling dual flywheels: tSpinShooter and bSpinShooter.
 * Handles hardware setup, velocity PIDF, and RPM helpers in one place.
 */
public class ShooterSub {
    public static final double TICKS_PER_REV = 28.0;
    public static final double DEFAULT_TARGET_RPM = 3150.0;
    private static final double TOP_RPM_MULTIPLIER = 1.0; // tSpinShooter runs 5% faster than bSpinShooter

    private static final double KP = 36;
    private static final double KI = 0.0;
    private static final double KD = 2.0;
    private static final double TPS_LOW = 280.0;
    private static final double KF_LOW = 20.83;
    private static final double TPS_HIGH = (5000.0 * TICKS_PER_REV) / 60.0;
    private static final double KF_HIGH = 12.68;

    private DcMotorEx topMotor;
    private DcMotorEx bottomMotor;
    private double targetRpm = 0.0;

    public void init(HardwareMap hardwareMap) {
        topMotor = hardwareMap.get(DcMotorEx.class, "tSpinShooter");
        bottomMotor = hardwareMap.get(DcMotorEx.class, "bSpinShooter");

        topMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        bottomMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        topMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        bottomMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // If your physical build requires one motor to spin in reverse, set REVERSE here:
        topMotor.setDirection(DcMotor.Direction.FORWARD);
        bottomMotor.setDirection(DcMotor.Direction.FORWARD);

        configurePidf(rpmToTps(DEFAULT_TARGET_RPM));
    }

    private void configurePidf(double targetTps) {
        double kV = (KF_HIGH * TPS_HIGH - KF_LOW * TPS_LOW) / (TPS_HIGH - TPS_LOW);
        double kS = (KF_LOW - kV) * TPS_LOW;
        double dynamicKF = kV + (kS / targetTps);

        topMotor.setVelocityPIDFCoefficients(KP, KI, KD, dynamicKF);
        bottomMotor.setVelocityPIDFCoefficients(KP, KI, KD, dynamicKF);
    }

    public static double rpmToTps(double rpm) {
        return (rpm * TICKS_PER_REV) / 60.0;
    }

    public void setRpm(double rpm) {
        targetRpm = rpm;
        double topRps = rpmToTps(rpm * TOP_RPM_MULTIPLIER);
        double bottomRps = rpmToTps(rpm);
        topMotor.setVelocity(topRps);
        bottomMotor.setVelocity(bottomRps);
    }

    public void spinUp() {
        setRpm(DEFAULT_TARGET_RPM);
    }

    public void stop() {
        targetRpm = 0.0;
        topMotor.setVelocity(0.0);
        bottomMotor.setVelocity(0.0);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getTopRpm() {
        return topMotor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getBottomRpm() {
        return bottomMotor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getRpm() {
        return (getTopRpm() + getBottomRpm()) / 2.0;
    }

    public boolean isAtRpm(double targetRpm, double toleranceRpm) {
        double expectedTopRpm = targetRpm * TOP_RPM_MULTIPLIER;
        return Math.abs(getTopRpm() - expectedTopRpm) <= toleranceRpm &&
                Math.abs(getBottomRpm() - targetRpm) <= toleranceRpm;
    }
}
