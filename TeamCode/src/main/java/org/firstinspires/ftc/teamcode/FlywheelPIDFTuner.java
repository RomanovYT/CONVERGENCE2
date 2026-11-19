package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Config
@TeleOp(name = "Flywheel PIDF Tuner", group = "Tuning")
public class FlywheelPIDFTuner extends LinearOpMode {

    public static double kP = 32.0;
    public static double kI = 0.0;
    public static double kD = 1.0;
    public static double targetVelocity = 5000.0;

    public static double TICKS_PER_REV = 28.0;

    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double tpsLow = 280.0, kfLow = 20.83;
        double tpsHigh = 5000.0, kfHigh = 12.68;
        double kV = (kfHigh * tpsHigh - kfLow * tpsLow) / (tpsHigh - tpsLow);
        double kS = (kfLow - kV) * tpsLow;
        double targetTicksPerSec = (targetVelocity * TICKS_PER_REV) / 60.0;
        double dynamicKF = kV + (kS / targetTicksPerSec);

        double lastP = kP, lastI = kI, lastD = kD, lastF = dynamicKF;

        shooter.setVelocityPIDFCoefficients(kP, kI, kD, dynamicKF);

        waitForStart();

        while (opModeIsActive()) {

            if (kP != lastP || kI != lastI || kD != lastD || dynamicKF != lastF) {
                shooter.setVelocityPIDFCoefficients(kP, kI, kD, dynamicKF);
                lastP = kP; lastI = kI; lastD = kD; lastF = dynamicKF;
            }

            shooter.setVelocity(targetTicksPerSec);

            double currentVelocity = shooter.getVelocity();
            double error = targetVelocity - currentVelocity;

            double intakePower = intakeLimiter.calculate(gamepad2.right_trigger - gamepad2.left_trigger);
            if (Math.abs(intakePower) < 0.05) {
                intakePower = 0.0;
            }
            intake.setPower(intakePower);

            telemetry.addData("Target Velocity", targetTicksPerSec);
            telemetry.addData("Current Velocity", currentVelocity);
            telemetry.addData("Error", error);
            telemetry.addData("Motor Current (Amps)", shooter.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
            telemetry.addData("Current Position", shooter.getCurrentPosition());
            telemetry.update();
        }
    }
}