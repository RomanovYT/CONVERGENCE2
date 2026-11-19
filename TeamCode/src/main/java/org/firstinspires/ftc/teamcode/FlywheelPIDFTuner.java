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

    public static double kP = 0.5;
    public static double kI = 0.0;
    public static double kD = 0.0;
    public static double kF = 35.0;
    public static double targetVelocity = 1000.0;

    public static double TICKS_PER_REV = 28.0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double lastP = kP, lastI = kI, lastD = kD, lastF = kF;
        shooter.setVelocityPIDFCoefficients(kP, kI, kD, kF);

        waitForStart();

        while (opModeIsActive()) {
            if (kP != lastP || kI != lastI || kD != lastD || kF != lastF) {
                shooter.setVelocityPIDFCoefficients(kP, kI, kD, kF);
                lastP = kP; lastI = kI; lastD = kD; lastF = kF;
            }

            double targetTicksPerSec = (targetVelocity * TICKS_PER_REV) / 60.0;
            shooter.setVelocity(targetTicksPerSec);

            double currentVelocity = shooter.getVelocity();
            double error = targetVelocity - currentVelocity;

            telemetry.addData("Target Velocity", targetTicksPerSec);
            telemetry.addData("Current Velocity", currentVelocity);
            telemetry.addData("Error", error);
            telemetry.addData("Motor Current (Amps)", shooter.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
            telemetry.addData("Current Position", shooter.getCurrentPosition());
            telemetry.update();
        }
    }
}