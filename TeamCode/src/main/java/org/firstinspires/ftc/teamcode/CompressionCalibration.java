package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name="CompressionCalibration")
public class CompressionCalibration extends OpMode {
    private DcMotor cycloid;

    @Override
    public void init() {
        cycloid = hardwareMap.get(DcMotor.class, "cycloid");
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        cycloid.setPower(1.0);
        cycloid.setTargetPosition(-1400);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        telemetry.addData("Status", "CompressionCalibration Initialized. Cycloid locked (uncontrollable).");
        telemetry.update();
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Cycloid locked and holding position.");
        telemetry.addData("Cycloid Actual Pos", cycloid.getCurrentPosition());
        telemetry.update();
    }
}
