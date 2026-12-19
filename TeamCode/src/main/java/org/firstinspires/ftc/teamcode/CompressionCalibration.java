package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.util.IncrementNumber;

/*
@TeleOp(name="CompressionCalibration")
public class CompressionCalibration extends OpMode {
    private DcMotor cycloid;
    private IncrementNumber cycloidPos = new IncrementNumber(0);

    @Override
    public void init() {
        cycloid = hardwareMap.get(DcMotor.class, "cycloid");
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        cycloid.setPower(1.0);
        cycloid.setTargetPosition(-1400);
        cycloidPos.setValue(-1400);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);

        telemetry.addData("Status", "CompressionCalibration Initialized. Cycloid locked (uncontrollable).");
        telemetry.update();
    }

    @Override
    public void start() {
    }

    @Override
    public void loop() {
        cycloidPos.update(gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.dpad_up, gamepad1.dpad_down, telemetry);
        cycloid.setTargetPosition((int) cycloidPos.getValue());

        telemetry.addData("Status", "Cycloid locked and holding position.");
        telemetry.addData("Cycloid Actual Pos", cycloid.getCurrentPosition());
        telemetry.update();
    }
}
*/
public class CompressionCalibration extends OpMode {
    @Override
    public void init() {
        telemetry.addData("Status", "CompressionCalibration disabled.");
        telemetry.update();
    }

    @Override
    public void loop() {
    }
}
