package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.IncrementNumber;

@TeleOp(name="CompressionCalibration")
public class CompressionCalibration extends OpMode{
    // private DcMotor cycloid;
    // private IncrementNumber compressionValue = new IncrementNumber(-200);

    @Override
    public void init() {
        /*
        cycloid = hardwareMap.get(DcMotor.class, "cycloid");
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        cycloid.setPower(1.0);
        cycloid.setTargetPosition(-1400);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        */
    }


    @Override
    public void start() {
    }

    @Override
    public void loop() {
        /*
        compressionValue.update(gamepad2.dpad_right, gamepad2.dpad_left, gamepad2.dpad_up, gamepad2.dpad_down, telemetry);

        cycloid.setTargetPosition((int) compressionValue.getValue());

        if (gamepad2.x) {
            compressionValue.setValue(-200);
        }
        if (gamepad2.b) {
            compressionValue.setValue(-2700);
        }
        */

        telemetry.addData("Status", "Cycloid control commented out.");
        telemetry.update();
    }
}
