package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.IncrementNumber;

@TeleOp(name = "IncrementNumberTest")
public class IncrementNumberTest extends LinearOpMode{
    public IncrementNumber number = new IncrementNumber(1);
    @Override
    public void runOpMode() throws InterruptedException {
        waitForStart();
        while (opModeIsActive()) {
            number.update(gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.dpad_up, gamepad1.dpad_down, telemetry);
            telemetry.update();
        }
    }
}
