package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.IncrementNumber;

@TeleOp(name="ServoCalibration")
public class ServoCalibration extends OpMode {
    private final double BOTTOM_POS = 0.14;
    private Servo justinTucker;
    private IncrementNumber servoPos = new IncrementNumber(0);

    @Override
    public void init() {
        justinTucker = hardwareMap.get(Servo.class, "JustinTucker");
    }

    @Override
    public void loop() {
        servoPos.update(gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.dpad_up, gamepad1.dpad_down, telemetry);
        justinTucker.setPosition(servoPos.getValue());
    }
}