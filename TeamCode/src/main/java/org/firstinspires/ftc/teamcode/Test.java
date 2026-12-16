package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp(name="Test")
public class Test extends OpMode {
    private CRServo testServo;

    @Override
    public void init() {
        testServo = hardwareMap.get(CRServo.class, "TestServo");
        testServo.setPower(0.0);
        telemetry.addData("Status", "Test Initialized. Use gamepad1 left stick to control TestServo continuous power.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Continuous rotation servo is controlled via power (-1.0 to 1.0) using joystick input
        double power = -gamepad1.left_stick_y;
        testServo.setPower(power);

        telemetry.addData("Servo Power", power);
        telemetry.update();
    }
}
