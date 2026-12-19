package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/*
@TeleOp(name="CycloidTest")
public class CycloidTest extends OpMode {
    private DcMotor cycloid;

    @Override
    public void init() {
        cycloid = hardwareMap.get(DcMotor.class, "cycloid");
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        cycloid.setTargetPosition(-200);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        cycloid.setPower(1.0);

        telemetry.addData("Status", "CycloidTest Initialized. Cycloid locked (uncontrollable).");
        telemetry.update();
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Cycloid locked and holding position.");
        telemetry.addData("Encoder Position", cycloid.getCurrentPosition());
        telemetry.update();
    }
}
*/
public class CycloidTest extends OpMode {
    @Override
    public void init() {}
    @Override
    public void loop() {}
}
