package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.TurretSub;
import org.firstinspires.ftc.teamcode.util.IncrementNumber;

@TeleOp(name="TurretCalibration", group="Calibration")
public class TurretCalibration extends OpMode {
    private final TurretSub turret = new TurretSub();
    private boolean turretOk = false;
    private final IncrementNumber turretPos = new IncrementNumber(0.79);

    @Override
    public void init() {
        try {
            turret.init(hardwareMap);
            turretOk = true;
        } catch (RuntimeException e) {
            turretOk = false;
        }

        turretPos.setValue(0.79);
        telemetry.addData("Status", "TurretCalibration Initialized. Use Dpad Right/Left to adjust position, Up/Down for step size.");
        telemetry.update();
    }

    @Override
    public void loop() {
        turretPos.update(gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.dpad_up, gamepad1.dpad_down, telemetry);

        turret.setPosition(turretPos.getValue());

        telemetry.addData("Turret Target Position", turretPos.getValue());
        telemetry.addData("Turret Actual Position", turret.getCurrentPosition());
        if (turretOk) {
            telemetry.addData("Turret Has Target", turret.hasTarget());
            telemetry.addData("Turret Distance", turret.getDistance());
        }
        telemetry.update();
    }
}
