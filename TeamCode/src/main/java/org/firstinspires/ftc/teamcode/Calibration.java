package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSub;
import org.firstinspires.ftc.teamcode.subsystems.TurretSub;
import org.firstinspires.ftc.teamcode.util.IncrementNumber;
import org.firstinspires.ftc.teamcode.util.SlewRateLimiter;

@TeleOp(name="Calibration", group="Calibration")
public class Calibration extends OpMode {
    private final ShooterSub shooter = new ShooterSub();
    private final TurretSub turret = new TurretSub();
    private boolean turretOk = false;

    private DcMotor intake;
    // private DcMotor cycloid;
    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);

    private final IncrementNumber shooterRpmValue = new IncrementNumber(ShooterSub.DEFAULT_TARGET_RPM);
    // private final IncrementNumber compressionValue = new IncrementNumber(-200);

    @Override
    public void init() {
        shooter.init(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        /*
        cycloid = hardwareMap.get(DcMotor.class, "cycloid");
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        cycloid.setPower(1.0);
        cycloid.setTargetPosition(-200);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        */

        try {
            turret.initLimelight(hardwareMap);
            turretOk = true;
        } catch (RuntimeException e) {
            turretOk = false;
        }

        telemetry.addData("Status", "Calibration Initialized. GP2 Dpad: Shooter RPM. Triggers: Intake.");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Shooter RPM Increment adjustment (Gamepad 2 Dpad)
        shooterRpmValue.update(gamepad2.dpad_right, gamepad2.dpad_left, gamepad2.dpad_up, gamepad2.dpad_down, telemetry);

        double targetRpm = shooterRpmValue.getValue();
        shooter.setRpm(targetRpm);

        // Shooter presets (Gamepad 2 X / B)
        if (gamepad2.x) {
            shooterRpmValue.setValue(ShooterSub.DEFAULT_TARGET_RPM);
        }
        if (gamepad2.b) {
            shooterRpmValue.setValue(0.0);
        }

        /*
        // Cycloid / Compression Increment adjustment (Gamepad 1 Dpad)
        compressionValue.update(gamepad1.dpad_right, gamepad1.dpad_left, gamepad1.dpad_up, gamepad1.dpad_down, null);
        cycloid.setTargetPosition((int) compressionValue.getValue());

        // Cycloid presets (Gamepad 1 X / B)
        if (gamepad1.x) {
            compressionValue.setValue(-200);
        }
        if (gamepad1.b) {
            compressionValue.setValue(-2700);
        }
        */

        // Intake controls from TeleOp (Gamepad 2 triggers with slew rate limiter)
        double rawIntakePower = gamepad2.right_trigger - gamepad2.left_trigger;
        double filteredIntakePower = intakeLimiter.calculate(rawIntakePower);
        double intakePower = (Math.abs(filteredIntakePower) < 0.05) ? 0.0 : filteredIntakePower;
        intake.setPower(intakePower);

        // Limelight distance getter & status
        double distance = turretOk ? turret.getDistance() : -1.0;

        // Telemetry
        telemetry.addData("--- SHOOTER ---", "");
        telemetry.addData("Target Base RPM", targetRpm);
        telemetry.addData("Top Motor RPM (5% faster)", shooter.getTopRpm());
        telemetry.addData("Bottom Motor RPM", shooter.getBottomRpm());
        telemetry.addData("Average RPM", shooter.getRpm());
        telemetry.addData("At Target?", shooter.isAtRpm(targetRpm, 100.0) ? "YES" : "NO");

        /*
        telemetry.addData("--- CYCLOID / COMPRESSION ---", "");
        telemetry.addData("Compression Target Pos", compressionValue.getValue());
        telemetry.addData("Compression Step Size", compressionValue.getStepSize());
        telemetry.addData("Cycloid Actual Pos", cycloid.getCurrentPosition());
        */

        telemetry.addData("--- INTAKE & LIMELIGHT ---", "");
        telemetry.addData("Intake Power", intakePower);

        if (turretOk) {
            if (turret.hasTarget()) {
                telemetry.addData("Limelight", "Target Locked | Distance: %.2f in | tx: %.2f", distance, turret.getTargetTx());
            } else {
                telemetry.addData("Limelight", "Searching... | Distance: %.2f in", distance);
            }
        } else {
            telemetry.addData("Limelight", "UNAVAILABLE");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
        if (intake != null) {
            intake.setPower(0.0);
        }
        /*
        if (cycloid != null) {
            cycloid.setPower(0.0);
        }
        */
    }
}
