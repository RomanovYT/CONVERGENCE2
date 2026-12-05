package org.firstinspires.ftc.teamcode.teleop;

import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSub;
import org.firstinspires.ftc.teamcode.subsystems.TurretSub;
import org.firstinspires.ftc.teamcode.util.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.util.IncrementNumber;
import org.firstinspires.ftc.teamcode.autonomous.ShooterSettings;
import org.firstinspires.ftc.teamcode.autonomous.AutoAim;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

@TeleOp(name="PedroJoshTeleOp")
public class PedroJoshTeleOp extends OpMode{

    private Follower follower;
    private final ShooterSub shooter = new ShooterSub();
    private DcMotor intake;
    // private DcMotor cycloid;

    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);
    private final TurretSub turret = new TurretSub();
    private boolean turretOk = false;
    private boolean lastRightBumper = false;
    private boolean lastLeftBumper = false;
    private boolean shooterRunning = false;

    private final IncrementNumber shooterRpmValue = new IncrementNumber(ShooterSub.DEFAULT_TARGET_RPM);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        // cycloid = hardwareMap.get(DcMotor.class, "cycloid");

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        /*
        cycloid.setPower(1.0);
        cycloid.setTargetPosition(-200);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        */

        shooter.init(hardwareMap);

        try {
            turret.init(hardwareMap);
            turretOk = true;
        } catch (RuntimeException e) {
            turretOk = false;
        }
    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
    }

    @Override
    public void loop() {
        ManualDrive.driveOrHold(
                follower,
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        follower.update();

        double intakePower = intakeLimiter.calculate(gamepad2.right_trigger - gamepad2.left_trigger);
        if (Math.abs(intakePower) < 0.05) {
            intakePower = 0.0;
        }
        intake.setPower(intakePower);

        // Turret update: Auto-aim by default, hold gamepad2.x for manual override backup
        if (gamepad2.x) {
            turret.update(true, -gamepad2.right_stick_x);
        } else if (turretOk) {
            turret.update(false, 0.0);
        }

        // Cycloid control logic commented out

        // Adjust target RPM using IncrementNumber with Gamepad 2 Dpad
        shooterRpmValue.update(gamepad2.dpad_right, gamepad2.dpad_left, gamepad2.dpad_up, gamepad2.dpad_down, telemetry);
        double targetRPM = shooterRpmValue.getValue();

        // Shooter toggle logic: Press right bumper to turn on, press left bumper to turn off
        boolean rightBumperPressed = gamepad2.right_bumper && !lastRightBumper;
        boolean leftBumperPressed = gamepad2.left_bumper && !lastLeftBumper;

        if (rightBumperPressed) {
            shooterRunning = true;
        }
        if (leftBumperPressed) {
            shooterRunning = false;
        }

        if (shooterRunning) {
            shooter.setRpm(targetRPM);
        } else {
            shooter.stop();
        }

        lastRightBumper = gamepad2.right_bumper;
        lastLeftBumper = gamepad2.left_bumper;

        double distance = turretOk ? turret.getDistance() : -1.0;

        if (turretOk) {
            if (turret.hasTarget()) {
                telemetry.addData("Limelight", "Target Locked | tx: %.2f", turret.getTargetTx());
            } else {
                telemetry.addData("Limelight", "Searching...");
            }
            telemetry.addData("Turret Position", turret.getCurrentPosition());
        } else {
            telemetry.addData("Limelight", "UNAVAILABLE");
        }

        telemetry.addData("Target Distance (in)", "%.1f", distance);
        telemetry.addData("Target Shooter RPM", "%.0f", targetRPM);
        telemetry.addData("Shooter Actual RPM", "%.0f", shooter.getRpm());
        telemetry.addData("Shooter Status", shooterRunning ? "RUNNING" : "STOPPED");
        telemetry.update();
    }
}
