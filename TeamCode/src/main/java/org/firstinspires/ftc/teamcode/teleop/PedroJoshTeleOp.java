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
import com.qualcomm.robotcore.hardware.CRServo;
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
    private DcMotor cycloid;
    private CRServo intakeServo;

    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);
    private final TurretSub turret = new TurretSub();
    private boolean turretOk = false;
    private boolean isPollenNext = true; // true = Pollen (-200), false = Nectar (-2700)
    private boolean isShootState = false; // false = Intake state, true = Shoot state
    private boolean lastRightBumper = false;
    private boolean lastLeftBumper = false;
    private boolean shooterRunning = false;

    double touchStartX = 0;
    boolean wasTouching = false;
    boolean wasTouchingGamepad2 = false;
    double touchStartY2 = 0;

    private final IncrementNumber shooterRpmValue = new IncrementNumber(ShooterSub.DEFAULT_TARGET_RPM);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        cycloid = hardwareMap.get(DcMotor.class, "cycloid");
        intakeServo = hardwareMap.get(CRServo.class, "Intake Servo");

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        cycloid.setPower(1.0);
        cycloid.setTargetPosition(-200);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeServo.setPower(0.0);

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

        if (isShootState) {
            // Shoot state: run both normal intake motor and the servo
            intakeServo.setPower(intakePower);
        } else {
            // Intake state: run just the normal intake motor
            intakeServo.setPower(0.0);
        }

        // Turret update: Auto-aim by default, hold gamepad2.x for manual override backup
        if (gamepad2.x) {
            turret.update(true, -gamepad2.right_stick_x);
        } else if (turretOk) {
            turret.update(false, 0.0);
        }

        // Touchpad swipe up on gamepad2 to cycle Intake/Shoot states
        if (gamepad2.touchpad_finger_1) {
            if (!wasTouchingGamepad2) {
                touchStartY2 = gamepad2.touchpad_finger_1_y;
                wasTouchingGamepad2 = true;
            }
        } else if (wasTouchingGamepad2) {
            double deltaY2 = gamepad2.touchpad_finger_1_y - touchStartY2;

            if (deltaY2 > 0.4) {
                // Swipe Up on Gamepad 2: Toggle between Intake state and Shoot state
                isShootState = !isShootState;
                gamepad2.rumbleBlips(isShootState ? 2 : 1);
            }
            wasTouchingGamepad2 = false;
        }

        // Touchpad horizontal swipe on gamepad1 for Pollen/Nectar selection
        if (gamepad1.touchpad_finger_1) {
            if (!wasTouching) {
                touchStartX = gamepad1.touchpad_finger_1_x;
                wasTouching = true;
            }
        } else if (wasTouching) {
            double deltaX = gamepad1.touchpad_finger_1_x - touchStartX;

            if (deltaX > 0.4) {
                cycloid.setTargetPosition(-200);
                isPollenNext = true;
                gamepad1.rumbleBlips(1);
            } else if (deltaX < -0.4) {
                cycloid.setTargetPosition(-2700);
                isPollenNext = false;
                gamepad1.rumbleBlips(2);
            }
            wasTouching = false;
        }

        if (gamepad1.x) {
            cycloid.setTargetPosition(-200);
            isPollenNext = true;
        }
        if (gamepad1.b) {
            cycloid.setTargetPosition(-2700);
            isPollenNext = false;
        }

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

        telemetry.addData("Intake Mode", isShootState ? "SHOOT (Motor + CRServo)" : "INTAKE (Motor Only)");
        telemetry.addData("Game Piece", isPollenNext ? "Pollen" : "Nectar");
        telemetry.addData("Target Distance (in)", "%.1f", distance);
        telemetry.addData("Target Shooter RPM", "%.0f", targetRPM);
        telemetry.addData("Shooter Actual RPM", "%.0f", shooter.getRpm());
        telemetry.addData("Shooter Status", shooterRunning ? "RUNNING" : "STOPPED");
        telemetry.update();
    }
}
