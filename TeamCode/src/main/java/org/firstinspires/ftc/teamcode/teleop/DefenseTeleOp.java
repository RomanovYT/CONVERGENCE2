package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSub;
import org.firstinspires.ftc.teamcode.util.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.util.IncrementNumber;

@TeleOp(name="DefenseTeleOp", group="TeleOp")
public class DefenseTeleOp extends OpMode {

    private Follower follower;
    private final ShooterSub shooter = new ShooterSub();
    private DcMotor intake;
    // private DcMotor cycloid;
    private CRServo intakeServo;

    private Servo turretServo;

    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);
    private boolean isShootState = false; // false = Intake state, true = Shoot state
    private boolean lastRightBumper = false;
    private boolean lastLeftBumper = false;
    private boolean shooterRunning = false;

    boolean wasTouchingGamepad2 = false;
    double touchStartY2 = 0;

    private final IncrementNumber shooterRpmValue = new IncrementNumber(ShooterSub.DEFAULT_TARGET_RPM);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        // cycloid = hardwareMap.get(DcMotor.class, "cycloid");
        intakeServo = hardwareMap.get(CRServo.class, "Intake Servo");
        turretServo = hardwareMap.get(Servo.class, "turretServo");

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Set cycloid to hold initial position without updating in loop
        /*
        cycloid.setPower(1.0);
        cycloid.setTargetPosition(-200);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        */

        intakeServo.setPower(0.0);

        shooter.init(hardwareMap);

        telemetry.addData("Status", "DefenseTeleOp Initialized. GP2 Dpad: Adjust Shooter RPM. Swipe up GP2 touchpad: Intake/Shoot mode.");
        telemetry.update();
    }

    @Override
    public void start() {
        if (turretServo != null) {
            turretServo.setPosition(0.79);
        }
    }

    @Override
    public void loop() {
        // Drivetrain
        ManualDrive.driveOrHold(
                follower,
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );
        follower.update();

        // Intake control
        double intakePower = intakeLimiter.calculate(gamepad2.right_trigger - gamepad2.left_trigger);
        if (Math.abs(intakePower) < 0.05) {
            intakePower = 0.0;
        }
        intake.setPower(intakePower);

        if (isShootState) {
            intakeServo.setPower(intakePower);
        } else {
            intakeServo.setPower(0.0);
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
                isShootState = !isShootState;
                gamepad2.rumbleBlips(isShootState ? 2 : 1);
            }
            wasTouchingGamepad2 = false;
        }

        // Adjust target RPM using IncrementNumber with Gamepad 2 Dpad
        shooterRpmValue.update(gamepad2.dpad_right, gamepad2.dpad_left, gamepad2.dpad_up, gamepad2.dpad_down, telemetry);
        double targetRPM = shooterRpmValue.getValue();

        // Shooter toggle logic (Right bumper on, left bumper off)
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

        // Telemetry
        telemetry.addData("Intake Mode", isShootState ? "SHOOT (Motor + CRServo)" : "INTAKE (Motor Only)");
        telemetry.addData("Target Shooter RPM", "%.0f", targetRPM);
        telemetry.addData("Shooter Actual RPM", "%.0f", shooter.getRpm());
        telemetry.addData("Shooter Status", shooterRunning ? "RUNNING" : "STOPPED");
        telemetry.update();
    }
}
