package org.firstinspires.ftc.teamcode;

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
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name="PedroJoshTeleOp")
public class PedroJoshTeleOp extends OpMode{

    private Follower follower;
    private boolean lastStart = false;
    private Servo JustinTucker = null;
    private DcMotorEx shooter;
    private DcMotor intake;

    private IncrementServo JustinTuckerIncrement;
    private IncrementMotor shooterIncrement;
    private static final double SERVO_POS_OUT = 0.325;
    private static final double SERVO_POS_IN = 0.85;

    private static final double TICKS_PER_REV = 28.0;
    private static final double SHOOTER_TARGET_RPM = 3900.0;
    private static final double SHOOTER_TARGET_TPS = (SHOOTER_TARGET_RPM * TICKS_PER_REV) / 60.0;

    private static final double SHOOTER_KP = 36;
    private static final double SHOOTER_KI = 0.0;
    private static final double SHOOTER_KD = 2.0;
    private static final double TPS_LOW = 280.0;
    private static final double KF_LOW = 20.83;
    private static final double TPS_HIGH = (5000.0 * TICKS_PER_REV) / 60.0;
    private static final double KF_HIGH = 12.68;
    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);
    private TurretSub turret = new TurretSub();
    private ElementQueueSub elementQueue = new ElementQueueSub();

    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        configureShooter();

        turret.init(hardwareMap);
        elementQueue.init(hardwareMap);

        /* JustinTucker = hardwareMap.get(Servo.class, "Justin Tucker");
        JustinTuckerIncrement = new IncrementServo(JustinTucker, 0.85, 1, -1, 0.01);

        JustinTucker.setPosition(SERVO_POS_IN);

         */
    }

    private void configureShooter() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        double kV = (KF_HIGH * TPS_HIGH - KF_LOW * TPS_LOW) / (TPS_HIGH - TPS_LOW);
        double kS = (KF_LOW - kV) * TPS_LOW;
        double dynamicKF = kV + (kS / SHOOTER_TARGET_TPS);

        shooter.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, dynamicKF);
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

        turret.update(gamepad2.x, gamepad2.right_stick_x);
        elementQueue.update();

        if (turret.hasTarget()) {
            telemetry.addData("Limelight", "Target Locked | tx: $.2f", turret.getTargetTx());
        } else {
            telemetry.addData("Limelight", "Searching...");
        }
        telemetry.addData("TurretPosition", turret.getCurrentPosition());
        telemetry.update();

        double distance = turret.getDistance();
        double targetRPM = SHOOTER_TARGET_RPM;

        if (distance > 0 ) {
            ShooterSettings settings = elementQueue.isPollenNext();
                    ? ShooterSettings.getPollenSettings(distance);
                    : ShooterSettings.getNectarSettings(distance);
            targetRPM = settings.rpm;
        }

        double targetTPS = (targetRPM * TICKS_PER_REV) / 60.0;

        if (gamepad2.right_bumper) {
            shooter.setVelocity(targetTPS);
        } else if (gamepad2.left_bumper) {
            shooter.setVelocity(0.0);
        }

        telemetry.addData("Queue Debug", elementQueue.getDebugString());
        telemetry.addData("Target Distance (in)", "%.1f", distance);
        telemetry.addData("Next Piece", isPollenNext ? "Pollen" : "Nectar");
        telemetry.addData("Target Shooter RPM", "%.0f", targetRPM);
        telemetry.update();

        /* if (gamepad1.x) {
            JustinTucker.setPosition(SERVO_POS_OUT);
        } else {
            JustinTucker.setPosition(SERVO_POS_IN);
        }

        JustinTuckerIncrement.update(gamepad1.right_bumper, gamepad1.left_bumper, gamepad1.x);
        telemetry.addData("Servo Pos", JustinTuckerIncrement.getPosition());
         */
    }
}
