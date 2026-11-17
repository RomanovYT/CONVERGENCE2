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
    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);



    @Override
    public void init() {

        follower = Constants.create(hardwareMap);
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooterIncrement = new IncrementMotor(shooter, 10, 6000, -6000);
        intake = hardwareMap.get(DcMotor.class, "intake");

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        double kF = 10.0;
        double kP = 0.0;
        double kI = 0.0;
        double kD = 0.0;

        shooter.setVelocityPIDFCoefficients(kP, kI, kD, kF);

        /* JustinTucker = hardwareMap.get(Servo.class, "Justin Tucker");
        JustinTuckerIncrement = new IncrementServo(JustinTucker, 0.85, 1, -1, 0.01);

        JustinTucker.setPosition(SERVO_POS_IN);

         */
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

        shooterIncrement.update(gamepad2.right_trigger_pressed, gamepad2.left_trigger_pressed, gamepad2.x, gamepad2.b, gamepad2.dpad_right, gamepad2.dpad_left);
        telemetry.addData("Shooter Vel", shooterIncrement.getVelocity());

        if (gamepad2.left_bumper) {
            shooterIncrement.setVelocity(0.0);
        }

        double intakePower = intakeLimiter.calculate(gamepad2.right_trigger - gamepad2.left_trigger);
        if (Math.abs(intakePower) < 0.05) {
            intakePower = 0.0;
        }
        intake.setPower(intakePower);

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
