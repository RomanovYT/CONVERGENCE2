package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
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
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name="PedroJoshTeleOp")
public class PedroJoshTeleOp extends OpMode{

    private Follower follower;
    private boolean lastStart = false;
    private Servo JustinTucker = null;
    private DcMotor intake;
    private DcMotorEx shooter;
    private GoBildaPinpointDriver pinpoint;
    private static final double SERVO_POS_OUT = 0.325;
    private static final double SERVO_POS_IN = 0.85;

    private final double TURRET_OFFSET_X = 0.0;
    private final double TURRET_OFFSET_Y = 0.0;
    private double targetHeading = 0.0;

    private final SlewRateLimiter driveLimiter = new SlewRateLimiter(5.0);
    private final SlewRateLimiter strafeLimiter = new SlewRateLimiter(5.0);
    private final SlewRateLimiter rotateLimiter = new SlewRateLimiter(5.0);

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        JustinTucker = hardwareMap.get(Servo.class, "Justin Tucker");
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        JustinTucker.setPosition(SERVO_POS_IN);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU();

    }

    @Override
    public void start() {
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
        pinpoint.resetPosAndIMU();
        targetHeading = 0;
    }

    @Override
    public void loop() {
        ManualDrive.driveOrHold(
                follower,
                driveLimiter.calculate(-gamepad1.left_stick_y),
                strafeLimiter.calculate(-gamepad1.left_stick_x),
                rotateLimiter.calculate(-gamepad1.right_stick_x)
        );

        follower.update();

        Pose2D currentPose = pinpoint.getPosition();
        double botHeading = currentPose.getHeading(AngleUnit.RADIANS);

        double goalX = 0.0; // center of goal in inches
        double goalY = 144.0; // center of goal in inches

        double currentX = currentPose.getX(DistanceUnit.INCH);
        double currentY = currentPose.getY(DistanceUnit.INCH);

        double robotX = 0;
        double turretX = robotX + (TURRET_OFFSET_X * Math.cos(botHeading) - TURRET_OFFSET_Y * Math.sin(botHeading));
        double robotY = 0;
        double turretY = robotY + (TURRET_OFFSET_X * Math.sin(botHeading) + TURRET_OFFSET_Y * Math.cos(botHeading));

        double distanceToGoal = Math.hypot(goalX - turretX, goalY - turretY);

        if (gamepad1.x) {
            JustinTucker.setPosition(SERVO_POS_OUT);
        } else {
            JustinTucker.setPosition(SERVO_POS_IN);
        }
    }
}
// meow
