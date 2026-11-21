package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name= "PedroJoshAutoBlueUp")
public class PedroJoshAutoBlueUp extends OpMode {

    private Follower follower;
    private final AutoPaths autoPaths = new AutoPaths();

    private DcMotorEx shooter;
    private DcMotor intake;
    private static final double TICKS_PER_REV = 28.0;
    private static final double SHOOTER_TARGET_RPM = 3900;
    private static final double SHOOTER_TARGET_TPS = (SHOOTER_TARGET_RPM * TICKS_PER_REV) / 60.0;

    private static final double SHOOTER_KP = 36;
    private static final double SHOOTER_KI = 0.0;
    private static final double SHOOTER_KD = 2.0;
    private static final double TPS_LOW = 280.0;
    private static final double KF_LOW = 20.83;
    private static final double TPS_HIGH = (5000.0 * TICKS_PER_REV) / 60.0;
    private static final double KF_HIGH = 12.68;

    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);

    public class AutoPaths {

        private final PoseFactory poseFactory = PoseFactory.degrees();

        private final Pose start = poseFactory.of(84.3, 131.9081, -90);
        private final Pose path1 = poseFactory.of(84.9, 111.3392, -90);
        private final Pose point2Start = poseFactory.of(84.9, 111.3392, -90);
        private final Pose point2 = poseFactory.of(130.9826, 48.1921, 180);
        private final Pose point2Control1 = poseFactory.of(125.151, 99.9105, 0);

        public Path path1() {
            return Paths.line(start, path1).linear(start, path1);
        }

        public Path path2() {
            return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
        }


        public Command autoRoutine() {
            return sequential(
                    instant(() -> shooter.setVelocity(SHOOTER_TARGET_TPS)),
                    waitMs(1000),
                    instant(() -> intake.setPower(1.0)),
                    waitMs(2000),
                    instant(() -> {
                        shooter.setVelocity(0);
                        intake.setPower(0.0);
                    }),
                    follow(follower, path1()),
                    follow(follower, path2())
            );
        }
    }


    @Override
    public void init() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(autoPaths.start);
        follower.update();

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        configureShooter();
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
        schedule(autoPaths.autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

    @Override
    public void stop() {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}