package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name= "PedroJoshAutoRedDown")
public class PedroJoshAutoRedDown extends OpMode {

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

        private final Pose start = poseFactory.of(59.9464, 132.1573, 270);
        private final Pose path1 = poseFactory.of(11.5508, 120.1211, 0);
        private final Pose path1Control1 = poseFactory.of(70.4384, 108.7603, 0);
        private final Pose path1Control2 = poseFactory.of(55.899, 95.6229, 0);


        public Path path1() {
            return Paths.curve(start, path1Control1, path1Control2, path1).linear(start, path1);
        }

        public Command autoRoutine() {
            return sequential(
                    waitMs(10000),
                    instant(() -> shooter.setVelocity(SHOOTER_TARGET_TPS)),
                    waitMs(1000),
                    instant(() -> intake.setPower(1.0)),
                    waitMs(2000),
                    instant(() -> {
                        shooter.setVelocity(0);
                        intake.setPower(0.0);
                    }),
                    follow(follower, path1())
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