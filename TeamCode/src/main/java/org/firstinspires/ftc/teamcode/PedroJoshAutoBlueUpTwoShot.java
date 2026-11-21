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
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name= "PedroJoshAutoBlueUpTwoShot")
public class PedroJoshAutoBlueUpTwoShot extends OpMode {

    private Follower follower;
    private final AutoPaths autoPaths = new AutoPaths();

    private DcMotorEx shooter;
    private DcMotor intake;
    private static final double TICKS_PER_REV = 28.0;
    private static final double SHOOTER_TARGET_RPM = 5700;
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

        private final Pose start = poseFactory.of(84.6635, 132.4161, 270);
        private final Pose intakePath = poseFactory.of(132.0205, 132.3758, 0);
        private final Pose intakePathControl1 = poseFactory.of(81.2392, 94.5843, 0);
        private final Pose intakePathControl2 = poseFactory.of(129.6348, 135.0611, 0);
        private final Pose intakePathControl3 = poseFactory.of(80.5122, 131.4003, 0);
        private final Pose intakePathControl4 = poseFactory.of(116.1858, 131.9455, 0);
        private final Pose intakePathSegment1Start = poseFactory.of(132.0205, 132.3758, 270);
        private final Pose intakePathSegment1End = poseFactory.of(132.0205, 132.3758, 0);
        private final Pose intakePathSegment2Start = poseFactory.of(132.0205, 132.3758, 0);
        private final Pose intakePathSegment2End = poseFactory.of(132.0205, 132.3758, 0);
        private final Pose goToShoot = poseFactory.of(82.1657, 9.0753, 90);
        private final Pose goToShootControl1 = poseFactory.of(74.8003, 128.6482, 0);
        private final Pose goToShootControl2 = poseFactory.of(79.0063, 136.4891, 0);
        private final Pose goToShootControl3 = poseFactory.of(78.2794, 83.2124, 0);
        private final Pose goToShootSegment1Start = poseFactory.of(82.1657, 9.0753, 0);
        private final Pose goToShootSegment1End = poseFactory.of(82.1657, 9.0753, 90);
        private final Pose goToShootSegment2Start = poseFactory.of(82.1657, 9.0753, 90);
        private final Pose goToShootSegment2End = poseFactory.of(82.1657, 9.0753, 90);
        private final Pose parkStart = poseFactory.of(82.1657, 9.0753, 90);
        private final Pose park = poseFactory.of(129.1407, 22.0999, 180);
        private final Pose parkControl1 = poseFactory.of(76.6696, 34.1417, 0);

        public Path intakePath() {
            return Paths.curve(start, intakePathControl1, intakePathControl2, intakePathControl3, intakePathControl4, intakePath).heading(Interpolator.piecewise().until(0.644, Interpolator.linear(intakePathSegment1Start, intakePathSegment1End)).until(1, Interpolator.linear(intakePathSegment2Start, intakePathSegment2End))).with(Constants.foresightConfig.maxPathSpeed.at(0.5));
        }

        public Path goToShoot() {
            return Paths.curve(intakePath, goToShootControl1, goToShootControl2, goToShootControl3, goToShoot).heading(Interpolator.piecewise().until(0.572, Interpolator.linear(goToShootSegment1Start, goToShootSegment1End)).until(1, Interpolator.linear(goToShootSegment2Start, goToShootSegment2End)));
        }

        public Path park() {
            return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
        }


        public Command autoRoutine() {
            return sequential(
                    instant(() -> shooter.setVelocity(SHOOTER_TARGET_TPS)),
                    waitMs(1000),
                    instant(() -> intake.setPower(1.0)),
                    waitMs(2000),
                    instant(() -> {
                        shooter.setVelocity(0);
                    }),
                    waitMs(500),
                    follow(follower, intakePath()),
                    waitMs(5000),
                    instant(() -> intake.setPower(0.0)),
                    follow(follower, goToShoot()),
                    instant(() -> shooter.setVelocity(SHOOTER_TARGET_TPS)),
                    waitMs(1000),
                    instant(() -> intake.setPower(1.0)),
                    waitMs(2000),
                    instant(() -> {
                        shooter.setVelocity(0);
                        intake.setPower(0.0);
                    }),
                    follow(follower, park())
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