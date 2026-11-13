package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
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

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name= "PedroJoshAutoBlueUp")
public class PedroJoshAutoBlueUp extends OpMode {

    private Follower follower;
    private final AutoPaths autoPaths = new AutoPaths();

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
                    follow(follower, path1()),
                    waitMs(1000),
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