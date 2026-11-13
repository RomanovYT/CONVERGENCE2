package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.Scheduler.schedule;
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

@Autonomous(name= "PedroJoshAutoBlueDown")
public class PedroJoshAutoBlueDown extends OpMode {

    private Follower follower;
    private final AutoPaths autoPaths = new AutoPaths();

    public class AutoPaths {

        private final PoseFactory poseFactory = PoseFactory.degrees();

        private final Pose start = poseFactory.of(81.3385, 8.9561, 90);
        private final Pose path1 = poseFactory.of(131.148, 22.2324, 180);
        private final Pose path1Control1 = poseFactory.of(77.7772, 24.7625, 0);

        public Path path1() {
            return Paths.curve(start, path1Control1, path1).linear(start, path1);
        }

        public Command autoRoutine() {
            return sequential(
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