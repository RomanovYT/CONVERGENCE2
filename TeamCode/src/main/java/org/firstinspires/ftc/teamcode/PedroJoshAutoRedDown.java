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
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name= "PedroJoshAutoRedDown")
public class PedroJoshAutoRedDown extends OpMode {

    private Follower follower;
    private final AutoPaths autoPaths = new AutoPaths();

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