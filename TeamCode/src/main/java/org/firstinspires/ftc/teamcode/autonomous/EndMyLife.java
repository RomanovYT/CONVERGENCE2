package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

@Autonomous(name="EndMyLife", group="Autonomous", preselectTeleOp="DummyTele")
public class EndMyLife extends LinearOpMode {

    private AutoRoutes.Alliance alliance = AutoRoutes.Alliance.BLUE;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(10.0969, 132.4161, -90);
    private final Pose path1Pose = poseFactory.of(11.9662, 119.9134, 0);
    private final Pose path1Control1 = poseFactory.of(33.1552, 127.0904, 0);
    private final Pose path1Control2 = poseFactory.of(29.728, 101.6983, 0);
    private final Pose path1Control3 = poseFactory.of(51.5372, 100.6597, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1Control2, path1Control3, path1Pose).linear(start, path1Pose);
    }

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);

        boolean prevX = false, prevB = false, prevLeft = false, prevRight = false;
        while (!isStarted() && !isStopRequested()) {
            boolean x = gamepad1.x;
            boolean b = gamepad1.b;
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;

            if ((x && !prevX) || (left && !prevLeft)) {
                alliance = AutoRoutes.Alliance.BLUE;
            }
            if ((b && !prevB) || (right && !prevRight)) {
                alliance = AutoRoutes.Alliance.RED;
            }
            prevX = x;
            prevB = b;
            prevLeft = left;
            prevRight = right;

            telemetry.addLine("--- ALLIANCE SELECTION (gamepad1) ---");
            telemetry.addData("Alliance", alliance + "   (X / D-pad left = Blue, B / D-pad right = Red)");
            telemetry.update();
            sleep(20);
        }

        waitForStart();

        try {
            if (opModeIsActive()) {
                follower.setPose(start);
                follower.update();
                follower.follow(path1());

                while (opModeIsActive() && !follower.atParametricEnd()) {
                    follower.update();
                    telemetry.addData("X", follower.pose().x());
                    telemetry.addData("Y", follower.pose().y());
                    telemetry.update();
                }
            }
        } finally {
            OpModeStorage.autonomousEndPose = follower.pose();
            OpModeStorage.alliance = alliance;
        }
    }
}
