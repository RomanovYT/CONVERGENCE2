package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.ManualDrive;

@Autonomous(name="EndMyLife", group="Autonomous")
public class EndMyLife extends LinearOpMode {

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);

        waitForStart();

        if (opModeIsActive()) {
            // Command power to drive motors for half a second (500 ms)
            ManualDrive.driveOrHold(follower, 0.5, 0.5, 0.0);
            follower.update();

            sleep(300);

            ManualDrive.driveOrHold(follower, 0.0, 0.0, 0.0);
            follower.update();
        }
    }
}
