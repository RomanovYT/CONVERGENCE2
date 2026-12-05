package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.autonomous.AutoRoutes;

public class OpModeStorage {
    public static Pose autonomousEndPose = new Pose(0, 0,0);
    /** The alliance chosen in the last autonomous opmode (null until one has run). */
    public static AutoRoutes.Alliance alliance = null;
}
