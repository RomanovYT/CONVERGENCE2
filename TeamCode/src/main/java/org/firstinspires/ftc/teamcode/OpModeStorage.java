package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
public class OpModeStorage {
    public static Pose autonomousEndPose = new Pose(0, 0,0);
    /** The alliance chosen in the last autonomous opmode (null until one has run). */
    public static AutoRoutes.Alliance alliance = null;
}
