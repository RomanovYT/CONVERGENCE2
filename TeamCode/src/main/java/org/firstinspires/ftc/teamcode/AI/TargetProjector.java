package org.firstinspires.ftc.teamcode.AI;

public final class TargetProjector {
    public static final double WEBCAM_FOV_DEG = 60.0;
    public static final double HOP_INCHES = 24.0;

    private TargetProjector() {}

    /**
     * Calculates a target field position (x, y, heading) by hopping toward a detected object on screen.
     */
    public static double[] hopToward(double robotX, double robotY, double robotHeadingDeg,
                                     double screenX, double fovDeg, double hopInches) {
        double angleOffsetDeg = (0.5 - screenX) * fovDeg;
        double absoluteAngleDeg = robotHeadingDeg + angleOffsetDeg;
        double rad = Math.toRadians(absoluteAngleDeg);

        double targetX = robotX + hopInches * Math.cos(rad);
        double targetY = robotY + hopInches * Math.sin(rad);

        return new double[]{targetX, targetY, absoluteAngleDeg};
    }
}
