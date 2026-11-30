package org.firstinspires.ftc.teamcode.AI;

/**
 * Everything the AI knows about the robot at one instant, in physical units.
 * Immutable, so it can be handed to the AI thread as a single consistent snapshot.
 * (StateVectorizer does the normalizing.)
 */
public final class RobotSnapshot {
    public final double x;                    // field inches
    public final double y;                    // field inches
    public final double headingDegrees;       // CCW positive
    public final double forwardVelocity;      // in/s, robot frame, + = forward
    public final double leftVelocity;         // in/s, robot frame, + = left
    public final double angularVelocity;      // deg/s, + = counter-clockwise
    public final double intakeFill;           // 0..1, 1.0 = intake full
    public final double timeRemainingSeconds; // seconds left in the current period
    public final boolean allianceBlue;        // true = Blue alliance, false = Red

    public RobotSnapshot(double x, double y, double headingDegrees,
                         double forwardVelocity, double leftVelocity, double angularVelocity,
                         double intakeFill, double timeRemainingSeconds, boolean allianceBlue) {
        this.x = x;
        this.y = y;
        this.headingDegrees = headingDegrees;
        this.forwardVelocity = forwardVelocity;
        this.leftVelocity = leftVelocity;
        this.angularVelocity = angularVelocity;
        this.intakeFill = intakeFill;
        this.timeRemainingSeconds = timeRemainingSeconds;
        this.allianceBlue = allianceBlue;
    }

    /** Placeholder used before the first real update. */
    public static RobotSnapshot empty() {
        return new RobotSnapshot(0, 0, 0, 0, 0, 0, 0, 30.0, false);
    }
}
