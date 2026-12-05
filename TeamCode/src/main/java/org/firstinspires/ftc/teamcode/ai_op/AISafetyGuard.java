package org.firstinspires.ftc.teamcode.ai_op;

/**
 * Safety layer between the AI's raw outputs and the robot's motors.
 *
 * - Clamps drivetrain/intake outputs to configurable limits (and turns NaN/infinity into 0).
 * - Trips (latches off, no reset until the opmode is restarted) on any of:
 *     kill switch pressed, total run time exceeded, AI acting continuously for too long,
 *     or the AI thread no longer running.
 *
 * Contains no FTC SDK code, so it can be unit-tested on a laptop.
 */
public class AISafetyGuard {
    private final double maxRunSeconds;
    private final double maxContinuousActionSeconds;
    private final double maxDrive;
    private final double maxStrafe;
    private final double maxTurn;
    private final double maxIntake;

    private double runSeconds = 0.0;
    private double continuousActionSeconds = 0.0;
    private boolean tripped = false;
    private String tripReason = "";

    public AISafetyGuard(double maxRunSeconds, double maxContinuousActionSeconds,
                         double maxDrive, double maxStrafe, double maxTurn, double maxIntake) {
        this.maxRunSeconds = maxRunSeconds;
        this.maxContinuousActionSeconds = maxContinuousActionSeconds;
        this.maxDrive = maxDrive;
        this.maxStrafe = maxStrafe;
        this.maxTurn = maxTurn;
        this.maxIntake = maxIntake;
    }

    /**
     * Call once per loop, before applying any AI output.
     *
     * @param dtSeconds     time since the previous call
     * @param killPressed   true while the kill switch is held
     * @param aiThreadAlive false if the AI thread has died
     * @param aiWantsToAct  true if the AI is asking to drive this loop
     */
    public void update(double dtSeconds, boolean killPressed, boolean aiThreadAlive, boolean aiWantsToAct) {
        if (tripped) {
            return;
        }
        runSeconds += dtSeconds;

        if (killPressed) {
            trip("Kill switch pressed");
        } else if (!aiThreadAlive) {
            trip("AI thread stopped");
        } else if (runSeconds > maxRunSeconds) {
            trip("Run time limit reached");
        } else if (aiWantsToAct) {
            continuousActionSeconds += dtSeconds;
            if (continuousActionSeconds > maxContinuousActionSeconds) {
                trip("Continuous AI action limit reached");
            }
        } else {
            continuousActionSeconds = 0.0;
        }
    }

    /** Trips for a reason decided outside this class (e.g. no trained weights). Latched like any other trip. */
    public void forceTrip(String reason) {
        if (!tripped) {
            trip(reason);
        }
    }

    private void trip(String reason) {
        tripped = true;
        tripReason = reason;
    }

    public boolean isTripped() {
        return tripped;
    }

    public String getTripReason() {
        return tripReason;
    }

    public double getRunSeconds() {
        return runSeconds;
    }

    public double getContinuousActionSeconds() {
        return continuousActionSeconds;
    }

    public double clampDrive(double v) {
        return clamp(v, maxDrive);
    }

    public double clampStrafe(double v) {
        return clamp(v, maxStrafe);
    }

    public double clampTurn(double v) {
        return clamp(v, maxTurn);
    }

    public double clampIntake(double v) {
        return clamp(v, maxIntake);
    }

    private static double clamp(double v, double max) {
        if (Double.isNaN(v) || Double.isInfinite(v)) {
            return 0.0;
        }
        return Math.max(-max, Math.min(max, v));
    }
}
