package org.firstinspires.ftc.teamcode.AI;

/**
 * Hard rules that decide whether a volley may start, whatever the network wants. The network
 * only proposes WHEN; these checks keep it from firing while moving, off target, out of time,
 * or twice in a row.
 */
public final class FireGate {
    public static final double MAX_SPEED_IN_PER_S = 4.0;       // "stopped"
    public static final double MIN_TIME_REMAINING_S = 1.0;
    public static final long MIN_INTERVAL_MS = 1500;            // after the previous volley ended

    private FireGate() {}

    /** @return null if firing is allowed, otherwise the reason it isn't */
    public static String blockReason(boolean busy, double speedInPerS, boolean aimedOrBlind,
                                     double timeRemainingSeconds, long msSinceLastVolley) {
        if (busy) {
            return "busy";
        }
        if (speedInPerS > MAX_SPEED_IN_PER_S) {
            return "moving";
        }
        if (!aimedOrBlind) {
            return "turret not on target";
        }
        if (timeRemainingSeconds < MIN_TIME_REMAINING_S) {
            return "out of time";
        }
        if (msSinceLastVolley < MIN_INTERVAL_MS) {
            return "just fired";
        }
        return null;
    }
}
