package org.firstinspires.ftc.teamcode.AI;

/**
 * Smooths the network's raw per-frame output into steady choices, so the robot doesn't change its
 * mind every 5 ms. An action only becomes "stable" after the network has preferred it, with enough
 * confidence, continuously for ACTION_DEBOUNCE_MS; until then the previous stable action stands.
 * "Fire" needs fireProbability >= FIRE_THRESHOLD held for FIRE_DEBOUNCE_MS.
 * Time is passed in, so it is easy to test.
 */
public class DecisionGovernor {
    public static final double MIN_ACTION_CONFIDENCE = 0.5;
    public static final long ACTION_DEBOUNCE_MS = 300;
    public static final double FIRE_THRESHOLD = 0.7;
    public static final long FIRE_DEBOUNCE_MS = 200;

    public static final class Output {
        public final StrategyAction action;   // the stable action (STAY = nothing confident yet)
        public final boolean fire;            // the network has wanted to fire for long enough

        Output(StrategyAction action, boolean fire) {
            this.action = action;
            this.fire = fire;
        }
    }

    private StrategyAction stable = StrategyAction.STAY;
    private StrategyAction candidate = StrategyAction.STAY;
    private long candidateSinceMs = 0;
    private boolean hasCandidate = false;
    private long fireSinceMs = -1;

    public Output update(long nowMs, StrategicDecision decision) {
        StrategyAction proposed = decision.confidence() >= MIN_ACTION_CONFIDENCE ? decision.action : StrategyAction.STAY;
        if (!hasCandidate || proposed != candidate) {
            candidate = proposed;
            candidateSinceMs = nowMs;
            hasCandidate = true;
        }
        if (nowMs - candidateSinceMs >= ACTION_DEBOUNCE_MS) {
            stable = candidate;
        }

        if (decision.fireProbability >= FIRE_THRESHOLD) {
            if (fireSinceMs < 0) {
                fireSinceMs = nowMs;
            }
        } else {
            fireSinceMs = -1;
        }
        boolean fire = fireSinceMs >= 0 && nowMs - fireSinceMs >= FIRE_DEBOUNCE_MS;
        return new Output(stable, fire);
    }

    /** Call after acting on a fire request so the next volley needs a fresh debounce. */
    public void acknowledgeFire() {
        fireSinceMs = -1;
    }
}
