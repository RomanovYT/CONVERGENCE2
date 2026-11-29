package org.firstinspires.ftc.teamcode.AI;

/**
 * The high-level navigation choices the decision network picks between. The network says WHAT
 * to do next; PedroPathing does the driving. The order here is the order of the network's
 * output logits (and is recorded in weight files), so don't reorder without retraining.
 */
public enum StrategyAction {
    STAY,            // keep doing nothing new
    GO_SHOOT_A,      // drive to shooting spot A  (where the "Up" autos start and take their first shot)
    GO_SHOOT_B,      // drive to shooting spot B  (where the two-shot autos take their second shot)
    GO_INTAKE,       // drive to the intake spot
    GO_PARK,         // drive to the park spot
    CHASE_1,         // drive toward the most confident detected element
    CHASE_2,         // ... the second most confident
    CHASE_3;         // ... the third

    public static final int COUNT = values().length;

    /** 1, 2 or 3 for the CHASE_n actions, 0 otherwise. */
    public int chaseSlot() {
        switch (this) {
            case CHASE_1: return 1;
            case CHASE_2: return 2;
            case CHASE_3: return 3;
            default: return 0;
        }
    }

    /** Comma-separated names in logit order, as stored in weight files. */
    public static String namesJoined() {
        StringBuilder s = new StringBuilder();
        for (StrategyAction a : values()) {
            s.append(s.length() == 0 ? "" : ",").append(a.name());
        }
        return s.toString();
    }
}
