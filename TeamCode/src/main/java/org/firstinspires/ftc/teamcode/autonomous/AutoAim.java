package org.firstinspires.ftc.teamcode.autonomous;

import org.firstinspires.ftc.teamcode.subsystems.TurretSub;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSub;
import org.firstinspires.ftc.teamcode.subsystems.ElementQueueSub;

/**
 * Auto-aim and shot-speed selection for autonomous, built on the same pieces as the TeleOp:
 * Limelight tx drives the turret, Limelight distance feeds the RPM lookup table, and the
 * element queue decides which table (pollen / nectar).
 *
 * With no Limelight (turret == null) everything degrades to the old fixed behavior:
 * default RPM, and "aimed" is always true.
 */
public class AutoAim {
    public static final double AIM_TOLERANCE_DEG = 2.0;
    /** Top of the kF table in ShooterSub; anything above this is treated as a bad lookup value. */
    public static final double MAX_RPM = 5000.0;

    private final TurretSub turret;          // null = no Limelight
    private final ShooterSub shooter;
    private final ElementQueueSub queue;     // null = no element sensors

    private double lastDistance = -1.0;
    private double lastRpm = ShooterSub.DEFAULT_TARGET_RPM;
    private boolean lastUsedLookup = false;

    public AutoAim(TurretSub turretOrNull, ShooterSub shooter, ElementQueueSub queueOrNull) {
        this.turret = turretOrNull;
        this.shooter = shooter;
        this.queue = queueOrNull;
    }

    public boolean isAvailable() {
        return turret != null;
    }

    /** Call every loop: lets the turret track the target. */
    public void update() {
        if (turret != null) {
            turret.update(false, 0.0);
        }
    }

    /** Target visible and centered. */
    public boolean isAimed() {
        return turret != null && turret.hasTarget() && Math.abs(turret.getTargetTx()) <= AIM_TOLERANCE_DEG;
    }

    /** Centered, or nothing to aim at (then waiting would not help). */
    public boolean isAimedOrBlind() {
        if (turret == null || !turret.hasTarget()) {
            return true;
        }
        return Math.abs(turret.getTargetTx()) <= AIM_TOLERANCE_DEG;
    }

    /** RPM for the current distance, or the default when there is no usable lookup value. */
    public double chooseRpm() {
        lastUsedLookup = false;
        lastDistance = -1.0;
        if (turret == null) {
            return ShooterSub.DEFAULT_TARGET_RPM;
        }
        double distance = turret.getDistance();
        lastDistance = distance;
        if (distance <= 0) {
            return ShooterSub.DEFAULT_TARGET_RPM;
        }
        boolean pollen = queue != null && queue.isPollenNext();
        ShooterSettings settings = pollen
                ? ShooterSettings.getPollenSettings(distance)
                : ShooterSettings.getNectarSettings(distance);
        double rpm = sanitizeRpm(settings.rpm);
        lastUsedLookup = rpm == settings.rpm;
        return rpm;
    }

    /** Zero, negative, NaN or out-of-range values (e.g. an uncalibrated table) fall back to the default. */
    public static double sanitizeRpm(double rpm) {
        if (Double.isNaN(rpm) || rpm <= 0 || rpm > MAX_RPM) {
            return ShooterSub.DEFAULT_TARGET_RPM;
        }
        return rpm;
    }

    public void spinUpForShot() {
        lastRpm = chooseRpm();
        shooter.setRpm(lastRpm);
    }

    public double getLastRpm() {
        return lastRpm;
    }

    public double getLastDistance() {
        return lastDistance;
    }

    /** False when the last shot used the default RPM (no tag in view, or the table value was unusable). */
    public boolean lastShotUsedLookup() {
        return lastUsedLookup;
    }
}
