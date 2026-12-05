package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSub;

/** Everything an autonomous route needs, bundled so route builders take one argument. */
public final class AutoContext {
    public final Follower follower;
    public final ShooterSub shooter;
    public final DcMotor intake;
    public final SensorWaits waits;
    public final AutoAim aim;
    public final Relocalizer relocalizer;

    public AutoContext(Follower follower, ShooterSub shooter, DcMotor intake,
                       SensorWaits waits, AutoAim aim, Relocalizer relocalizer) {
        this.follower = follower;
        this.shooter = shooter;
        this.intake = intake;
        this.waits = waits;
        this.aim = aim;
        this.relocalizer = relocalizer;
    }
}
