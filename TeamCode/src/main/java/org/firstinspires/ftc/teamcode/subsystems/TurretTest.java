package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.subsystems.TurretSub;

/**
 * Bench test for the Limelight-driven turret and the two shooter motors. Nothing else is touched:
 * no drivetrain, no other mechanisms.
 *
 * Turret (TurretSub: Limelight "limelight" + servo "turretServo"), the same control TeleOp uses:
 *   default          the Limelight steers the turret toward the target
 *   hold X + right stick X   manual override (stick right = position goes up)
 *
 * Shooter (motors "tSpinShooter" and "bSpinShooter"):
 *   right trigger    power, the same value sent to both motors. Release = stop.
 *
 * To judge the turret: put an AprilTag in view and watch the turret turn toward it until tx
 * settles near 0. The screen also shows which way the target is, and which way the turret is being
 * driven, so a turret that turns AWAY from the target is easy to spot.
 */
@TeleOp(name = "Turret Test", group = "Tests")
public class TurretTest extends OpMode {
    private static final String TOP_SHOOTER_NAME = "tSpinShooter";
    /* private static final String BOTTOM_SHOOTER_NAME = "bSpinShooter"; */

    // Both motors get the same power. If your two flywheels need to spin opposite ways, flip one of
    // these (the power value sent to both stays the same).
    private static final boolean TOP_REVERSED = false;
    private static final boolean BOTTOM_REVERSED = false;
    private static final double POWER_LIMIT = 1.0;     // the right trigger scales up to this

    private static final double CENTERED_TX_DEGREES = 1.0;   // |tx| below this counts as "centered"
    private static final double MOVE_EPSILON = 1e-6;

    private final TurretSub turret = new TurretSub();
    private DcMotorEx topShooter;
    /* private DcMotorEx bottomShooter; */

    private double lastPosition = 0.79;
    private double shooterPower = 0.0;

    @Override
    public void init() {
        turret.init(hardwareMap);   // starts the Limelight
        lastPosition = turret.getCurrentPosition();

        topShooter = hardwareMap.get(DcMotorEx.class, TOP_SHOOTER_NAME);
        /* bottomShooter = hardwareMap.get(DcMotorEx.class, bottomShooter); */
        topShooter.setDirection(TOP_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        /* bottomShooter.setDirection(BOTTOM_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD); */
        /* for (DcMotorEx motor : new DcMotorEx[]{topShooter, bottomShooter}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power, no speed control
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0.0);
        } */
        for (DcMotorEx motor : new DcMotorEx[]{topShooter}) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);   // plain power, no speed control
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setPower(0.0);
        }
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Turret follows the Limelight target. Hold X + right stick X = manual override.");
        telemetry.addLine("Right trigger = power for both shooter motors (tSpinShooter, bSpinShooter).");
        telemetry.addData("Limelight sees target", turret.hasTarget() ? "yes" : "no");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean manual = gamepad1.x;
        turret.update(manual, gamepad1.right_stick_x);

        shooterPower = Math.max(0.0, Math.min(1.0, gamepad1.right_trigger)) * POWER_LIMIT;
        topShooter.setPower(shooterPower);
        /* bottomShooter.setPower(shooterPower); */

        double position = turret.getCurrentPosition();
        double moved = position - lastPosition;
        lastPosition = position;

        telemetry.addData("Turret mode", manual ? "MANUAL (X held)" : "LIMELIGHT TRACKING");
        telemetry.addData("Turret position", "%.3f   (%s)", position,
                Math.abs(moved) < MOVE_EPSILON ? "holding" : (moved > 0 ? "position rising" : "position falling"));
        if (turret.hasTarget()) {
            double tx = turret.getTargetTx();
            String side = Math.abs(tx) < CENTERED_TX_DEGREES ? "centered" : (tx > 0 ? "target is to the RIGHT" : "target is to the LEFT");
            telemetry.addData("Limelight", "tx = %+.2f deg  (%s)", tx, side);
            double distance = turret.getDistance();
            telemetry.addData("Tag distance", distance > 0 ? String.format("%.1f in", distance) : "n/a");
        } else {
            telemetry.addData("Limelight", "no target (turret holds its position)");
        }
        telemetry.addData("Shooter power", "%.2f  (top motor)", shooterPower);
        telemetry.addData("tSpinShooter velocity", "%.0f ticks/s", topShooter.getVelocity());
        /* telemetry.addData("bSpinShooter velocity", "%.0f ticks/s", bottomShooter.getVelocity()); */
        telemetry.update();
    }

    @Override
    public void stop() {
        if (topShooter != null) {
            topShooter.setPower(0.0);
        }
        /* if (bottomShooter != null) {
            bottomShooter.setPower(0.0);
        } */
    }
}