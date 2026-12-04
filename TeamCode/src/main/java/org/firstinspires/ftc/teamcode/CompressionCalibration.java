package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name="CompressionCalibration")
public class CompressionCalibration extends OpMode{

    private Follower follower;
    private boolean lastStart = false;
    private Servo JustinTucker = null;
    private final ShooterSub shooter = new ShooterSub();
    private DcMotor intake;

    private static final double SERVO_POS_OUT = 0.325;
    private static final double SERVO_POS_IN = 0.85;

    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);
    private TurretSub turret = new TurretSub();
    private ElementQueueSub elementQueue = new ElementQueueSub();
    private DcMotor cycloid;
    private IncrementNumber compressionValue = new IncrementNumber(-1400);

    @Override
    public void init() {

        cycloid = hardwareMap.get(DcMotor.class, "cycloid");
        cycloid.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        cycloid.setPower(1.0);
        cycloid.setTargetPosition(-1400);
        cycloid.setMode(DcMotor.RunMode.RUN_TO_POSITION);

    }


    @Override
    public void start() {
    }

    @Override
    public void loop() {
        compressionValue.update(gamepad2.dpad_right, gamepad2.dpad_left, gamepad2.dpad_up, gamepad2.dpad_down, telemetry);

        cycloid.setTargetPosition((int) compressionValue.getValue());

        if (gamepad2.x) {
            compressionValue.setValue(-1400);
        }
        if (gamepad2.b) {
            compressionValue.setValue(1900);
        }

        telemetry.update();

    }
}