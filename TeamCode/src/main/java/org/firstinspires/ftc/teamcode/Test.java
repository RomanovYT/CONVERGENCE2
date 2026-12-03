package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name="Test")
public class Test extends OpMode{

    private Follower follower;
    private boolean lastStart = false;
    private Servo JustinTucker = null;
    private final ShooterSub shooter = new ShooterSub();
    private DcMotor intake;

    private IncrementServo JustinTuckerIncrement;
    private IncrementMotor shooterIncrement;
    private static final double SERVO_POS_OUT = 0.325;
    private static final double SERVO_POS_IN = 0.85;

    private static final SlewRateLimiter intakeLimiter = new SlewRateLimiter(1.0);
    private TurretSub turret = new TurretSub();
    private ElementQueueSub elementQueue = new ElementQueueSub();
    private DcMotor cycloid;

    @Override
    public void init() {

        cycloid = hardwareMap.get(DcMotor.class, "cycloid");

        /* JustinTucker = hardwareMap.get(Servo.class, "Justin Tucker");
        JustinTuckerIncrement = new IncrementServo(JustinTucker, 0.85, 1, -1, 0.01);

        JustinTucker.setPosition(SERVO_POS_IN);

         */
    }


    @Override
    public void start() {
    }

    @Override
    public void loop() {

        double cycloidpower = gamepad1.left_stick_x;
        cycloid.setPower(cycloidpower);
    }
}
