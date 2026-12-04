package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

 public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }


     public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
         c.frontLeftName.set("leftFront");
         c.frontRightName.set("rightFront");
         c.backLeftName.set("leftRear");
         c.backRightName.set("rightRear");
         c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
         c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
         c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
         c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
     });

     public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
         c.name.set("pinpoint");
         c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
         c.xPodOffset.set(-2.2390210910106267);
         c.yPodOffset.set(-6.771941297636258);
         c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
         c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
         c.globalDistanceUnit.set(DistanceUnit.INCH);
         c.offsetUnits.set(DistanceUnit.INCH);
     });

     public static ForesightConfig foresightConfig = new ForesightConfig(
             c -> {
                 Controller primaryTranslationalForward = Controller.proportional(0.16429530229560385);
                 Controller secondaryTranslationalForward = Controller.proportional(0.06070272414689556);
                 Controller primaryTranslationalLateral = Controller.proportional(0.2693833214034038);
                 Controller secondaryTranslationalLateral = Controller.proportional(0.09952993920364135);

                 c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                 c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                 c.coast.set(Controller.proportionalFeedforward(0.011515721150406583));
                 c.brake.set(Controller.proportionalFeedforward(0.009788362977845595));

                 c.headingFeedback.set(Controller.proportional(3.835393514643418));
                 c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03459235512323632, 0.009772465840916431));

                 c.linearBrakeCoefficients.set(Matrix.diag(0.059262958128381546, 0.028259948305066007));
                 c.quadraticBrakeCoefficients.set(Matrix.diag(0.001885269999229818, 0.002470200055688683));

                 c.maxAchievableForwardVelocity.set(74.06050466108972);
                 c.maxAchievableStrafeVelocity.set(48.062347203992076);
                 c.naturalForwardDeceleration.set(31.246883651540262);
                 c.naturalStrafeDeceleration.set(56.302623527695474);
             }
     );
}