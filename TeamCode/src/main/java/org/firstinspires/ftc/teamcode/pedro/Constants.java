package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new TwoWheelLocalizer(h,localizerConfig),
                new Mecanum(h,drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("motorFE");
        c.frontRightName.set("motorFD");
        c.backLeftName.set("motorTE");
        c.backRightName.set("motorTD");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("motorFE");
        c.yPodName.set("motorTD");
        c.imuName.set("imu");
        c.xPodOffset.set(4.573522023289408);
        c.yPodOffset.set(-8.706662174142876);
        c.forwardTicksToInches.set(0.00296843434970923101474505940528);
        c.strafeTicksToInches.set(0.00296843434970923101474505940528);
        c.xPodDirection.set(Encoder.REVERSE);
        c.yPodDirection.set(Encoder.REVERSE);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.RIGHT
        )));
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(1.9565184020200488);
                Controller secondaryTranslationalForward = Controller.proportional(0.7228812704118676);
                Controller primaryTranslationalLateral = Controller.proportional(0.6227073231298874);
                Controller secondaryTranslationalLateral = Controller.proportional(0.23007371685037367);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.022891519743992925));
                c.brake.set(Controller.proportionalFeedforward(0.019457791782393985));

                c.headingFeedback.set(Controller.proportional(1.1067454823119014));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04689429234822717, 0.0));

                c.linearBrakeCoefficients.set(Matrix.diag(0.17220772867723508, 0.0791894572199373));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0, 0.002032444630401838));

                c.maxAchievableForwardVelocity.set(46.4244327141823);
                c.maxAchievableStrafeVelocity.set(38.342046477197854);
                c.naturalForwardDeceleration.set(67.75204444602794);
                c.naturalStrafeDeceleration.set(91.26094214834463);
            }
    );
}