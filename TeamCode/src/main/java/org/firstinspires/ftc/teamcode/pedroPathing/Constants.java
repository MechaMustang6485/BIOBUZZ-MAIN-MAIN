package org.firstinspires.ftc.teamcode.pedroPathing;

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
        c.frontLeftName.set("Fl");
        c.frontRightName.set("Fr");
        c.backLeftName.set("Bl");
        c.backRightName.set("Br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

//    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
//        c.name.set("pinpoint");
//        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        c.xPodOffset.set(-0.0935028575536773);
//        c.yPodOffset.set(-1.3671076016163262);
//        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
//        c.globalDistanceUnit.set(DistanceUnit.INCH);
//        c.offsetUnits.set(DistanceUnit.INCH);
//
//    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(1.490597612275852);
        c.yPodOffset.set(-0.8052452718179057);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });


    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3603970250631311);
                Controller secondaryTranslationalForward = Controller.proportional(0.13315707077495928);
                Controller primaryTranslationalLateral = Controller.proportional(0.5756555152519119);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21268933108692326);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01294338141451486));
                c.brake.set(Controller.proportionalFeedforward(0.011001874202337631));

                c.headingFeedback.set(Controller.proportional(5.802544906295669));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.043870129167847806, 0.005245635106897368));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0723661185426499, 0.05834891281178801));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001481629332786691, 0.0017776538958957663));

                c.maxAchievableForwardVelocity.set(73.917907775214);
                c.maxAchievableStrafeVelocity.set(59.02189583008972);
                c.naturalForwardDeceleration.set(36.73824371387667);
                c.naturalStrafeDeceleration.set(63.47276125892182);
            }
    );


/*
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.40256112522257914);
                Controller secondaryTranslationalForward = Controller.proportional(0.14873557913836935);
                Controller primaryTranslationalLateral = Controller.proportional(0.5756555152519119);
                Controller secondaryTranslationalLateral = Controller.proportional(0.21268933108692326);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013274025008371127));
                c.brake.set(Controller.proportionalFeedforward(0.011282921257115457));

                c.headingFeedback.set(Controller.proportional(6.4439697046644495));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04699299608979817, 0.004946540818886032));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0981999070021507, 0.0876893520700194));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013148257275511458, 2.6115868679305954E-4));

                c.maxAchievableForwardVelocity.set(76.50805752587392);
                c.maxAchievableStrafeVelocity.set(48.08209089891383);
                c.naturalForwardDeceleration.set(27.787357361144235);
                c.naturalStrafeDeceleration.set(63.47276125892182);
            }
    );

 */


}


