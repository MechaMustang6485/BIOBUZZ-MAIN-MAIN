package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.SubSystem.SorterLogic;


import java.util.List;


@TeleOp
//@Config
public class tuningTest extends OpMode {


    SorterLogic Revolver;
    private CRServo intake;

    private Servo fliker;

    @Override
    public void init(){

        Revolver = new SorterLogic(hardwareMap);
        intake =  hardwareMap.get(CRServo.class, "intake");
        intake.setPower(0);

        fliker = hardwareMap.get(Servo.class, "flick");
        fliker.setDirection(Servo.Direction.FORWARD);
        fliker.setPosition(0);

    }


    @Override
    public void loop() {
        Revolver.update();
        updateTelemetry();
        if (gamepad1.a) {
            intake.setPower(1);
        }

        if (gamepad1.b) {
            intake.setPower(0);
        }

        if (gamepad1.x) {
            intake.setPower(-1);
        }
    }


    private void updateTelemetry() {
        telemetry.addData("Encoder", Revolver.getEncoder());
        telemetry.addData("target", Revolver.getTarget());
        telemetry.update();
    }
}
