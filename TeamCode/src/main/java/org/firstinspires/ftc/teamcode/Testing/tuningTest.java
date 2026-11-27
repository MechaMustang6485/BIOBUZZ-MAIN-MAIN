package org.firstinspires.ftc.teamcode.Testing;


import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.SubSystem.SorterLogic;


@Disabled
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
