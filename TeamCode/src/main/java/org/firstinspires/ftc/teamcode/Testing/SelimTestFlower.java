package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Disabled
@TeleOp
public class SelimTestFlower extends OpMode {


    double Pos = 0;
    private Servo e;

    @Override
    public void init() {
        e = hardwareMap.get(Servo.class, "flower");
    }

    @Override
    public void loop() {
        e.setPosition(Pos);


        if (gamepad1.dpadUpWasPressed()) {
            Pos = Pos + 0.1;
        }

        if (gamepad1.dpadDownWasPressed()) {
            Pos = Pos - 0.1;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            Pos = Pos + 1;
        }

        if (gamepad1.dpadRightWasPressed()) {
            Pos = Pos -1;
        }


        telemetry.addData("Value", e.getPosition());
        telemetry.addData("Pos Value", Pos);
        telemetry.addLine("Dpad up: add 0.1");
        telemetry.addLine("Dpad down: remove 0.1");
        telemetry.addLine("Dpad left: add 1");
        telemetry.addLine("Dpad right: remove 1");
    }
}
