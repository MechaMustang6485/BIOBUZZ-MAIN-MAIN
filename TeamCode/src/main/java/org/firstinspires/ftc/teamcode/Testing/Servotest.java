package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/**
 *  0 is up position
 *  0.36 is down position for flower intake - note Servo does need to be Reversed!!
 *  servo1.setDirection(Servo.Direction.REVERSE); USE!!
 *0.5 or 0.4(range) for fliker this is for scrim
 */



@TeleOp
public class Servotest extends OpMode {

    public Servo servo1;

    public Servo servo2;

    @Override
    public void init() {
        servo1 = hardwareMap.get(Servo.class, "servo1");
        servo1.setDirection(Servo.Direction.REVERSE);
        servo1.setPosition(0);

        servo2 = hardwareMap.get(Servo.class, "servo2");
        servo2.setDirection(Servo.Direction.FORWARD);
        servo2.setPosition(0);
    }

    public void loop() {


        if (gamepad1.dpad_down) {
            servo1.setPosition(0.35);
        }

        if (gamepad1.dpad_up) {
            servo1.setPosition(0.34);

        }
        if (gamepad1.dpad_right) {
            servo1.setPosition(0.37);

        }
        if (gamepad1.dpad_left) {
            servo1.setPosition(0.36);

        }

        if (gamepad1.aWasPressed()) {
            servo1.setPosition(0);

        }

        if (gamepad1.bWasPressed()) {
            servo1.setPosition(1);
        }

        if (gamepad2.a) {
            servo2.setPosition(0.6);
        }

        if (gamepad2.b) {
            servo2.setPosition(0.7);
        }

        if (gamepad2.x) {
            servo2.setPosition(0.3);
        }

        if (gamepad2.y) {
            servo2.setPosition(0.4);
        }

        if (gamepad2.dpad_up) {
            servo2.setPosition(0.5);
        }

        if (gamepad2.dpad_left) {
            servo2.setPosition(0);
        }

        if (gamepad2.dpad_right) {
            servo2.setPosition(1);
        }
        telemetry.addData("Target Velocity", servo1.getPosition());
        telemetry.update();
    }
}