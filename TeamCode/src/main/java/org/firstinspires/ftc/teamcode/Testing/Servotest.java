package org.firstinspires.ftc.teamcode.Testing;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

/**
 *  0 is up position
 *  0.36 is down position for flower intake - note Servo does need to be Reversed!!
 *  servo1.setDirection(Servo.Direction.REVERSE); USE!!
 *0.5 or 0.4(range) for fliker this is for scrim
 */



@TeleOp
@Configurable
public class Servotest extends OpMode {

    public Servo servo1;

    static double pos = 1;

//    public Servo servo2;

//    public CRServo servo3;

    @Override
    public void init() {
        servo1 = hardwareMap.get(Servo.class, "stopper");
        servo1.setDirection(Servo.Direction.FORWARD);
        servo1.setPosition(0);

//        servo2 = hardwareMap.get(Servo.class, "flick");
//        servo2.setDirection(Servo.Direction.FORWARD);
//        servo2.setPosition(0);

//        servo3 = hardwareMap.get(CRServo.class, "intake");
//        servo3.setDirection(CRServo.Direction.FORWARD);
    }

    public void loop() {

//        if (gamepad1.leftBumperWasPressed()) {
//            servo3.setPower(-1);
//        }
//
//        if (gamepad1.rightBumperWasPressed()) {
//            servo3.setPower(1);
//        }
//
//        if (gamepad1.xWasPressed()) {
//            servo3.setPower(0);
//        }
//
        if (gamepad1.dpad_down) {
            servo1.setPosition(0.25);
        }

        if (gamepad1.dpad_up) {
            servo1.setPosition(pos);

        }
        if (gamepad1.dpad_right) {
            servo1.setPosition(0.5);

        }
        if (gamepad1.dpad_left) {
            servo1.setPosition(0.09);

        }

        if (gamepad1.aWasPressed()) {
            servo1.setPosition(0);

        }

      if (gamepad1.bWasPressed()) {
            servo1.setPosition(1);
      }

//        if (gamepad2.a) {
//            servo2.setPosition(0.44);
//        }
//
//        if (gamepad2.b) {
//            servo2.setPosition(0.43);
//        }
//
//        if (gamepad2.x) {
//            servo2.setPosition(0.455);
//        }
//
//        if (gamepad2.y) {
//            servo2.setPosition(0.435);
//        }
//
//        if (gamepad2.dpad_up) {
//            servo2.setPosition(0.5);
//        }
//
//        if (gamepad2.dpad_left) {
//            servo2.setPosition(0);
//        }
//
//        if (gamepad2.dpad_right) {
//            servo2.setPosition(0.44);
//        }
        telemetry.addData("Target Velocity", servo1.getPosition());
        telemetry.addData("current position", servo1.getPosition());
        telemetry.update();
    }
}