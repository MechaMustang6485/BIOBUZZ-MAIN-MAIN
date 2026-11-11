package org.firstinspires.ftc.teamcode.Testing;



import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp
public class Shooter extends OpMode {

    public Servo Flicker;

    public DcMotorEx Motortop;
    public DcMotorEx MotorBottom;

//    private Servo arm;
//    private double armup = 0.15;
//    private double armdown = 0;

    public double highVelocity =6000;
    public double lowVelocity = 900;


    double curTargetVelocity = highVelocity;


    
    double F = 0;

    double P = 0;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};

    int stepIndex = 1;

//    public void initHardware() {
//        initarm();
//        TeleOpControls();
//    }

//    private void initarm() {
//        arm = hardwareMap.get(Servo.class, "arm");
//        arm.setDirection(Servo.Direction.FORWARD);
//    }

    @Override
    public void init() {
        Motortop = hardwareMap.get(DcMotorEx.class,"shooterT");
        Motortop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Motortop.setDirection(DcMotorSimple.Direction.REVERSE);

        MotorBottom = hardwareMap.get(DcMotorEx.class,"shooterB");
        MotorBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        MotorBottom.setDirection(DcMotorSimple.Direction.FORWARD);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        telemetry.addLine("init complete");

        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P, 0, 0, F);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);
        telemetry.addLine("init complete");

        Flicker = hardwareMap.get(Servo.class, "flick");
        Flicker.setDirection(Servo.Direction.FORWARD);
        Flicker.setPosition(0);
    }

//    private void TeleOpControls() {
//        if (gamepad1.xWasPressed()) {
//            arm.setPosition(armup);
//        }
//
//        if (gamepad1.aWasPressed()) {
//            arm.setPosition(armdown);
//        }
//    }

    @Override
    public void loop() {

        if (gamepad1.yWasPressed()) {
            if (curTargetVelocity == highVelocity) {
                curTargetVelocity = lowVelocity;
            } else {curTargetVelocity = highVelocity; }
        }

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }

        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }

        if (gamepad2.dpad_up) {
            Flicker.setPosition(0.45);
        }

        if (gamepad2.b) {
            Flicker.setPosition(0.5);
        }

        if (gamepad2.x) {
            Flicker.setPosition(0.3);
        }

        if (gamepad2.y) {
            Flicker.setPosition(0.43);
        }

        if (gamepad2.dpad_down) {
            Flicker.setPosition(0);
        }

        if (gamepad2.rightBumperWasPressed() || gamepad1.rightBumperWasPressed()) {
            P = 0;
        }

        if (gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed()) {
            terminateOpModeNow();
        }




        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P,0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);

        Motortop.setVelocity(curTargetVelocity);
        MotorBottom.setVelocity(curTargetVelocity);

        double curVelocity = Motortop.getVelocity();
        double error = curTargetVelocity - curVelocity;

        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", "%.2f", curVelocity);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addLine("-----------------------------");
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning f", "%.4f (D-Pad L/R)", F);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);
    }
}
