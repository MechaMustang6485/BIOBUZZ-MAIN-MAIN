package org.firstinspires.ftc.teamcode.Testing;



import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.SubSystem.SorterLogic;


@Disabled
@TeleOp
//@Configurable
public class Shooter extends OpMode {

    public Servo Flicker;

    public DcMotorEx Motortop;
    public DcMotorEx MotorBottom;

    public SorterLogic revolver;

//    private Servo arm;
//    private double armup = 0.15;
//    private double armdown = 0;

    public static double highVelocity =10000;
    public static double lowVelocity = 900;


    double curTargetVelocity = highVelocity;


    
  static   double F = 0;

    static double P = 0;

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
        Motortop.setDirection(DcMotorSimple.Direction.FORWARD);

        revolver = new SorterLogic(hardwareMap);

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

        if (gamepad2.dpad_up || gamepad1.right_stick_button) {
            Flicker.setPosition(0.425);
        } else { Flicker.setPosition(0); }

        if (gamepad2.dpad_down) {
            Flicker.setPosition(0);
        }

        if (gamepad2.rightBumperWasPressed() || gamepad1.rightBumperWasPressed()) {
            P = 0;
        }

        if (gamepad1.aWasPressed()) {
            if (revolver.getTarget() == 0) {
                revolver.setTargetPosition(73);
            } else if (revolver.getTarget() == 73) {
                revolver.setTargetPosition(146);
            } else if (revolver.getTarget() == 146) {
                revolver.setTargetPosition(219);
            } else {
                revolver.setTargetPosition(73);
            }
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
