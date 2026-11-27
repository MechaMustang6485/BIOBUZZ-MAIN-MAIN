package org.firstinspires.ftc.teamcode.Tuner;




//import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

//@Config
@Disabled
@TeleOp
public class FlyWheel extends OpMode {
    public DcMotorEx flyWheel;
    public DcMotorEx flyWheel2;

    static double highVelocity = 1500;
    static double lowVelocity = 900;

    static double curTargetVelocity = highVelocity;

    static double F = 0;
    static double P = 0;

    @Override
    public void init() {
        flyWheel = hardwareMap.get(DcMotorEx.class, "motorT");
        flyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flyWheel.setDirection(DcMotorSimple.Direction.REVERSE);

        flyWheel2 = hardwareMap.get(DcMotorEx.class, "motorB");
        flyWheel2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flyWheel2.setDirection(DcMotorSimple.Direction.FORWARD);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        flyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        PIDFCoefficients pidfCoefficient = new PIDFCoefficients(P,0,0,F);
        flyWheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficient);

    }

    @Override
    public void loop() {
        //get all our gamepad commands
        // set target velocity
        //update telemetry


        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        flyWheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        PIDFCoefficients pidfCoefficient = new PIDFCoefficients(P,0,0,F);
        flyWheel2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficient);
        //set velocity

        flyWheel.setVelocity(curTargetVelocity);
        flyWheel2.setVelocity(curTargetVelocity);
        double curVelocity = flyWheel.getVelocity();
        double error = curTargetVelocity - curVelocity;

        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", "%2f", curVelocity);
        telemetry.addData("Error", "%2f", error);
        telemetry.addData("Tuning P", "%.4f (D-Pad U/D)", P);
        telemetry.addData("Tuning F", "%.4f (D-Pad L/R)", F);

    }
}


