package org.firstinspires.ftc.teamcode.Tuner;





//import com.acmerobotics.dashboard.config.Config;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.seattlesolvers.solverslib.controller.PIDController;
import com.seattlesolvers.solverslib.controller.PIDFController;
//@Config
@Disabled
@TeleOp
//@Configurable

public class Revolver extends OpMode {

    private PIDFController controller;
    public static double p = 0.0, i = 0., d = 0.000;
    public static double f = 0.000;
    public static int target = 0;
    private final double ticks_in_degree = 700 / 180.0;

    private DcMotorEx Lock;

    // Button state tracking variables for edge detection
    private boolean lastDpadUp = false, lastDpadDown = false;
    private boolean lastY = false, lastA = false;
    private boolean lastX = false, lastB = false;
    private boolean lastRB = false, lastLB = false;

    @Override
    public void init() {
        controller = new PIDController(p, i, d);
        Lock = hardwareMap.get(DcMotorEx.class, "revolver");
        Lock.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Lock.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        Lock.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {
        // --- MANUAL TUNING CONTROLS ---

        // Target Position (D-Pad Up/Down): ±10 ticks
        if (gamepad1.dpad_up && !lastDpadUp) target += 10;
        if (gamepad1.dpad_down && !lastDpadDown) target -= 10;

        // P Coefficient (Y / A): ±0.01
        if (gamepad1.y && !lastY) p += 0.01;
        if (gamepad1.a && !lastA) p = Math.max(0, p - 0.01);

        // D Coefficient (X / B): ±0.0001
        if (gamepad1.x && !lastX) d += 0.0001;
        if (gamepad1.b && !lastB) d = Math.max(0, d - 0.0001);

        // F Coefficient (Right/Left Bumpers): ±0.0001
        if (gamepad1.right_bumper && !lastRB) f += 0.0001;
        if (gamepad1.left_bumper && !lastLB) f = Math.max(0, f - 0.0001);

        // Save current button states for next loop iteration
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastX = gamepad1.x;
        lastB = gamepad1.b;
        lastRB = gamepad1.right_bumper;
        lastLB = gamepad1.left_bumper;

        // --- PIDF COMPUTATION ---
        controller.setPIDF(p, i, d, f);
        int revpose = Lock.getCurrentPosition();
        double pid = controller.calculate(revpose, target);
        double ff = Math.cos(Math.toRadians(target / ticks_in_degree)) * f;

        controller.setTolerance(0.5);
        controller.atSetPoint();
        double power = pid + ff;

        Lock.setPower(power);

        // --- TELEMETRY --- //
        telemetry.addData("Target", target);
        telemetry.addData("Current Position", revpose);
        telemetry.addData("P", p);
        telemetry.addData("D", d);
        telemetry.addData("F", f);
        telemetry.addData("Power", power);
        telemetry.update();
    }
}