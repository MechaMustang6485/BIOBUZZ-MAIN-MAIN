package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.pedropathing.math.Pose;


import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class TurretLogic {
    private DcMotorEx turretMotor;

    // Field coordinates of your target (in inches on the Pedro grid)
    public static double TARGET_X = 72.0;
    public static double TARGET_Y = 144.0;

    // Adjust this to match your gear ratio and motor counts per degree
    private static final double TICKS_PER_DEGREE = 50.0;
    private double pGain = 0.015;

    public TurretLogic(HardwareMap hardwareMap) {
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret"); // Hardware map name for your turret motor

        // Setup encoder configuration
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Calculates the relative angle from the robot's current Pedro pose to the target
     * and drives the turret motor using encoder position feedback.
     */
    public void updateTracking(Pose robotPose) {
        // 1. Calculate distance offsets from robot to target
        double xOffset = TARGET_X - robotPose.x();
        double yOffset = TARGET_Y - robotPose.y();

        // 2. Calculate absolute field angle to target
        double fieldAngleToTarget = Math.atan2(yOffset, xOffset);

        // 3. Convert field-centric angle to robot-relative angle by subtracting heading
        double robotHeading = robotPose.heading();
        double relativeAngleRad = fieldAngleToTarget - robotHeading;

        // Normalize between -PI and PI (-180 to 180 degrees)
        while (relativeAngleRad > Math.PI) relativeAngleRad -= 2 * Math.PI;
        while (relativeAngleRad < -Math.PI) relativeAngleRad += 2 * Math.PI;

        // 4. Convert to target encoder ticks
        double targetDegrees = Math.toDegrees(relativeAngleRad);
        int targetTicks = (int) (targetDegrees * TICKS_PER_DEGREE);

        // 5. Proportional loop control using encoder position
        int currentTicks = turretMotor.getCurrentPosition();
        double error = targetTicks - currentTicks;
        double power = error * pGain;

        // Clamp power for safety limits
        power = Math.max(-0.6, Math.min(0.6, power));
        turretMotor.setPower(power);
    }

    public void setPower(double power) {
        turretMotor.setPower(power);
    }

    public int getCurrentPosition() {
        return turretMotor.getCurrentPosition();
    }
}