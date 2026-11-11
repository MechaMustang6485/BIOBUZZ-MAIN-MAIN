package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.pedropathing.math.Pose;

public class TurretLogic {

    private CRServo turretServo;

    double kP = 0.02;
    double kD = 0.002;

    public static double HiveX = 58.0;
    public static double HiveY = 50.4;

    private double lastError = 0;
    private double angleTolerance = 0.5; // in degrees
    private final double MAX_POWER = 0.5;
    private double power = 0;

    private final ElapsedTime timer = new ElapsedTime();

    public void init(HardwareMap hwMap) {
        turretServo = hwMap.get(CRServo.class, "Turret");
        turretServo.setDirection(CRServo.Direction.REVERSE);
    }

    public void setkP(double newkP) {
        kP = newkP;
    }

    public double getkP() {
        return kP;
    }

    public void setkD(double newkD) {
        kD = newkD;
    }

    public double getkD() {
        return kD;
    }

    public void resetTimer() {
        timer.reset();
    }

    public void update(Pose currentPose, double currentTurretAngleDeg) {
        double deltaTime = timer.seconds();
        timer.reset();

        if (currentPose == null) {
            turretServo.setPower(0);
            lastError = 0;
            return;
        }

        // 1. Calculate field-relative target angle from odometry coordinates
        double dx = HiveX - currentPose.x();
        double dy = HiveY - currentPose.y();
        double targetFieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        double robotHeadingDeg = Math.toDegrees(currentPose.heading());

        // 2. Compute desired turret angle relative to the robot chassis
        double desiredTurretAngle = targetFieldAngleDeg - robotHeadingDeg;

        // 3. Compute closed-loop error (Desired - Actual turret encoder position)
        double error = wrapDeg(desiredTurretAngle - currentTurretAngleDeg);

        // 4. PD Controller calculations
        double pTerm = error * kP;
        double dTerm = 0;
        if (deltaTime > 0) {
            dTerm = ((error - lastError) / deltaTime) * kD;
        }

        if (Math.abs(error) < angleTolerance) {
            power = 0;
        } else {
            power = Range.clip(pTerm + dTerm, -MAX_POWER, MAX_POWER);
        }

        turretServo.setPower(power);
        lastError = error;
    }

    private double wrapDeg(double a) {
        while (a > 180) a -= 360;
        while (a < -180) a += 360;
        return a;
    }
}