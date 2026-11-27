package org.firstinspires.ftc.teamcode.SubSystem;


import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * this is for Distance sensor
 */
//@Configurable
public class SorterLogic2 {

    public static int TICKS_PER_SLOT = 73;
    public static int MAX_SLOTS = 3;
    public static int MAX_POSITION = 219;

    public static double MOTOR_POWER_LIMIT = 0.5;

    // Multiplier to make manual movement slow and controlled
    public static double MANUAL_SPEED_MULTIPLIER = 0.3;

    public static double DETECTION_THRESHOLD_CM = 2.5;

    private final DcMotorEx revolver;
    private final DistanceSensor distanceSensor;
    private ColorSensor SensorColor;

    private int targetPosition = 0;
    private int ballCount = 0;
    private boolean lastDetectionState = false;
    private boolean autoLoadingEnabled = true;

    private double manualPower = 0.0;

    public SorterLogic2(HardwareMap hardwareMap) {
        revolver = hardwareMap.get(DcMotorEx.class, "revolver");
        distanceSensor = hardwareMap.get(DistanceSensor.class, "DS");
        SensorColor = hardwareMap.get(ColorSensor.class, "DS");

        revolver.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        revolver.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        revolver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Call this every loop in your Teleop OpMode.
     */
    public void update() {
        handleAutoLoad();
        handleRevolverPID();
    }

    public void setTargetPosition(int ticks) {
        this.targetPosition = ticks;
    }

    public void setManualPower(double power) {
        this.manualPower = power;
    }

    private void handleAutoLoad() {
        // Immediately check if an object is closer than the threshold distance
        boolean isDetected = distanceSensor.getDistance(DistanceUnit.CM) < DETECTION_THRESHOLD_CM;

        // Prevent auto-load from triggering if we are manually moving the revolver
        if (autoLoadingEnabled && isDetected && !lastDetectionState && Math.abs(manualPower) < 0.05) {
            if (ballCount < MAX_SLOTS) {
                ballCount++;
                goToSlot(ballCount);
            }
        }

        lastDetectionState = isDetected;
    }

    private void handleRevolverPID() {
        if (Math.abs(manualPower) > 0.05) {
            revolver.setPower(manualPower * MANUAL_SPEED_MULTIPLIER);
            targetPosition = revolver.getCurrentPosition();
            ballCount = Math.round((float)targetPosition / TICKS_PER_SLOT);
        } else {
            double power = SorterPID.returnRevPID(targetPosition, revolver.getCurrentPosition());
            power = Range.clip(power, -MOTOR_POWER_LIMIT, MOTOR_POWER_LIMIT);
            revolver.setPower(power);
        }
    }

    /**
     * Set target based on slot index (0, 1, 2, or 3)
     */
    public void goToSlot(int slot) {
        targetPosition = Range.clip(slot * TICKS_PER_SLOT, 0, MAX_POSITION);
        ballCount = slot;
    }

    /**
     * Resets encoder and target back to zero
     */
    public void resetRevolver() {
        revolver.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        revolver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        targetPosition = 0;
        ballCount = 0;
    }

    public void overide() {
        revolver.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        revolver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setAutoLoading(boolean enabled) {
        this.autoLoadingEnabled = enabled;
    }

    public void setRawTarget(int ticks) {
        this.targetPosition = ticks;
        this.ballCount = Math.round((float)ticks / TICKS_PER_SLOT);
    }

    // --- Getters for Telemetry ---
    public int getBallCount() { return ballCount; }
    public void setBallCount(int count){ ballCount = count; }
    public int getEncoder() { return revolver.getCurrentPosition(); }
    public int getTarget() { return targetPosition; }
    public double getDistanceCm() { return distanceSensor.getDistance(DistanceUnit.CM); }
    public boolean isObjectDetected() { return distanceSensor.getDistance(DistanceUnit.CM) < DETECTION_THRESHOLD_CM; }
}