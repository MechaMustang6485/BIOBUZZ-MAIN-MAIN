package org.firstinspires.ftc.teamcode.SubSystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@Configurable
public class SorterLogic {

    public static int TICKS_PER_SLOT = 73;
    public static int MAX_SLOTS = 3;
    public static int MAX_POSITION = 219;

    public static double MOTOR_POWER_LIMIT = 0.5;
    public static double MANUAL_SPEED_MULTIPLIER = 0.3;
    public static double DETECTION_THRESHOLD_CM = 2.5;
    final int MIN_THRESHOLD = 20;

    private final DcMotorEx revolver;
    private final DistanceSensor distanceSensor;
    private final ColorSensor sensorColor;

    private int targetPosition = 0;
    private int ballCount = 0;
    private boolean lastDetectionState = false;
    private boolean autoLoadingEnabled = true;
    private double manualPower = 0.0;

    // Enum for colors
    public enum DetectedColor {
        RED,
        YELLOW,
        BLUE,
        UNKNOWN
    }

    private DetectedColor currentDetectedColor = DetectedColor.UNKNOWN;

    public SorterLogic(HardwareMap hardwareMap) {
        revolver = hardwareMap.get(DcMotorEx.class, "revolver");
        distanceSensor = hardwareMap.get(DistanceSensor.class, "DS");
        sensorColor = hardwareMap.get(ColorSensor.class, "DS");

        revolver.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        revolver.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        revolver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void update() {
        handleAutoLoad();
        handleRevolverPID();
    }
    public void setTargetPosition(int ticks) {
        this.targetPosition = ticks;
    }


    private void handleAutoLoad() {
        double cm = distanceSensor.getDistance(DistanceUnit.CM);
        boolean isDetected = cm < DETECTION_THRESHOLD_CM;

        // When a new object passes the threshold, detect its color and index a slot
        if (autoLoadingEnabled && isDetected && !lastDetectionState && Math.abs(manualPower) < 0.05) {
            detectColor(); // Read and classify color upon detection

            if (ballCount < MAX_SLOTS) {
                ballCount++;
                goToSlot(ballCount);
            }
        }

        lastDetectionState = isDetected;
    }

    public void detectColor() {
        int red = sensorColor.red();
        int blue = sensorColor.blue();
        int green = sensorColor.green();

        // Safe check using else-if to prevent overlapping triggers
        if (red > MIN_THRESHOLD && green > MIN_THRESHOLD && red > (blue * 1.6) && green > (blue * 1.4)) {
            currentDetectedColor = DetectedColor.YELLOW;
        }  else if (red > MIN_THRESHOLD && red > (blue * 1.4) && red > (green * 1.4)) {
            currentDetectedColor = DetectedColor.RED;
        } else if (blue > MIN_THRESHOLD && blue > (red * 1.5) && blue > (green * 1.5)) {
            currentDetectedColor = DetectedColor.BLUE;
        }
         else {
            currentDetectedColor = DetectedColor.UNKNOWN;
        }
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

    public void goToSlot(int slot) {
        targetPosition = Range.clip(slot * TICKS_PER_SLOT, 0, MAX_POSITION);
        ballCount = slot;
    }

    public void resetRevolver() {
        revolver.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        revolver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        targetPosition = 0;
        ballCount = 0;
    }

    public void setAutoLoading(boolean enabled) {
        this.autoLoadingEnabled = enabled;
    }

    public void setManualPower(double power) {
        this.manualPower = power;
    }

    // --- Getters for Telemetry ---

    public int getTarget() { return targetPosition; }
    public int getBallCount() { return ballCount; }
    public int getEncoder() { return revolver.getCurrentPosition(); }
    public double getDistanceCm() { return distanceSensor.getDistance(DistanceUnit.CM); }
    public DetectedColor getCurrentDetectedColor() { return currentDetectedColor; }
    public int getRed() { return sensorColor.red(); }
    public void setBallCount(int count){ ballCount = count; }
    public int getBlue() { return sensorColor.blue(); }
    public int getGreen() { return sensorColor.green(); }
    public boolean isObjectDetected() { return distanceSensor.getDistance(DistanceUnit.CM) < DETECTION_THRESHOLD_CM; }
}