package org.firstinspires.ftc.teamcode.Testing;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;


@TeleOp
public class DisSensor extends OpMode {


    private DistanceSensor SensorDistance;
    private ColorSensor SensorColor;

    private enum colorCS {
        RED,
        YELLOW,
        BLUE,
        GREEN,
        PINK,
        GREY,
        UNKNOWN
    }

    public void init() {
        SensorDistance = hardwareMap.get(DistanceSensor.class, "DS");
        SensorColor = hardwareMap.get(ColorSensor.class, "DS");
    }

    final int MIN_THRESHOLD = 20;
    final int MAX_THRESHOLD = 150;

    public void loop() {
        double cm = SensorDistance.getDistance(DistanceUnit.CM);
        double in = SensorDistance.getDistance(DistanceUnit.INCH);
        float red = SensorColor.red();
        float blue = SensorColor.blue();
        float green = SensorColor.green();
        float pink = SensorColor.red();
        colorCS detectedColor = colorCS.UNKNOWN;
        if (cm <= 10.0) {
            if (red > MIN_THRESHOLD && red > (blue * 1.3) && red > (green*1.3) ){
                detectedColor = colorCS.RED;
            }
            if (red > MIN_THRESHOLD && green > MIN_THRESHOLD && red > (blue * 1.5) && green > (blue * 1.5) && green > red){
                detectedColor = colorCS.YELLOW;
            }
            if (blue > MIN_THRESHOLD && blue > (red * 1.5) && blue > (green * 1.5)) {
                detectedColor = colorCS.BLUE;
            }
            if (red > MIN_THRESHOLD && red > (green * 1.5) && blue > (green * 1.5) && blue > (red * 1.4)) {
                detectedColor = colorCS.PINK;
            }

            //if (red > MIN_THRESHOLD && red > MAX_THRESHOLD) {
            // detectedColor = colorCS.GREY;
            //}
            telemetry.addData("Distance(cm)", cm);
            telemetry.addData("Distance (in)", in);
            telemetry.addData("Red value", red);
            telemetry.addData("Blue value", blue);
            telemetry.addData("Green value", green);
            telemetry.addData("Detected Color", detectedColor);
            telemetry.update();
        }

    }
}