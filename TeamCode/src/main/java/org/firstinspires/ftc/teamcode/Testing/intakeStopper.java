package org.firstinspires.ftc.teamcode.Testing;
import android.annotation.SuppressLint;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;


@TeleOp
//@Configurable
public class intakeStopper extends OpMode {


    private DistanceSensor SensorDistance;
    private ColorSensor SensorColor;
    private int ballCount = 0;
    private boolean detected = false;

    public static double detectCM = 2.5;


    public void init() {//
        SensorDistance = hardwareMap.get(DistanceSensor.class, "DS");
        SensorColor = hardwareMap.get(ColorSensor.class, "DS");
    }




    public void loop() {
        double cm = SensorDistance.getDistance(DistanceUnit.CM);
        double in = SensorDistance.getDistance(DistanceUnit.INCH);
        boolean isDetected = cm < detectCM;


        if (isDetected && !detected){
            ballCount++;
        }

        detected = isDetected;

            telemetry.addData("Distance(cm)", cm);
        telemetry.addData("Count", ballCount);

            telemetry.update();
        }

    }
