package org.firstinspires.ftc.teamcode.Testing;



import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import java.util.List;

@Disabled
@TeleOp
public class OpenCv extends OpMode {

    private CRServo intake;


    public boolean hi = true;
    // if you need multiple color you should more then one proccessor
    ColorBlobLocatorProcessor colorLocatorBlue = new ColorBlobLocatorProcessor.Builder()
            .setTargetColorRange(ColorRange.BLUE) // use a predefined color match it much better
            .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
            .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
            .setBoxFitColor(0)
            .setDrawContours(true)
            .setDilateSize(15)
            .setErodeSize(15)
            .setBlurSize(5)
            .setErodeSize(15)
            .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
            .build();

    ColorBlobLocatorProcessor colorLocatorRed = new ColorBlobLocatorProcessor.Builder()
            .setTargetColorRange(ColorRange.RED)
            .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
            .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
            .setBoxFitColor(0)
            .setDrawContours(true)
            .setBlurSize(5)
            .build();
    @Override
    public void init() {

        VisionPortal portal = new VisionPortal.Builder()
                .addProcessor(colorLocatorRed)
                .addProcessor(colorLocatorBlue)
                .setCameraResolution(new Size(320, 240))
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .build();

        telemetry.setMsTransmissionInterval(100);   // Speed up telemetry updates for debugging.
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);

        intake = hardwareMap.get(CRServo.class, "i");


    }
    @Override
    public void loop() {
        telemetry.addData("preview on/off", "... Camera Stream\n");
        List<ColorBlobLocatorProcessor.Blob> blobsBlue = colorLocatorBlue.getBlobs();
        List<ColorBlobLocatorProcessor.Blob> blobsRed = colorLocatorRed.getBlobs();

        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                50, 20000, blobsRed);

        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                50, 20000, blobsBlue);

        if (hi){
            intake.setPower(-1);
        }

        if(!blobsBlue.isEmpty()){
            hi = false;
            intake.setPower(-1);
        }
        else {
            hi = true;
        }
        if(!blobsRed.isEmpty()){
            intake.setPower(1);
        }
        else {
            hi = true;
        }

        if(gamepad1.dpad_down){
            intake.setPower(-1);
        }
        telemetry.addLine("Ctr:(X,Y)  Area Dens Aspect Arc  Circ");

        // Display the size (area) and center location for each Blob.

        telemetry.addData("is see Blue", !blobsBlue.isEmpty());
        telemetry.addData("is see Red", !blobsRed.isEmpty());

        telemetry.update();
    }

}



