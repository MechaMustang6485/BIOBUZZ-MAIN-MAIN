package org.firstinspires.ftc.teamcode.BioBot.TeleOp;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.SubSystem.SorterLogic;
import org.firstinspires.ftc.teamcode.SubSystem.SorterLogic2;
import org.firstinspires.ftc.teamcode.SubSystem.RedTurret;
import org.firstinspires.ftc.teamcode.SubSystem.autoStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import java.util.List;

/**
 * Auto shooting  is no longer here! Being not consent. Can't get it fully working, so
 * please try later.
 */


@Configurable
@TeleOp
public class RedTeleOp extends OpMode {



    private Follower follower;

    double curTargetVelocity = highVelocity;

    private CRServo intake;
    private Servo fliker, flower;

    RedTurret turret;

    SorterLogic2 Revolver;

    public Servo Flicker;

    public DcMotorEx Motortop;
    public DcMotorEx MotorBottom;

    public static double highVelocity = 1200;

    static double F = 6.9;

    static double P = 100;

    public static double lp = 0.03;

    public static double ld = 0.001;

    public static int MinPo = -3000000;
    public static int Maxpo = 3000000;
    public static boolean Limits = true;
    public static double MaxPower = 0.5;
    public static double MinPower = 0.05;
    public static double Tolerance = 0.5;

    private ElapsedTime armTimer = new ElapsedTime();

    private ElapsedTime RevolverTimer = new ElapsedTime();



    private boolean RevovlerMoving = false;
    private boolean armMovingAuto = false;
    private double lastError = 0;
    private ElapsedTime pidTimer = new ElapsedTime();
    private String status = "Initializing";
    ColorBlobLocatorProcessor colorLocatorBlue = new ColorBlobLocatorProcessor.Builder()
            .setTargetColorRange(ColorRange.BLUE)
            .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
            // Narrowed ROI: restricts search area closer to the center/bottom where close objects sit
            .setRoi(ImageRegion.asUnityCenterCoordinates(-0.4, 0.4, 0.4, -0.4))
            .setBoxFitColor(0)
            .setDrawContours(true)
            .setDilateSize(15)
            .setErodeSize(15)
            .setBlurSize(5)
            .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
            .build();

    ColorBlobLocatorProcessor colorLocatorRed = new ColorBlobLocatorProcessor.Builder()
            .setTargetColorRange(ColorRange.RED)
            .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
            .setRoi(ImageRegion.asUnityCenterCoordinates(-0.4, 0.4, 0.4, -0.4))
            .setBoxFitColor(0)
            .setDrawContours(true)
            .setBlurSize(5)
            .build();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        Revolver = new SorterLogic2(hardwareMap);
        turret = new RedTurret(hardwareMap);

        intake = hardwareMap.crservo.get("intake");
        intake.setPower(0);

        fliker = hardwareMap.get(Servo.class, "flick");
        fliker.setDirection(Servo.Direction.FORWARD);
        fliker.setPosition(0);


        flower = hardwareMap.servo.get("flower");
        flower.setDirection(Servo.Direction.REVERSE);
        flower.setPosition(0);
/*
        Encoder = hardwareMap.get(DcMotorEx.class, "Fl");
        Encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Encoder.setDirection(DcMotor.Direction.REVERSE);

//        VisionPortal portal = new VisionPortal.Builder()
//                .addProcessor(colorLocatorRed)
//                .addProcessor(colorLocatorBlue)
//                .setCameraResolution(new Size(320, 240))
//                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
//                .build();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);

 */

        VisionPortal portal = new VisionPortal.Builder()
                .addProcessor(colorLocatorRed)
                .addProcessor(colorLocatorBlue)
                .setCameraResolution(new Size(320, 240))
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .build();

        Motortop = hardwareMap.get(DcMotorEx.class,"shooterT");
        Motortop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Motortop.setDirection(DcMotorEx.Direction.FORWARD);

        MotorBottom = hardwareMap.get(DcMotorEx.class,"shooterB");
        MotorBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        MotorBottom.setDirection(DcMotorEx.Direction.FORWARD);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        telemetry.addLine("init complete");

        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P, 0, 0, F);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);
        telemetry.addLine("init complete");

        Flicker = hardwareMap.get(Servo.class, "flick");
        Flicker.setDirection(Servo.Direction.FORWARD);
        Flicker.setPosition(0);

        telemetry.setMsTransmissionInterval(100);   // Speed up telemetry updates for debugging.
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);

        // turretServo = hardwareMap.get(CRServo.class, "Turret");
        // turretServo.setDirection(CRServo.Direction.REVERSE);

        status = "Initialized";

        telemetry.addData("Status", "Initialized. Press Start to drive field-centric.");
        telemetry.update();



    }

    @Override
    public void start() {
        // limelight.start();
        pidTimer.reset();
        follower.setPose(autoStorage.RedautonomousEndPose);
        follower.update();
    }

    @Override
    public void loop() {
        drive();
        //   runTurretLogic();
        turret.updateTracking();
        Revolver.update();
        OpenCv();


        if (gamepad1.yWasPressed()) {
            RevovlerMoving = true;
            RevolverTimer.reset();
        }

        if (RevovlerMoving) {
            double elapsed = RevolverTimer.seconds();
            if (elapsed < 2.75) {
                Revolver.setTargetPosition(219);
                if (elapsed > 1.25 && elapsed < 1.5) fliker.setPosition(0.5);
                else fliker.setPosition(0);
            } else if (elapsed < 5) {
                Revolver.setTargetPosition(148);
                if (elapsed > 4 && elapsed < 4.25) fliker.setPosition(0.5);
                else fliker.setPosition(0);
            } else if (elapsed < 7) {
                Revolver.setTargetPosition(70);
                if (elapsed > 6 && elapsed < 6.25) fliker.setPosition(0.5);
                else fliker.setPosition(0);
            } else if (elapsed < 9) {
                Revolver.setTargetPosition(0);
                if (elapsed > 8 && elapsed < 8.25) fliker.setPosition(0.5);
                else fliker.setPosition(0);
            }
            else {
                RevovlerMoving = false;
                fliker.setPosition(0);
                Revolver.goToSlot(0);
                intake.setPower(-1);
                Motortop.setVelocity(900);
                MotorBottom.setVelocity(900);
            }
        }

        if (gamepad1.xWasPressed()) {
            flower.setPosition(0.25);
        }

        if (gamepad1.bWasPressed()) {
            flower.setPosition(0);
        }
//


        if (gamepad1.dpad_up) {
            armMovingAuto = true;
            armTimer.reset();
        }

        if (armMovingAuto) {
            if (armTimer.seconds() < 0.2) {
                fliker.setPosition(0.5);
            } else if (armTimer.seconds() < 0.3) {
                fliker.setPosition(0.0);
            } else {
                armMovingAuto = false;
            }
        }


        if (gamepad1.right_trigger >= 1) {
            Motortop.setVelocity(curTargetVelocity);
            MotorBottom.setVelocity(curTargetVelocity);
            intake.setPower(0);
        }

        if (gamepad1.left_trigger >= 1) {
            Motortop.setVelocity(0);
            MotorBottom.setVelocity(0);
            intake.setPower(-1);
            Revolver.goToSlot(0);
        }



        if (gamepad1.leftBumperWasPressed()) {
            intake.setPower(1);
        }

        if (gamepad1.dpadRightWasPressed()) {
            intake.setPower(0);
        }

        if (gamepad1.aWasPressed()) {
            if (Revolver.getTarget() == 0) {
                Revolver.setTargetPosition(76);
            } else if (Revolver.getTarget() == 76) {
                Revolver.setTargetPosition(148);
            } else if (Revolver.getTarget() == 148) {
                Revolver.setTargetPosition(220);
            }  else  {
                Revolver.setTargetPosition(0);
            }
        }

        //---------------------------------------------------------------------//


        if (gamepad2.right_bumper) {
            Motortop.setVelocity(curTargetVelocity);
            MotorBottom.setVelocity(curTargetVelocity);
            intake.setPower(0);
        }

        if (gamepad2.left_bumper) {
            Motortop.setVelocity(0);
            MotorBottom.setVelocity(0);
            intake.setPower(-1);
        }

        if (gamepad2.b) {
            Motortop.setVelocity(0);
            MotorBottom.setVelocity(0);
            intake.setPower(0);
        }

        if (gamepad2.left_trigger >= 1) {
            intake.setPower(-1);
        }
        if (gamepad2.right_trigger >= 1) {
            intake.setPower(1);
        }

        if (gamepad2.dpad_left){
            Revolver.setManualPower(1);
        }

        if (gamepad2.dpad_right){
            Revolver.setManualPower(-1);
        }

        if(gamepad2.dpadRightWasReleased()){
            Revolver.setManualPower(0);
        }

        if(gamepad2.dpadLeftWasPressed()){
            Revolver.setManualPower(0);
        }

        if (gamepad2.dpad_up){
            turret.setPower(1);
            turret.TurretMode(true);
        }

        if (gamepad2.dpad_down){
            turret.setPower(-1);
            turret.TurretMode(true);
        }

        if(gamepad2.dpadUpWasReleased()){
            turret.setPower(0);
            turret.TurretMode(false);
        }

        if(gamepad2.dpadDownWasReleased()){
            turret.setPower(0);
            turret.TurretMode(false);
        }

        if (gamepad2.x){
            Revolver.setAutoLoading(true);
            Revolver.setBallCount(0);
        }



        //----------------------------------------------------------------------------------//

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P,0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);

        double curVelocity = Motortop.getVelocity();
        double error = curTargetVelocity - curVelocity;

        telemetry.addData("Current Velocity", "%.2f", curVelocity);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addData("Distance", Revolver.getDistanceCm());
        telemetry.addData("Object", Revolver.isObjectDetected());

        telemetry.update();

    }

    @Override
    public void stop() {
        //   limelight.stop();
    }

    public void drive() {
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);

        if (gamepad1.back) {
            Pose currentPose = follower.pose();
            Pose resetHeadingPose = new Pose(currentPose.x(), currentPose.y(), Math.toRadians(0));
            follower.setPose(resetHeadingPose);
        }

        follower.update();

    }
    public void OpenCv(){
        List<ColorBlobLocatorProcessor.Blob> blobsBlue = colorLocatorBlue.getBlobs();
        List<ColorBlobLocatorProcessor.Blob> blobsRed = colorLocatorRed.getBlobs();

        // Increased minimum area from 50 to 400 to filter out small, distant objects
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                400, 20000, blobsRed);

        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                400, 20000, blobsBlue);

        boolean seeBlue = !blobsBlue.isEmpty();
        boolean seeRed = !blobsRed.isEmpty();

        boolean secondControl = false;

        if (gamepad2.a){
            secondControl = true;
            intake.setPower(-1);
        }
        if (gamepad2.a && gamepad2.left_trigger >= 1){
            secondControl = false;
        }


        if (gamepad1.rightBumperWasPressed()) {
            intake.setPower(-1);
            Revolver.goToSlot(0);
        }
        else if (seeBlue && !secondControl) {
            intake.setPower(1);
        }
        else if (seeRed && !secondControl) {
            intake.setPower(1);
        }
    }

/*
    private void runTurretLogic() {
        Pose currentPose = follower.pose();
        limelight.updateRobotOrientation(currentPose.heading());
        LLResult llResult = limelight.getLatestResult();


        if (llResult != null) {
            double TX = llResult.getTx();
            double power = -calculatePID(TX);

            // Safety Limits
            int currentPos = Encoder.getCurrentPosition();//the encoder make thing more accuret
            if (Limits) {
                if (currentPos >= Maxpo && power > 0){
                    power = 0;
                }

                else if (currentPos <= MinPo && power < 0){
                    power = 0;
                };
            }

            turretServo.setPower(power);

        } else {
            turretServo.setPower(0);
            status = "Searching";
        }
    }

    private double calculatePID(double error) {
        double deltaTime = pidTimer.seconds();
        if (deltaTime == 0) deltaTime = 0.02;
        pidTimer.reset();

        if (Math.abs(error) < Tolerance) {
            lastError = 0;
            return 0;
        }

        double P = lp * error;
        double D = ld * (error - lastError) / deltaTime;
        lastError = error;

        double output = P + D;

        // these are pid constrant
        if (Math.abs(output) < MinPower) {
            output = Math.signum(output) * MinPower;
        }
        return Math.max(-MaxPower, Math.min(MaxPower, output));
    }






 */
}
