package org.firstinspires.ftc.teamcode.Testing;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.SubSystem.SorterLogic;
import org.firstinspires.ftc.teamcode.SubSystem.autoStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.imgproc.Imgproc;

import java.util.List;


@Disabled
//@Configurable
@TeleOp
public class TestOp extends OpMode {

    private CRServo turretServo;
    private DcMotorEx Encoder;
    private Follower follower;


    public static double ARM_UP = 0.455, ARM_DOWN = 0.0;
    private ElapsedTime RevolverTimer = new ElapsedTime();
    private boolean RevovlerMoving = false;
    private ElapsedTime armTimer = new ElapsedTime();
    private boolean armMovingAuto = false;
    boolean hi = false;
    private CRServo intake;
    private Servo fliker, flower;

    private Limelight3A limelight;

    SorterLogic Revolver;

    public Servo Flicker;

    public DcMotorEx Motortop;
    public DcMotorEx MotorBottom;

    public static double highVelocity = -2000;
  public static double curTargetVelocity = highVelocity;

   static double F = 22;

    static double P = 200;

    public static double lp = 0.03;

    public static double ld = 0.001;

    public static int MinPo = -3000000;
    public static int Maxpo = 3000000;
    public static boolean Limits = true;
    public static double MaxPower = 0.5;
    public static double MinPower = 0.05;
    public static double Tolerance = 0.5;

    private double lastError = 0;
    private ElapsedTime pidTimer = new ElapsedTime();
    private String status = "Initializing";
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
        follower = Constants.create(hardwareMap);

        Revolver = new SorterLogic(hardwareMap);
        intake = hardwareMap.crservo.get("intake");
        intake.setPower(0);

        fliker = hardwareMap.get(Servo.class, "flick");
        fliker.setDirection(Servo.Direction.FORWARD);
        fliker.setPosition(0);


        flower = hardwareMap.servo.get("flower");
        flower.setDirection(Servo.Direction.REVERSE);
        flower.setPosition(0);

        Encoder = hardwareMap.get(DcMotorEx.class, "Fl");
        Encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Encoder.setDirection(DcMotor.Direction.REVERSE);

        VisionPortal portal = new VisionPortal.Builder()
                .addProcessor(colorLocatorRed)
                .addProcessor(colorLocatorBlue)
                .setCameraResolution(new Size(320, 240))
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .build();

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(0);

        Motortop = hardwareMap.get(DcMotorEx.class,"shooterT");
        Motortop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Motortop.setDirection(DcMotorEx.Direction.REVERSE);

        MotorBottom = hardwareMap.get(DcMotorEx.class,"shooterB");
        MotorBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        MotorBottom.setDirection(DcMotorEx.Direction.REVERSE);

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

        turretServo = hardwareMap.get(CRServo.class, "Turret");
        turretServo.setDirection(CRServo.Direction.REVERSE);

        status = "Initialized";

        telemetry.addData("Status", "Initialized. Press Start to drive field-centric.");
        telemetry.update();



    }

    @Override
    public void start() {
        limelight.start();
        pidTimer.reset();
        follower.setPose(autoStorage.RedautonomousEndPose);
        follower.update();
    }

    @Override
    public void loop() {
        drive();
        runTurretLogic();
        Revolver.update();
        OpenCvstuff();
        UpdateShooter();
        if (gamepad1.xWasPressed()) {
            flower.setPosition(0.34);
        }

        if (gamepad1.bWasPressed()) {
            flower.setPosition(0);
        }


        if (gamepad1.aWasPressed()) {
            RevovlerMoving = true;
            RevolverTimer.reset();
        }

        if (RevovlerMoving) {
            double elapsed = RevolverTimer.seconds();


            if (elapsed < 2.0) {
                Revolver.setTargetPosition(70);
                if (elapsed < 0.5) Flicker.setPosition(ARM_UP);
                else Flicker.setPosition(ARM_DOWN);
            }

            else if (elapsed < 4.0) {
                Revolver.setTargetPosition(146);
                if (elapsed > 2.0 && elapsed < 3.0) Flicker.setPosition(ARM_UP);
                else Flicker.setPosition(ARM_DOWN);
            }

            else if (elapsed < 6.0) {
                Revolver.setTargetPosition(219);
                if (elapsed > 4.0 && elapsed < 5.0) Flicker.setPosition(ARM_UP);
                else Flicker.setPosition(ARM_DOWN);
            }

            else {
                RevovlerMoving = false;
                Flicker.setPosition(ARM_DOWN);
                Revolver.goToSlot(0);
            }
        }


        if (gamepad2.dpadUpWasPressed()) {
            armMovingAuto = true;
            armTimer.reset();
        }

        if (armMovingAuto) {
            if (armTimer.seconds() < 0.4) {
                Flicker.setPosition(ARM_UP);
            } else if (armTimer.seconds() < 0.8) {
                Flicker.setPosition(ARM_DOWN);
            } else {
                armMovingAuto = false;
            }
        }


        if (gamepad1.right_trigger >= 1) {
            Motortop.setVelocity(curTargetVelocity);
            MotorBottom.setVelocity(curTargetVelocity);
        }

        if (gamepad1.left_trigger >= 1) {
            Motortop.setVelocity(0);
            MotorBottom.setVelocity(0);
        }

        if (gamepad1.rightBumperWasPressed()) {
            intake.setPower(-1);
        }

        if (gamepad1.leftBumperWasPressed()) {
            intake.setPower(1);
        }

        if (gamepad1.dpadRightWasPressed()) {
            intake.setPower(0);
        }

        if (gamepad2.right_bumper){
            hi = false;
        }
        if (gamepad2.right_bumper){
            hi = true;
        }
        if (gamepad2.b){
            Revolver.goToSlot(219);
        }

     if (gamepad2.a){
         Revolver.setTargetPosition(70);
     }

        if (gamepad2.y){
            Revolver.setTargetPosition(146);
        }


        telemetry();
    }
    @Override
    public void stop() {
        limelight.stop();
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
    public void OpenCvstuff(){
        if (hi) {
            List<ColorBlobLocatorProcessor.Blob> blobsBlue = colorLocatorBlue.getBlobs();
            List<ColorBlobLocatorProcessor.Blob> blobsRed = colorLocatorRed.getBlobs();
                    ColorBlobLocatorProcessor.Util.filterByCriteria(
                            ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY,
                            0.6, 1, blobsBlue);

                ColorBlobLocatorProcessor.Util.filterByCriteria(
                        ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY,
                        0.6, 1, blobsRed);

                if (!blobsBlue.isEmpty() || !blobsRed.isEmpty()) {
                    intake.setPower(1);
                }
        }

    }

    public void UpdateShooter(){
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P,0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);
    }






    public void telemetry() {

        telemetry.addData("Turret Pos", Revolver.getBallCount());
        telemetry.addData("Turret Power", turretServo.getPower());


        telemetry.update();
    }

}
