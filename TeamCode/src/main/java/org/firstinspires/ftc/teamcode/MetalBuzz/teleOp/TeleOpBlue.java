package org.firstinspires.ftc.teamcode.MetalBuzz.teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;
import org.firstinspires.ftc.teamcode.SubSystem.BlueTurret;
import org.firstinspires.ftc.teamcode.SubSystem.RedTurret;
import org.firstinspires.ftc.teamcode.SubSystem.autoStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp
public class TeleOpBlue extends OpMode {

    private Follower follower;

    public static double highVelocity = 1090;
    static double curTargetVelocity = highVelocity;

    private CRServo intake;
    private Servo flower;
    private Servo stopper;
    private PanelsTelemetry panelsTelemetry;

    BlueTurret turret;

    static double timer = 0.5;
    private boolean FlickMovingAuto = false;
    private GoBildaPrismDriver prism;

    private enum STATES {
        FULL,
        EMPTY,
        FLOWER,
        INIT,
        END_GAME,
        PARK_TIME,
    }

    private STATES currentState = STATES.INIT;
    private STATES lastState = null;

    private Color BRIGHTASSHITORANGE = new Color(255, 120, 0);
    private Color BRIGHTPURPLE = new Color(255, 0, 255);

    private DcMotor transfer;
    public DcMotorEx Motortop;
    public DcMotorEx MotorBottom;

    public Servo Flicker;
    private DistanceSensor SensorDistance;
    private DistanceSensor SensorDistance2;
    private ColorSensor SensorColor;
    private int ballCount = 0;
    private boolean detected = false;

    public static double detectCM = 3.2;

    public static double detectCM2 = 2.6;

    static double F = 16;
    static double P = 200;

    public static double lp = 0.5;
    public static double ld = 0;



    private ElapsedTime pidTimer = new ElapsedTime();
    private ElapsedTime matchTimer = new ElapsedTime();
    private ElapsedTime flickTimer = new ElapsedTime();
    private String status = "Initializing";

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        turret = new BlueTurret(hardwareMap);

        prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");
        prism.setStripLength(900);

        intake = hardwareMap.crservo.get("intake");
        intake.setPower(0);

        SensorDistance = hardwareMap.get(DistanceSensor.class, "DS");

        SensorDistance2 = hardwareMap.get(DistanceSensor.class, "DS2");



        stopper = hardwareMap.get(Servo.class, "stopper");
        stopper.setDirection(Servo.Direction.FORWARD);
        stopper.setPosition(0);

        Flicker = hardwareMap.get(Servo.class, "flicker");
        Flicker.setDirection(Servo.Direction.FORWARD);
        Flicker.setPosition(0);

        flower = hardwareMap.servo.get("flower");
        flower.setDirection(Servo.Direction.REVERSE);
        flower.setPosition(0);

        transfer = hardwareMap.get(DcMotorEx.class, "revolver");
        transfer.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        Motortop = hardwareMap.get(DcMotorEx.class,"shooterT");
        Motortop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Motortop.setDirection(DcMotorEx.Direction.FORWARD);

        MotorBottom = hardwareMap.get(DcMotorEx.class,"shooterB");
        MotorBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        MotorBottom.setDirection(DcMotorEx.Direction.FORWARD);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        currentState = STATES.INIT;
        updatePrismHardware();

        telemetry.setMsTransmissionInterval(100);
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.MONOSPACE);

        status = "Initialized";
        telemetry.addData("Status", "Initialized. Press Start.");
        telemetry.update();
    }

    @Override
    public void start() {
        pidTimer.reset();
        matchTimer.reset();
        follower.setPose(autoStorage.RedautonomousEndPose);
        follower.update();
        currentState = STATES.EMPTY;
    }

    @Override
    public void loop() {
        com.bylazar.telemetry.TelemetryManager panelsMgr = PanelsTelemetry.INSTANCE.getTelemetry();
        intaker();
        drive();
        turret.updateTracking();
        updatePrismStates();
        updatePrismHardware();
        double cm2 = SensorDistance2.getDistance(DistanceUnit.CM);

        if (gamepad1.xWasPressed()) {
            flower.setPosition(0.25);
        }

        if (gamepad1.bWasPressed()) {
            flower.setPosition(0);
        }

        if (gamepad1.aWasPressed()) {
            transfer.setPower(1);
        }

        if (gamepad1.yWasPressed()) {
            double elapsed = flickTimer.seconds();
            transfer.setPower(1);
            intake.setPower(-1);
            if (elapsed > timer && cm2 <= detectCM2 ){
                Flicker.setPosition(0.55);
            }
            if (cm2 <= 3){
                Flicker.setPosition(0);
            }
        }

        if (gamepad1.dpadLeftWasPressed()) {
            transfer.setPower(-1);
        }

        if (gamepad1.left_trigger >= 1) {
            Motortop.setVelocity(0);
            MotorBottom.setVelocity(0);
        }

        if (gamepad1.rightBumperWasPressed()) {
            transfer.setPower(1);
            intake.setPower(-1);
        }

        if (gamepad1.leftBumperWasPressed()) {
            intake.setPower(1);
        }

        if (gamepad1.dpadRightWasPressed()) {
            intake.setPower(0);
            transfer.setPower(0);
        }

        if (gamepad1.dpad_up) {
            FlickMovingAuto = true;
            flickTimer.reset();
        }

        if (FlickMovingAuto) {
            if (flickTimer.seconds() < 0.2) {
                Flicker.setPosition(0.5);
            } else if (flickTimer.seconds() < 0.3) {
                Flicker.setPosition(0.0);
            } else {
                FlickMovingAuto = false;
            }
        }

        if (gamepad1.right_stick_button) {
            Motortop.setVelocity(0);
            MotorBottom.setVelocity(0);
            intake.setPower(0);
            transfer.setPower(0);
            flower.setPosition(0);
        }

        //-----------------------------------------------------------------//

        if (gamepad2.b) {
            Motortop.setVelocity(0);
            MotorBottom.setVelocity(0);
            intake.setPower(0);
        }

        if (gamepad2.right_trigger >= 1) {
            intake.setPower(1);
        }

        if (gamepad2.dpad_left){
            turret.setPower(-1);
            turret.TurretMode(true);
        }

        if (gamepad2.dpad_right){
            turret.setPower(1);
            turret.TurretMode(true);
        }

        if(gamepad2.dpadRightWasReleased()){
            turret.setPower(0);
            turret.TurretMode(false);
        }

        if(gamepad2.dpadLeftWasReleased()){
            turret.setPower(0);
            turret.TurretMode(false);
        }
        if(gamepad2.dpadUpWasReleased()){
            turret.setPower(0);
            turret.TurretMode(false);
        }

        if(gamepad2.dpadDownWasReleased()){
            turret.setPower(0);
            turret.TurretMode(false);
        }

        if (gamepad2.rightBumperWasPressed()) {
            stopper.setPosition(lp);
        }

        if (gamepad2.leftBumperWasPressed()) {
            stopper.setPosition(ld);
        }

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P,0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);

        double curVelocity = Motortop.getVelocity();
        double error = curTargetVelocity - curVelocity;

        telemetry.addData("Current Velocity", "%.2f", curVelocity);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addData("position", stopper.getPosition());
        double cm = SensorDistance.getDistance(DistanceUnit.CM);
        boolean isDetected = cm < detectCM;

        if (isDetected && !detected){
            ballCount++;
        }

        detected = isDetected;

        telemetry.addData("Distance(cm)", cm2);
        telemetry.addData("Count", ballCount);
        telemetry.addData("Position", turret.getPos());
        telemetry.update();

        panelsMgr.addData("Current Velocity", curVelocity);
        panelsMgr.addData("Error", error);
        panelsMgr.addData("Distance (cm)", cm);
        panelsMgr.addData("Count", ballCount);
        panelsMgr.update(telemetry);
    }

    @Override
    public void stop() {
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

    public void intaker(){
        double cm = SensorDistance.getDistance(DistanceUnit.CM);
        boolean isDetected = cm < detectCM;

        if (isDetected && !detected){
            ballCount++;
        }

        detected = isDetected;

        if (ballCount == 4){
            intake.setPower(0);
            transfer.setPower(0);
        }

        if (gamepad2.x) {
            ballCount = 4;
        }

        if (gamepad2.y) {
            ballCount = 0;
        }

        if (gamepad1.right_trigger >= 1) {
            ballCount = 0;
            Motortop.setVelocity(curTargetVelocity);
            MotorBottom.setVelocity(curTargetVelocity);
        }

        if (gamepad2.left_trigger >= 1) {
            ballCount = 0;
            intake.setPower(-1);
        }
    }

    private void updatePrismStates() {
        double matchSeconds = matchTimer.seconds();

        if (matchSeconds >= 115) {
            currentState = STATES.PARK_TIME;
        } else if (matchSeconds >= 60) {
            currentState = STATES.FLOWER;
        } else {
            if (ballCount >= 4) {
                currentState = STATES.FULL;
            } else if (Motortop.getVelocity() == 0 && MotorBottom.getVelocity() == 0) {
                currentState = STATES.EMPTY;
            }
        }
    }

    private void updatePrismHardware() {
        if (currentState != lastState) {
            prism.clearAllAnimations();

            switch (currentState) {
                case FULL:
                    PrismAnimations.Solid yellow = new PrismAnimations.Solid(Color.YELLOW);
                    yellow.setBrightness(100);
                    prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, yellow);
                    break;
                case EMPTY:
                    PrismAnimations.Solid purple = new PrismAnimations.Solid(BRIGHTPURPLE);
                    purple.setBrightness(100);
                    prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, purple);
                    break;
                case FLOWER:
                    PrismAnimations.Solid green = new PrismAnimations.Solid(Color.GREEN);
                    green.setBrightness(100);
                    prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, green);
                    break;
                case INIT:
                    PrismAnimations.Solid red = new PrismAnimations.Solid(Color.RED);
                    red.setBrightness(100);
                    prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, red);
                    break;
                case END_GAME:
                    PrismAnimations.Sparkle endSparkle = new PrismAnimations.Sparkle(Color.BLUE, Color.WHITE);
                    endSparkle.setBrightness(100);
                    prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, endSparkle);
                    break;
                case PARK_TIME:
                    PrismAnimations.Solid orange = new PrismAnimations.Solid(BRIGHTASSHITORANGE);
                    orange.setBrightness(100);
                    prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, orange);
                    break;
            }

            lastState = currentState;
        }
    }
}