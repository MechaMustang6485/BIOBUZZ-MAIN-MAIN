package org.firstinspires.ftc.teamcode.MetalBuzz.auto;




import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.util.TelemetryData;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.SubSystem.RedTurret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@Autonomous
public class BlueAuto extends OpMode {
    private Follower follower;
    private DcMotor transfer;
    RedTurret turret;
    private Servo flower;
    private CRServo intake;
    private Servo Flicker;
    private Servo stopper;

    private DcMotorEx Motortop;
    private DcMotorEx MotorBottom;

    public static double highVelocity = 1080;
    static double curTargetVelocity = highVelocity;

    public static double flickTime = 5000;


    static double F = 18.5;


    static double P = 200;
    TelemetryData telemetryData = new TelemetryData(telemetry);

    // Poses (headings in degrees)
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(86.0729, 132.965, 90);
    private final Pose path1 = poseFactory.of(86.2761, 110.1662, 90);
    private final Pose point2 = poseFactory.of(132.813, 46.1546, 90);
    private final Pose point2Control1 = poseFactory.of(127.3811, 108.5265, 0);

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).constant(point2);
    }

    //-------------------------------------------------------------------------------------------//
    public Command autoRoutine() {// this is what happens after init
        return sequential(
                FlyWheel(curTargetVelocity),
                follow(follower, path1()),
                stop(0.5),
                waitMs(flickTime),
                revolverShoot,
                follow(follower, path2()),
                end



        );
    }

    private Command intakeBall(double power) {//this powers intake
        return instant(() -> {
            intake.setPower(power);
        });
    }

    private Command FlyWheel(double Velocity) {//this powers shooter
        return instant(() -> {
            MotorBottom.setVelocity(Velocity);
            Motortop.setVelocity(Velocity);
        });
    }

    private Command transfers(double power) {//this powers transfers
        return instant(() -> {
            transfer.setPower(power);
        });
    }
    private Command arm(double positon) {//this set flicker position
        return instant(() -> {
            Flicker.setPosition(positon);
        });
    }

    private Command stop(double positon) {//this set stopper position
        return instant(() -> {
            stopper.setPosition(positon);
        });
    }

    private Command revolverShoot = sequential(// this it the transfer and intake command to shoot it will wait the flick
            intakeBall(-1),
            transfers(1),
            waitMs(5000),
            arm(0.55),
            waitMs(2000)


    );

    private Command end = sequential(
            intakeBall(0),
            transfers(1),
            waitMs(2000),
            arm(0)
    );

    Command Shooter = sequential(
            FlyWheel(curTargetVelocity),
            waitMs(flickTime),
            revolverShoot
    );
//-----------------------------------------------------------------------------------------//
    public void UpdateShooter(){
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P,0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);
    }
    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        transfer = hardwareMap.get(DcMotorEx.class, "revolver");
        transfer.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        transfer.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        transfer.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret = new RedTurret(hardwareMap);

        stopper = hardwareMap.get(Servo.class, "stopper");
        stopper.setDirection(Servo.Direction.FORWARD);
        stopper.setPosition(0);

        Flicker = hardwareMap.get(Servo.class, "flicker");
        Flicker.setDirection(Servo.Direction.FORWARD);
        Flicker.setPosition(0);

        intake = hardwareMap.crservo.get("intake");
        intake.setPower(0);

        flower = hardwareMap.servo.get("flower");
        flower.setDirection(Servo.Direction.REVERSE);
        flower.setPosition(0);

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

        follower.update();

    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        // The follower needs to be updated every loop
        follower.update();
        UpdateShooter();
        Scheduler.execute();
        turret.updateTracking();

        double curVelocity = Motortop.getVelocity();
        double error = curTargetVelocity - curVelocity;
        telemetryData.addData("Current Velocity", curVelocity);
        telemetryData.addData("Error", error);
        telemetryData.update();
    }
}