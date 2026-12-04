package org.firstinspires.ftc.teamcode.BioBot.Autonomus;




import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.util.TelemetryData;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import org.firstinspires.ftc.teamcode.SubSystem.SorterLogic;
import org.firstinspires.ftc.teamcode.SubSystem.RedTurret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

//@Configurable
@Autonomous
public class RedAuto extends OpMode {
    private Follower follower;
    private DcMotor transfer;
    RedTurret turret;
    private Servo flower;
    private CRServo intake;
    private Servo Flicker;
    private Servo stopper;

    private DcMotorEx Motortop;
    private DcMotorEx MotorBottom;

    public static double highVelocity = 1120;
    static double curTargetVelocity = highVelocity;

    public static double flickTime = 1500;
    public static double revolTime = 1000;



    static double F = 18;


    static double P = 200;
    TelemetryData telemetryData = new TelemetryData(telemetry);

    // Poses (headings in degrees)
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(56, 8, -90);
    private final Pose path1 = poseFactory.of(13.94, 93.1, -90);
    private final Pose path1Control1 = poseFactory.of(18.4292, 42.87, 0);

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).constant(path1);
    }


    public Command autoRoutine() {
        return sequential(
                stop(0.5),
                Shooter,
                waitMs(5000),
                FlyWheel(0),
                follow(follower, path1())


        );
    }

    private Command intakeBall(double power) {
        return instant(() -> {
            intake.setPower(power);
        });
    }

    private Command FlyWheel(double Velocity) {
        return instant(() -> {
            MotorBottom.setVelocity(Velocity);
            Motortop.setVelocity(Velocity);
        });
    }

    private Command transfers(double power) {
        return instant(() -> {
            transfer.setPower(power);
        });
    }
    private Command arm(double positon) {
        return instant(() -> {
            Flicker.setPosition(positon);
        });
    }

    private Command stop(double positon) {
        return instant(() -> {
            stopper.setPosition(positon);
        });
    }

    private Command revolverShoot = sequential(
            intakeBall(-1),
            transfers(1)

    );

    Command Shooter = sequential(
            FlyWheel(curTargetVelocity),
            waitMs(3000),
            revolverShoot
    );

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
        Scheduler.execute();
        UpdateShooter();
        turret.updateTracking();

        telemetryData.addData("X", follower.pose().x());
        telemetryData.addData("Y", follower.pose().y());
        telemetryData.addData("Heading", follower.pose().heading());
        telemetryData.update();
    }
}