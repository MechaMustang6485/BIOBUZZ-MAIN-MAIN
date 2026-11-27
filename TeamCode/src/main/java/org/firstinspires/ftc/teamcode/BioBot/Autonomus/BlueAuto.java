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
import org.firstinspires.ftc.teamcode.SubSystem.BlueTurret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

//@Configurable
@Autonomous
public class BlueAuto extends OpMode {
    private Follower follower;
    SorterLogic Revolver;
    BlueTurret turret;
    private Servo flower;
    private CRServo intake;
    private Servo Flicker;
    private DcMotorEx Motortop;
    private DcMotorEx MotorBottom;

    public static double HighVelocityShot = -1090;//don't change

    public double curTargetVelocity = HighVelocityShot;

    public static double flickTime = 1500;
    public static double revolTime = 1000;

    static double F = 5;//don't change or you die 13.275

    static double P = 100;
    TelemetryData telemetryData = new TelemetryData(telemetry);

    // Poses (headings in degrees)
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(86.0729, 132.965, 90);
    private final Pose path1 = poseFactory.of(85.8697, 114.0269, 90);
    private final Pose point2 = poseFactory.of(132.813, 46.1546, 90);
    private final Pose point2Control1 = poseFactory.of(127.3811, 108.5265, 0);

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).constant(point2);
    }
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                Shooter,
                waitMs(1500),
                FlyWheel(0),
                follow(follower, path2())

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

    private Command revolver(int positon) {
        return instant(() -> {
            Revolver.setTargetPosition(positon);
        });
    }
    private Command arm(double positon) {
        return instant(() -> {
            Flicker.setPosition(positon);
        });
    }

    private Command revolverShoot = sequential(
            arm(0.5),
            waitMs(flickTime),
            arm(0),
            waitMs(revolTime),
            revolver(72),
            waitMs(revolTime),
            arm(0.5),
            waitMs(flickTime),
            arm(0),
            waitMs(revolTime),
            revolver(148),
            waitMs(revolTime),
            arm(0.5),
            waitMs(flickTime),
            arm(0),
            waitMs(revolTime),
            revolver(220),
            waitMs(revolTime),
            arm(0.5),
            waitMs(flickTime),
            arm(0)
    );

    Command Shooter = sequential(
            FlyWheel(curTargetVelocity),
            waitMs(2000),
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
        Revolver = new SorterLogic(hardwareMap);
        turret = new BlueTurret(hardwareMap);
        intake = hardwareMap.crservo.get("intake");
        intake.setPower(0);

        flower = hardwareMap.servo.get("flower");
        flower.setDirection(Servo.Direction.REVERSE);
        flower.setPosition(0);

        Motortop = hardwareMap.get(DcMotorEx.class,"shooterT");
        Motortop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        Motortop.setDirection(DcMotorEx.Direction.REVERSE);

        MotorBottom = hardwareMap.get(DcMotorEx.class,"shooterB");
        MotorBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        MotorBottom.setDirection(DcMotorEx.Direction.REVERSE);

        Revolver.setBallCount(3);
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        Motortop.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        telemetry.addLine("init complete");

        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P, 0, 0, F);
        MotorBottom.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);
        telemetry.addLine("init complete");

        Flicker = hardwareMap.get(Servo.class, "flick");
        Flicker.setDirection(Servo.Direction.FORWARD);
        Flicker.setPosition(0);
        follower.update();

    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        // The follower needs to be updated every loop
        Revolver.update();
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