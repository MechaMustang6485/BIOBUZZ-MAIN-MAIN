package org.firstinspires.ftc.teamcode.Testing;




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
public class AutoR extends OpMode {
    private Follower follower;
    SorterLogic Revolver;
    RedTurret turret;
    private Servo flower;
    private CRServo intake;
    private Servo Flicker;
    private DcMotorEx Motortop;
    private DcMotorEx MotorBottom;

    public static double HighVelocityShot = -1093;//don't change

    public double curTargetVelocity = HighVelocityShot;

    public static double flickTime = 1500;
    public static double revolTime = 1000;

    static double F = 6.7;//don't change or you die 13.275

    static double P = 100;
    TelemetryData telemetryData = new TelemetryData(telemetry);

    // Poses (headings in degrees)
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(58.0319, 1.2946, -90);
    private final Pose point1 = poseFactory.of(57.9289, 22.3018, -90);
    private final Pose path1Start = poseFactory.of(57.9289, 22.3018, -90);
    private final Pose path1 = poseFactory.of(11.7034, 8.1622, -110);
    private final Pose path1Control1 = poseFactory.of(35.904, 37.1843, 0);
    private final Pose point3 = poseFactory.of(15.5798, 94.6127, -110);
    private final Pose point3Control1 = poseFactory.of(36.8472, 72.2978, 0);
    public Path path1() {
        return Paths.line(start, point1).constant(point1);
    }

    public Path path2() {
        return Paths.curve(path1Start, path1Control1, path1).linear(path1Start, path1);
    }

    public Path path3() {
        return Paths.curve(path1, point3Control1, point3).constant(point3);
    }

    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                Shooter,
                waitMs(1500),
                FlyWheel(0,-1),
                revolvergo(0),
                follow(follower, path2()),
                follow(follower, path3())



        );
    }

    private Command intakeBall(double power) {
        return instant(() -> {
            intake.setPower(power);
        });
    }

    private Command FlyWheel(double Velocity, double power) {
        return instant(() -> {
            MotorBottom.setVelocity(Velocity);
            Motortop.setVelocity(Velocity);
            intake.setPower(power);
        });
    }

    private Command revolver(int positon) {
        return instant(() -> {
            Revolver.setTargetPosition(positon);
        });
    }
    private Command revolvergo(int positon) {
        return instant(() -> {
            Revolver.goToSlot(positon);
            Revolver.setBallCount(0);
            Revolver.setAutoLoading(true);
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
            FlyWheel(curTargetVelocity,0),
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
        turret = new RedTurret(hardwareMap);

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