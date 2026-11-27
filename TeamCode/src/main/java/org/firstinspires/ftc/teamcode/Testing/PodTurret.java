package org.firstinspires.ftc.teamcode.Testing;





import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.seattlesolvers.solverslib.hardware.servos.ServoEx;



import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.SubSystem.autoStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


//@Configurable
@TeleOp
//@Configurable
public class PodTurret extends OpMode {

    private CRServo turretServo;
    private DcMotorEx Intake;
    private Follower follower;


    public static double HiveX = 58.0;
    public static double HiveY = 50.4;

    public static double p = 0.002;
    public static double d = 0.0;

    public static double multiple = 0.0;
    public static double MaxPower = 0.5;
    public static double MinPower = 0.05;
    public static double Tolerance = 0.5; // in degrees
    public static double TURRET_FORWARD_DEG = 90.0;
    public static double TICKS_PER_DEGREE = 700.0 / 180.0;

    // Safety Limits
    public static boolean Limits = true;
    public static int MinPo = -3000000;
    public static int Maxpo = 3000000;



    private double lastError = 0;
    private ElapsedTime pidTimer = new ElapsedTime();
    private String status = "Initializing";

    @Override
    public void init() {
        //telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());


        follower = Constants.create(hardwareMap);



        Intake = hardwareMap.get(DcMotorEx.class, "Fl");
        Intake.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Intake.setDirection(DcMotor.Direction.REVERSE);

        turretServo = hardwareMap.get(CRServo.class, "Turret");
        turretServo.setDirection(CRServo.Direction.REVERSE);

        status = "Initialized";
    }

    @Override
    public void start() {
        pidTimer.reset();
        follower.setPose(autoStorage.RedautonomousEndPose);
        follower.update();
    }

    @Override
    public void loop() {
        Drivetrain();
        runTurretLogic();
        updateTelemetry();
    }

    public void Drivetrain(){
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);

        if (gamepad1.options) {
            Pose currentPose = follower.pose();
            Pose resetHeadingPose = new Pose(currentPose.x(), currentPose.y(), Math.toRadians(0));
            follower.setPose(resetHeadingPose);
        }

        follower.update();
    }

    private void runTurretLogic() {
        Pose currentPose = follower.pose();

        if (currentPose != null) {
            double robotX = currentPose.x();
            double robotY = currentPose.y();
            double robotHeading = currentPose.heading();

            double dx = HiveX - robotX;
            double dy = HiveY - robotY;

            double targetFieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));

            double robotHeadingDeg = Math.toDegrees(robotHeading);


            double desiredTurretAngle = targetFieldAngleDeg - robotHeadingDeg;

            double currentTurretAngleDeg = Intake.getCurrentPosition() * TICKS_PER_DEGREE;

            double error = desiredTurretAngle - currentTurretAngleDeg;

            double power = calculatePID(error);


            int currentPos = Intake.getCurrentPosition();
            if (Limits) {
                if (currentPos >= Maxpo && power > 0) power = 0;
                else if (currentPos <= MinPo && power < 0) power = 0;
            }
            telemetry.addData("desiredTurretAngle", desiredTurretAngle);
            telemetry.addData("error", error);


            turretServo.setPower(power);
            status = "Aiming at (" + HiveX + ", " + HiveY + ")";
        } else {
            turretServo.setPower(0);
            status = "Pinpoint Data Invalid";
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

        double P = p * error;
        double D = d * (error - lastError) / deltaTime;
        lastError = error;

        double output = P + D;


        if (Math.abs(output) < MinPower) {
            output = Math.signum(output) * MinPower;
        }
        return Math.max(-MaxPower, Math.min(MaxPower, output));
    }


    private void updateTelemetry() {
        Pose currentPose = follower.pose();

        telemetry.addData("Status", status);
        if (currentPose != null) {
            telemetry.addData("Pinpoint Heading (Deg)", Math.toDegrees(currentPose.heading()));
            telemetry.addData("Pinpoint Pos X (mm)", currentPose.x());
            telemetry.addData("Pinpoint Pos Y (mm)", currentPose.y());
        }

        telemetry.addData("Turret Pos", Intake.getCurrentPosition());
        telemetry.addData("Turret Power", turretServo.getPower());


        telemetry.update();
    }
}

