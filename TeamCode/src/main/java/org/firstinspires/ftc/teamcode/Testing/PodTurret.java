package org.firstinspires.ftc.teamcode.Testing;





import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.PoseFactory;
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


import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystem.RedTurret;
import org.firstinspires.ftc.teamcode.SubSystem.autoStorage;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "Pedro Turret Tracking", group = "Testing")
public class PodTurret extends OpMode {

    private Follower follower;
    private TurretLogic turret;

    @Override
    public void init() {
        // Initialize Pedro Pathing follower
        follower = Constants.create(hardwareMap);

        // Initialize the Turret subsystem
        turret = new TurretLogic(hardwareMap);

        telemetry.addData("Status", "Initialized. Ready to start.");
        telemetry.update();
    }

    @Override
    public void start() {
        // Set starting pose (pulled from your auto storage or a default pose)
        follower.setPose(autoStorage.RedautonomousEndPose);
        follower.update();
    }

    @Override
    public void loop() {
        // 1. Run Pedro Pathing field-centric driving using left stick
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        );
        ManualDrive.driveOrHold(follower, powers);

        // Reset heading on Back button press
        if (gamepad1.back) {
            Pose currentPose = follower.pose();
            follower.setPose(new Pose(currentPose.x(), currentPose.y(), Math.toRadians(0)));
        }

        // 2. Automatically update turret tracking using current Pedro pose and encoder feedback
        turret.updateTracking(follower.pose());

        // Update localization
        follower.update();

        // 3. Telemetry for debugging
        telemetry.addData("Robot X", "%.2f", follower.pose().x());
        telemetry.addData("Robot Y", "%.2f", follower.pose().y());
        telemetry.addData("Robot Heading (deg)", "%.2f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Turret Encoder Ticks", turret.getCurrentPosition());
        telemetry.update();
    }
}