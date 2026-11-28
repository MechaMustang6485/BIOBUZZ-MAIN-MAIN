package org.firstinspires.ftc.teamcode.SubSystem;



import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

@Configurable
public class BlueTurret {
    private final CRServo turretServo;
    private final Limelight3A limelight;
    private final DcMotorEx Encoder;


    public static double Lp = 0.03;

    public static double Ld = 0.001;

    public static int MinPo = -3000000;
    public static int Maxpo = 3000000;
    public static boolean Limits = true;
    public static double MaxPower = 0.5;
    public static double MinPower = 0.05;
    public static double Tolerance = 0.5;

    public static boolean TrakingMode = false;
    private double lastError = 0;
    private final ElapsedTime pidTimer = new ElapsedTime();


    public BlueTurret(HardwareMap hardwareMap) {
        turretServo = hardwareMap.get(CRServo.class, "Turret");
        turretServo.setDirection(CRServo.Direction.REVERSE);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(2);
        limelight.start();
        pidTimer.reset();

        Encoder = hardwareMap.get(DcMotorEx.class, "Fl");
        //Encoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        Encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Encoder.setDirection(DcMotor.Direction.REVERSE);

    }


    public void updateTracking() {
        LLResult llResult = limelight.getLatestResult();

        if(!TrakingMode) {

            if (llResult != null) {
                double TX = llResult.getTx();
                double power = -calculatePID(TX);

                // Safety Limits
                int currentPos = Encoder.getCurrentPosition();//the encoder make thing more accuret
                if (Limits) {
                    if (currentPos >= Maxpo && power > 0) {
                        power = 0;
                    } else if (currentPos <= MinPo && power < 0) {
                        power = 0;
                    }
                    ;
                }

                turretServo.setPower(power);

            } else {
                turretServo.setPower(0);

            }
        }
    }

    public void TurretMode(boolean Mode){
        TrakingMode = Mode;
    }

    public void setPower(double power) {
        int currentPos = Encoder.getCurrentPosition();
        if (Limits) {
            if (currentPos >= Maxpo && power > 0) {
                power = 0;
            } else if (currentPos <= MinPo && power < 0) {
                power = 0;
            }
        }
        turretServo.setPower(power);
    }

    private double calculatePID(double error) {
        double deltaTime = pidTimer.seconds();
        if (deltaTime == 0) deltaTime = 0.02;
        pidTimer.reset();

        if (Math.abs(error) < Tolerance) {
            lastError = 0;
            return 0;
        }

        double p = Lp * error;
        double d = Ld * (error - lastError) / deltaTime;
        lastError = error;

        double output = p + d;

        if (Math.abs(output) < MinPower) {
            output = Math.signum(output) * MinPower;
        }
        return Math.max(-MaxPower, Math.min(MaxPower, output));
    }
    public int getPos() {
        return  Encoder.getCurrentPosition();

    }
}