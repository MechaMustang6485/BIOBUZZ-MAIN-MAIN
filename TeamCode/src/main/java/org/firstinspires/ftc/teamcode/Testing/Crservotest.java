package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;


@Disabled
@TeleOp
public class Crservotest extends OpMode {

    private CRServo axe;


    @Override
    public void init() {
        axe =  hardwareMap.get(CRServo.class, "intake");
        axe.setPower(0);

    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            axe.setPower(1);
        }

        if (gamepad1.b) {
            axe.setPower(0);
        }

        if (gamepad1.x) {
            axe.setPower(-1);
        }
    }
}
