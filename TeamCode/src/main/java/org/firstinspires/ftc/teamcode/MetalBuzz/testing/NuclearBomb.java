package org.firstinspires.ftc.teamcode.MetalBuzz.testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

@TeleOp
public class NuclearBomb extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        GoBildaPrismDriver prism = hardwareMap.get(GoBildaPrismDriver.class, "prism");

        waitForStart();

        if (opModeIsActive()) {
            prism.clearAllAnimations();
            prism.setStripLength(900);
            sleep(50);

            PrismAnimations.Solid bootColor = new PrismAnimations.Solid(Color.PURPLE);
            bootColor.setBrightness(100);
            prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, bootColor);
            sleep(100);

            prism.saveCurrentAnimationsToArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
            sleep(100);

            prism.setDefaultBootArtboard(GoBildaPrismDriver.Artboard.ARTBOARD_0);
            sleep(50);
            prism.enableDefaultBootArtboard(true);
            sleep(100);

            terminateOpModeNow();
        }
    }
}
