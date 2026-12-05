package org.firstinspires.ftc.teamcode.SubSystem;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.Prism.Color;
import org.firstinspires.ftc.teamcode.Prism.GoBildaPrismDriver;
import org.firstinspires.ftc.teamcode.Prism.PrismAnimations;

//@Configurable
public class PrismSystem {

    private GoBildaPrismDriver prism;
    private STATES currentState = STATES.INIT;
    private STATES lastState = null;
    private ElapsedTime blinkTimer = new ElapsedTime();
    private boolean blinkOn = true;

    public static double WARN_SECONDS = 3.0;
    public static double BLINK_PERIOD = 0.3;

    Color BRIGHTASSHITORANGE = new Color(255, 120, 0);
    Color BRIGHTPURPLE = new Color(255, 0, 255);

    public enum STATES {
        FULL,
        EMPTY,
        FLOWER,
        INIT,
        END_GAME,
        PARK_TIME,
    }

    public PrismSystem(HardwareMap hwMap) {
        prism = hwMap.get(GoBildaPrismDriver.class, "prism");
        prism.setStripLength(900);
    }

    public void setState(STATES newState) {
        this.currentState = newState;
    }

    public void update(double matchSeconds) {
        STATES warn = upcomingWarning(matchSeconds);

        if (warn != null && currentState != warn) {
            if (blinkTimer.seconds() >= BLINK_PERIOD) {
                blinkOn = !blinkOn;
                blinkTimer.reset();
                showSolid(colorFor(warn), blinkOn ? 100 : 0);
            }
            return;
        }

        if (currentState != lastState) {
            showSolid(colorFor(currentState), 100);
            lastState = currentState;
        }
    }

    private STATES upcomingWarning(double s) {
        if (s >= 60 - WARN_SECONDS && s < 60) return STATES.FLOWER;
        if (s >= 115 - WARN_SECONDS && s < 115) return STATES.PARK_TIME;
        return null;
    }

    private Color colorFor(STATES state) {
        switch (state) {
            case FULL:      return Color.YELLOW;
            case EMPTY:     return BRIGHTPURPLE;
            case FLOWER:    return Color.GREEN;
            case INIT:      return Color.RED;
            case END_GAME:  return Color.BLUE;
            case PARK_TIME: return BRIGHTASSHITORANGE;
        }
        return Color.WHITE;
    }

    private void showSolid(Color c, int brightness) {
        prism.clearAllAnimations();
        PrismAnimations.Solid solid = new PrismAnimations.Solid(c);
        solid.setBrightness(brightness);
        prism.insertAndUpdateAnimation(GoBildaPrismDriver.LayerHeight.LAYER_0, solid);
    }
}