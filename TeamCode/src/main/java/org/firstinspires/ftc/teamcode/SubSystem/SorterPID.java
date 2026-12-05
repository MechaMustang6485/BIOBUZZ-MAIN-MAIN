package org.firstinspires.ftc.teamcode.SubSystem;



//import com.acmerobotics.dashboard.config.Config;
//import com.bylazar.configurables.annotations.Configurable;

import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.controller.PIDFController;
//@Config
//@Configurable
public class SorterPID {
    private static PIDFController controller = new PIDFController(0, 0, 0, 0);

    public static double p = 0.07, i = 0, d= 0.0004;
    public static double f = 0.0003;

    private static final double ticks_in_degree = 700.0 / 180.0;

    static double power;

    public static double returnRevPID(double target, double revpose) {
        controller.setPIDF(p, i, d, f);

        double pid = controller.calculate(revpose, target);
        double ff = Math.cos(Math.toRadians(target / ticks_in_degree)) * f;

        controller.setTolerance(0.5);
        controller.atSetPoint();

        power = pid + ff;

        return power;
    }
}

