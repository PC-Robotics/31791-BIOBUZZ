package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.support.RobotHardware;

@Autonomous(name="BioBuzzAuto_V1", group = "StarterBot")
public class BioBuzzAuto_V1 extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        RobotHardware bot = new RobotHardware(this, DistanceUnit.MM);
        bot.init();
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        if (opModeIsActive()) {

//            bot.goTo(-2820, 200, 0, 1, 0.5, 5);
//            bot.goTo(-2820, 1020, -90, 1, 0.5, 5);
//            bot.goTo(-3320, 1020, -90, 1, 1, 5);
            bot.goTo(0, -150, 0, 1, 1, 5);
            bot.launch(4, 2000);
            bot.goTo(-1050, -100, 90, 1, 1, 5);
            bot.goTo(-1050, -2200, 90, 1, 1, 5);
            bot.goTo(-1200,  -2200, 90, 1, 1, 5);

        }
    }
}
