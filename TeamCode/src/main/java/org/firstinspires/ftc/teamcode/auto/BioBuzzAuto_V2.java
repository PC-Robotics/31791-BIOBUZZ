package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.support.RobotHardware;

@Autonomous(name="BioBuzzAuto_V2", group = "StarterBot")
public class BioBuzzAuto_V2 extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {

        ElapsedTime timer = new ElapsedTime();
        RobotHardware bot = new RobotHardware(this, DistanceUnit.MM);
        bot.init();
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        if (opModeIsActive()) {

            bot.launch(4, 2000);

//            bot.goTo(0, -100, 0, 1, 1, 5);
//            bot.goTo(0, -100, -90, 1, 1, 5);
//            bot.goTo(0, 0, -90, 1, 1, 5);
            bot.goTo(400, 0, 180, 1, 1, 5);

            timer.reset();
            while(timer.seconds() < 7);

            bot.intake(1);

            bot.goTo(400, -3500, 180, 0.7, 1, 5);

            bot.intake(0);

            bot.goTo(0, -3500, 180, 1, 1, 5);

            bot.launch(4, 2000);

            // bot.goTo(-900, -2200, 0, 1, 1, 5);

            // Parking spot
            bot.goTo(-1100,  -2200, 90, 1, 1, 5);

        }
    }
}
