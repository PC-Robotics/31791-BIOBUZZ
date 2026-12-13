package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.support.RobotHardware;

@Autonomous(name="ParkOnly_V1", group = "StarterBot")
public class ParkOnly_V1 extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        RobotHardware bot = new RobotHardware(this, DistanceUnit.MM);
        bot.init();
        bot.setXYNormalMode(true);
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        if (opModeIsActive()) {
            bot.goTo(150, 300, 0, 1, 1, 5);
        }
    }
}
