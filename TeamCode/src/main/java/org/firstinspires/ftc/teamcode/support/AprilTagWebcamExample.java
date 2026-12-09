package org.firstinspires.ftc.teamcode.support;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.List;

@Autonomous(name = "Test AprilTag", group = "StarterBot")
public class AprilTagWebcamExample extends OpMode {
    AprilTagWebcam aprilTagWebcam = new AprilTagWebcam();
    final double cameraAngle = Math.toRadians(38);

    @Override
    public void init() {
        aprilTagWebcam.init(hardwareMap, telemetry);
    }

    @Override
    public void loop() {
        aprilTagWebcam.update();
        double heading = 0;
        AprilTagClusterDetection cluster = null;
        List<String> iDs = List.of("BLUE SCORING", "BLUE AUDIENCE");
        for (String iD : iDs) {
            cluster = aprilTagWebcam.getTagBySpecificName(iD);
            if (cluster != null) break;
        }
        if (cluster != null) {
            double x = cluster.ftcPose.x;
            double y = cluster.ftcPose.y;
            double z = cluster.ftcPose.z;
            heading = Math.atan((x + 1.5) / (y * Math.cos(cameraAngle) - z * Math.sin(cameraAngle) + 11));
            telemetry.addData("x: ", x);
            telemetry.addData("y: ", y);
            telemetry.addData("z: ", z);
        }
        telemetry.addData("Heading: ", Math.toDegrees(heading));

        telemetry.update();
    }
}