package org.firstinspires.ftc.teamcode.support;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.List;

public class AprilTagWebcam {
    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private List<AprilTagDetection> detectedTags = new ArrayList<>();
    private Telemetry telemetry;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawAxes(true)
                .setDrawCubeProjection(true)
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .build();
        VisionPortal.Builder builder = new VisionPortal.Builder();
        builder.setCamera(hwMap.get(WebcamName.class, "Webcam 1"));
        builder.setCameraResolution(new Size(640, 480));
        builder.addProcessor(aprilTagProcessor);
        builder.enableLiveView(true);

        visionPortal = builder.build();
    }

    public void update() {
        detectedTags = aprilTagProcessor.getDetections();
    }

    public List<AprilTagClusterDetection> getDetectedTags() {
        List<AprilTagClusterDetection> tagList = new ArrayList<>();
        for(AprilTagDetection detection: detectedTags) {
            if(detection instanceof AprilTagClusterDetection) {
                tagList.add((AprilTagClusterDetection) detection);
            }
        }
        return tagList;
    }

    public void displayDetectionTelemetry(AprilTagClusterDetection cluster) {
        if(cluster != null && cluster.metadata != null) {
            telemetry.addLine(String.format("\n==== Tag Cluster (%s)", cluster.metadata.name));
            telemetry.addLine(String.format("Percent tags found: %d", cluster.percentClusterFound));
            telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (inch)", cluster.ftcPose.x, cluster.ftcPose.y, cluster.ftcPose.z));
            telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", cluster.ftcPose.pitch, cluster.ftcPose.roll, cluster.ftcPose.yaw));
            telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", cluster.ftcPose.range, cluster.ftcPose.bearing, cluster.ftcPose.elevation));
            telemetry.addLine(cluster.metadata.name + " visible: " + Boolean.toString(clusterIsVisible(cluster.metadata.name)));
        }
        List<AprilTagClusterDetection> detectedTags = getDetectedTags();
        for(AprilTagClusterDetection detection: detectedTags) {
            telemetry.addLine(String.valueOf(detection.metadata.name));
        }
        telemetry.update();
    }

    public AprilTagClusterDetection getTagBySpecificName(String name) {
        List<AprilTagClusterDetection> tags = getDetectedTags();
        for(AprilTagClusterDetection detection: tags) {
            if (detection.metadata.name.equals(name)) {
                return detection;
            }
        }
        return null;
    }

    public boolean clusterIsVisible(String name) {
        return getTagBySpecificName(name) != null;
    }

    public void stop() {
        if(visionPortal != null) {
            visionPortal.close();
        }
    }
}
