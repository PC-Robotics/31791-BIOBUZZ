package org.firstinspires.ftc.teamcode.support;

import static org.firstinspires.ftc.teamcode.support.Constants.*;
import static org.firstinspires.ftc.teamcode.support.ConstantsPID.LAUNCHER_F_VALUE;
import static org.firstinspires.ftc.teamcode.support.ConstantsPID.LAUNCHER_P_VALUE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class RobotHardware {
    // Keep a reference to the active OpMode for loop safety and telemetry
    private final LinearOpMode opMode;
    private final HardwareMap hardwareMap;
    private final Telemetry telemetry;

    private boolean normalMode = false;

    // Drivetrain
    private DcMotor leftFrontDrive = null;
    private DcMotor leftRearDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightRearDrive = null;

    // DC Motors & Servos
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo rightFeed = null;
    private CRServo leftFeed = null;

    // Odometry Driver
    public GoBildaPinpointDriver odo;
    private Pose2D robotPosition = null;
    private final DistanceUnit DistanceUnits;

    FtcDashboard Dashboard = FtcDashboard.getInstance();

    Telemetry dBoardTelemetry = Dashboard.getTelemetry();

    // PID Controllers
    private final PIDController strafeController = new PIDController(STRAFE_KP, STRAFE_KI, STRAFE_KD, STRAFE_MAX_AUTO, STRAFE_TOLERANCE, STRAFE_DEADBAND, false, "Strafe", dBoardTelemetry);
    private final PIDController yawController = new PIDController(YAW_KP, YAW_KI, YAW_KD, YAW_MAX_AUTO, YAW_TOLERANCE, YAW_DEADBAND, true, "Yaw", dBoardTelemetry);
    private final PIDController driveController = new PIDController(DRIVE_KP, DRIVE_KI, DRIVE_KD, DRIVE_MAX_AUTO, DRIVE_TOLERANCE, DRIVE_DEADBAND, false, "Drive", dBoardTelemetry);

    // Constructor: Takes the active OpMode to access its hardwareMap and telemetry
    public RobotHardware(LinearOpMode opMode, DistanceUnit DistanceUnits) {
        this.opMode = opMode;
        this.hardwareMap = opMode.hardwareMap;
        this.telemetry = opMode.telemetry;
        this.DistanceUnits = DistanceUnits;
    }

    public void updateDBoardTelemetry() {
        dBoardTelemetry.update();
    }

    // Initialize all hardware components
    public void init() {
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");

        // Odo initialization
        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        odo.resetPosAndIMU();
        odo.update();

        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftRearDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightRearDrive = hardwareMap.get(DcMotor.class, "right_back_drive");

        // DO NOT FORGET THIS!!!!!!!!!!
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftRearDrive.setDirection(DcMotor.Direction.REVERSE);
        rightRearDrive.setDirection(DcMotor.Direction.FORWARD);

        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftFeed = hardwareMap.get(CRServo.class, "leftFeed");
        rightFeed = hardwareMap.get(CRServo.class, "rightFeed");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        updatePositionAndTelemetry();

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P_VALUE, 0, 0, LAUNCHER_F_VALUE));
    }

    // --- Simple Helpers ---
    public double getXPosition(DistanceUnit unit) { return robotPosition != null ? robotPosition.getX(unit) : 0; }
    public double getYPosition(DistanceUnit unit) { return robotPosition != null ? robotPosition.getY(unit) : 0; }
    public double getHeading(AngleUnit unit) { return robotPosition != null ? robotPosition.getHeading(unit) : 0; }

    public void intake(double power) {
        intake.setPower(power);
        leftIntakeServo.setPower(power);
        rightIntakeServo.setPower(power);
    }

    public void setXYNormalMode(boolean normal) {
        normalMode = normal;
    }


    // --- Core Action Methods ---
    public void drive(double axial, double lateral, double yaw) {

        // Make field-centric
        Pose2D pos = odo.getPosition();
        double heading = pos.getHeading(AngleUnit.RADIANS);

        // Get new speeds
        double strafe = lateral * Math.cos(-heading) - axial * Math.sin(-heading);
        double forward =  lateral * Math.sin(-heading) + axial * Math.cos(-heading);

        // Counteract imperfect strafing
        forward = forward * 1.1;

        // Fit range
        double denominator = Math.max(Math.abs(axial) + Math.abs(lateral) + Math.abs(yaw), 1);
        double leftFrontPower  = (forward + strafe + yaw) / denominator;
        double rightFrontPower = (forward - strafe - yaw) / denominator;
        double leftRearPower   = (forward - strafe + yaw) / denominator;
        double rightRearPower  = (forward + strafe - yaw) / denominator;

        // Do something
        leftFrontDrive.setPower(leftFrontPower);
        leftRearDrive.setPower(leftRearPower);
        rightFrontDrive.setPower(rightFrontPower);
        rightRearDrive.setPower(rightRearPower);
    }

    public void setFeed(double speed) {
        leftFeed.setPower(speed);
        rightFeed.setPower(speed);
    }

    public void launch(double millis) {
        ElapsedTime time = new ElapsedTime();
        time.reset();

        while(time.milliseconds() < millis) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
            if (launcher.getVelocity() > (LAUNCHER_TARGET_VELOCITY - LAUNCHER_MIN_VELOCITY)) {
                setFeed(1);
                intake(0.5);
            } else {
                intake(0);
                setFeed(0);
            }
        }
        launcher.setVelocity(0);
        intake(0);

    }

    public int launch(int launches, double timeoutMillis) {
        boolean reachedTarget = false;
        boolean subtracted = false;
        ElapsedTime lastLaunchMillis = new ElapsedTime();
        lastLaunchMillis.reset();

        if (launches > 0) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            launcher.setVelocity(0);
        }

        while (opMode.opModeIsActive() && launches > 0) {
            if (lastLaunchMillis.milliseconds() > timeoutMillis) {
                setFeed(0);
                intake(0);
                launcher.setVelocity(0);
                return launches;
            }

            if (launcher.getVelocity() > (LAUNCHER_TARGET_VELOCITY - LAUNCHER_MIN_VELOCITY)) {
                reachedTarget = true;
                subtracted = false;
            }

            if (launcher.getVelocity() < (LAUNCHER_TARGET_VELOCITY - LAUNCHER_MIN_VELOCITY - LAUNCHER_THRESHOLD) && reachedTarget && !subtracted) {
                launches -= 1;
                subtracted = true;
                lastLaunchMillis.reset();
            }

            if (launches > 0 && launcher.getVelocity() > (LAUNCHER_TARGET_VELOCITY - LAUNCHER_MIN_VELOCITY)) {
                setFeed(1);
                intake(0.5);
            } else {
                intake(0);
                setFeed(0);
            }
        }
        setFeed(0);
        launcher.setVelocity(0);
        intake(0);
        return 0;
    }

    public void goTo(double yLocation, double xLocation, double headingDegree, double power, double holdTime, double pathTime) {
        xLocation = -1*DistanceUnit.INCH.fromUnit(DistanceUnit.MM, xLocation);
        yLocation = DistanceUnit.INCH.fromUnit(DistanceUnit.MM, yLocation);

        if (normalMode) {
            double tempXrealY = xLocation;
            xLocation = -1*yLocation;
            yLocation = tempXrealY;
        }

        ElapsedTime pathTimer = new ElapsedTime();
        ElapsedTime holdTimer = new ElapsedTime();

        driveController.reset(yLocation, power);
        strafeController.reset(xLocation, power);
        yawController.reset(headingDegree, power);
        pathTimer.reset();

        boolean exit = false;

        while (opMode.opModeIsActive() && !exit) {
            updatePositionAndTelemetry();

            double xDistance = xLocation + getXPosition(DistanceUnit.INCH);
            double yDistance = yLocation - getYPosition(DistanceUnit.INCH);

            telemetry.addData("X Distance from target:", xDistance);
            telemetry.addData("Y Distance form target:", yDistance);

            // Rotate odometry input left 90 degrees
            double tempXDistance = xDistance;
            xDistance = 1 * yDistance;
            yDistance = -tempXDistance;

            double lateralPower = strafeController.getOutputFromError(xDistance);
            double yawPower = yawController.getOutput(getHeading(AngleUnit.DEGREES));
            double axialPower = driveController.getOutputFromError(yDistance);

            drive(axialPower, -lateralPower, -yawPower);

            if (pathTimer.seconds() > pathTime) {
                exit = true;
            }

            if (driveController.isInPosition() && strafeController.isInPosition() && yawController.isInPosition()) {
                if (holdTimer.time() > holdTime) exit = true;
            } else {
                holdTimer.reset();
            }
        }
        drive(0, 0, 0);
    }

    public void updatePositionAndTelemetry() {
        odo.update();
        updateDBoardTelemetry();
        robotPosition = odo.getPosition();

        telemetry.addData("Y-Position", odo.getPosY(DistanceUnit.MM));
        telemetry.addData("X-Position", odo.getPosX(DistanceUnit.MM));
        telemetry.addData("Heading Deg", odo.getHeading(AngleUnit.DEGREES));
        telemetry.update();
    }
}
