package org.firstinspires.ftc.teamcode.support;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Constants
{
    // Constants dealing with moving forward and backward
    public static double DRIVE_KP = 0.2;
    public static double DRIVE_KI = 0.005;
    public static double DRIVE_KD = 0.02;
    public static final double DRIVE_TOLERANCE = 0.5;
    public static final double DRIVE_DEADBAND = 0.25; // must be less than tolerance
    public static final double DRIVE_MAX_AUTO = 0.8;


    // Constants dealing with moving side to side
    public static double STRAFE_KP = 0.2;//0.5
    public static double STRAFE_KI = 0.005;
    public static double STRAFE_KD = 0.02;
    public static final double STRAFE_TOLERANCE = 0.5;
    public static final double STRAFE_DEADBAND = 0.25; //must be less than tolerance
    public static final double STRAFE_MAX_AUTO = 0.8;


    // Constants dealing with turning
    public static double YAW_KP = 0.025;
    public static double YAW_KI = 0.001;
    public static double YAW_KD = 0.0015;
    public static final double YAW_TOLERANCE = 2;
    public static final double YAW_DEADBAND = .25;
    public static final double YAW_MAX_AUTO = 0.8;

    //Constants dealing with launch velocity
    public static final double LAUNCHER_TARGET_VELOCITY = 1270; // Target launcher speed for pollen
    public static final double LAUNCHER_MIN_VELOCITY = 50; // An offset from target
    public static final double LAUNCHER_THRESHOLD = 100;

    public static final double ODOMETRY_X_OFFSET = -86;
    public static final double ODOMETRY_Y_OFFSET = -50;
    public static final double WINDMILL_LAUNCH_SPEED = 1;

    public static final double LAUNCHER_P_VALUE = 250;
    public static final double LAUNCHER_F_VALUE = 12.7;


}
