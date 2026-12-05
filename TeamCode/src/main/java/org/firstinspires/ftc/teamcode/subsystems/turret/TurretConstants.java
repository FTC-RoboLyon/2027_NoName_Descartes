package org.firstinspires.ftc.teamcode.subsystems.turret;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.LyonLib.control.ControlMode;
import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.LyonLib.control.ControlMode;
import org.firstinspires.ftc.teamcode.subsystems.localization.localizationConstants;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainConstants;
import org.firstinspires.ftc.teamcode.subsystems.feeder.FeederConstants;
@Config
public class TurretConstants {
    
    public static final ControlMode MainConntrolMode = ControlMode.POSITION_DUTYCYCLE_PID;
    public static final ControlMode EmergencyConntrolMode = ControlMode.MANUAL_POSITION;

    public static final String TURRET_NAME = "turretServo";
    public static final String TURRET_ENCODEUR_NAME = DrivetrainConstants.FRONT_RIGHT_NAME;
    public static final String HALL_SENSOR_NAME = "hallSensor";

    public static double OFFSET_HEADING = 0.0;//TUNEME

    public static double TURRET_KP = 0.00025;//TUNEME
    public static double TURRET_KI = 0.0;//TUNEME
    public static double TURRET_KD = 0.004;//TUNEME

    public static double TURRET_TOLERANCE = 100;//TUNEME in ticks

    public static double TURRET_MAX_ANGLE = 100;//TUNEME in RAD
    public static double TURRET_MIN_ANGLE = 100;//TUNEME in RAD

    public static double ANGLE_NEAR = 100;//TUNEME in ticks
    public static double ANGLE_FACED_WITH_CELL = 100;//TUNEME in ticks
    public static double ANGLE_FROM_FLOWER = 100;//TUNEME in ticks

    public static double HALL_SENSOR_MIN_WHEN_MAGNET = 1; //TUNEME in voltage
    public static double HALL_SENSOR_MAX_WHEN_MAGNET = 1; //TUNEME in voltage

    public static final double TICKS_PER_RADAIANT = (double) 8192/ (1.6*Math.PI);
    public static final double TICKS_PER_DEGREES = (double) 8192/ 288;

    public final static double TURRET_NOMINAL_VOLTAGE = 11.5;


}
