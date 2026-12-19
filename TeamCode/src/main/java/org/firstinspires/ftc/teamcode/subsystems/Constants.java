package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;

public class Constants {
    // --- Robot ---
    public enum RobotModel
    {
        TRAINING,
        COMPETITION,
        DEMO
    }
    public static final RobotModel ROBOT_MODEL = RobotModel.TRAINING;

    public static final double ROBOT_HEIGHT = 0.0; // MESUREME
    public static final double ROBOT_LENGHT = 447.921831693; // MILLIMETER
    public static final double ROBOT_WIDTH = 436.0;// MILLIMETER
    // --- Gamepad 1 ---
    public static final GamepadKeys.Button PI2_CCW_BUTTON = GamepadKeys.Button.SQUARE;
    public static final GamepadKeys.Button PI2_CW_BUTTON = GamepadKeys.Button.CIRCLE;
    public static final GamepadKeys.Button PI_BUTTON = GamepadKeys.Button.TRIANGLE;
    public static final GamepadKeys.Button ZERO_HEADING_BUTTON = GamepadKeys.Button.CROSS;
    public static final GamepadKeys.Button RIGHT_DASH_BUTTON = GamepadKeys.Button.RIGHT_BUMPER;
    public static final GamepadKeys.Button LEFT_DASH_BUTTON = GamepadKeys.Button.LEFT_BUMPER;

    // --- Gamepad 2 ---
    public static final GamepadKeys.Trigger BACK_INTAKE_BUTTON = GamepadKeys.Trigger.LEFT_TRIGGER;
    public static final GamepadKeys.Trigger FRONT_INTAKE_BUTTON = GamepadKeys.Trigger.RIGHT_TRIGGER;
    public static final GamepadKeys.Button FEED_BUTTON = GamepadKeys.Button.LEFT_BUMPER;
    public static final GamepadKeys.Button SHOOT_BUTTON = GamepadKeys.Button.RIGHT_BUMPER;
    public static final GamepadKeys.Button PREPARE_SHOOT_BUTTON = GamepadKeys.Button.LEFT_STICK_BUTTON;
    public static final GamepadKeys.Button PREPARE_FEED_BUTTON = GamepadKeys.Button.RIGHT_STICK_BUTTON;
    public static final GamepadKeys.Button LEFT_ZONE_BUTTON = GamepadKeys.Button.DPAD_LEFT;
    public static final GamepadKeys.Button RIGHT_ZONE_BUTTON = GamepadKeys.Button.DPAD_RIGHT;
    
    public static final GamepadKeys.Button TOGGLE_INTAKE_MODE_BUTTON = GamepadKeys.Button.SHARE;
    public static final GamepadKeys.Button TOGGLE_SHOOTER_MODE_BUTTON = GamepadKeys.Button.START;
    public static final GamepadKeys.Button TOGGLE_FEEDER_MODE_BUTTON = GamepadKeys.Button.PS;
    // public static final GamepadKeys.Button TOGGLE_TURRET_MODE_BUTTON = GamepadKeys.Button.PS;

    

    // --- Poses ---
    public static final Pose2d BLUE_STARTING_POS = new Pose2d(0.0,0.0,0.0);//TUNEME
    public static final Pose2d RED_STARTING_POS = new Pose2d(0.0,0.0,0.0);

    // --- Field ---

    public static double FIELD_LENGTH = 365.75e-2; //in m

    // Frame + Hive :
    public static final Pose2d BLUE_FRAME_CENTRE_POS = new Pose2d(2.1149205,1.7908587,0.0);
    public static final Pose2d RED_FRAME_CENTRE_POS = new Pose2d(1.4671965,1.7908587,0.0); 

    public static final double FRAME_HEIGHT = 1.1165; //in m
    public static final double HIVE_ARM_LENGTH = 109.0e-3; //in m
    public static final double CELL_HEIGHT = 35.55e-3; //in m
    public static final double PIVOT_HEIGHT_IN_HIVE = 91.12e-3;//in m
}
