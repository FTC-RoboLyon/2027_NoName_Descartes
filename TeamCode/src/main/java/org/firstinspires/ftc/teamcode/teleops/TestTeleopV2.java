package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.LyonLib.utils.GamepadExEx;
import org.firstinspires.ftc.teamcode.subsystems.RobotContainer;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainSubsystem.DriveMode;

@TeleOp
@Config
public class TestTeleopV2 extends OpMode{
    RobotContainer robotContainer;

    // --- Intake ---
    private CRServo frontIntakeMotor, backIntakeMotor;
    private double frontIntakePower;
    private double backIntakePower;

    // --- Turret ---
    private CRServo turretServo;
    private double servoPower;

    // --- Feeder ---
    private CRServo feederMotor;
    private double feederPower;

    // --- Shooter ---
    private CRServo shooterMotor;
    private double shooterPower;
    private Servo jspCommentTappeler;
    public static double minHoodPos = 0.0, maxHoodPos = 1.0; //TODO
    public double hoodTargetPos = 0.5; //TODO

    @Override
    public void init()
    {
        robotContainer = new RobotContainer(telemetry,
                new GamepadExEx(gamepad1), new GamepadExEx(gamepad2), RobotContainer.RobotMode.TELEOP_RED);
        robotContainer.initializeOnlyDrivetrain(hardwareMap);
        initIntakes();
        // initTurret();
        initFeeder();
        initShooter();
    }

    @Override
    public void start()
    {
        robotContainer.setDriveMode(DriveMode.FRICTION_NEGLECTED);
    }

    @Override
    public void loop()
    {
        robotContainer.periodic();

        // turret();
        shooter();
        intake();
        feeder();
    }

    @Override
    public void stop()
    {
        robotContainer.resetCommands();
        robotContainer.setDriveMode(DriveMode.FRICTION_NEGLECTED);

    }

    private void initIntakes()
    {
        frontIntakeMotor = hardwareMap.get(CRServo.class,"frontIntakeMotor");
        frontIntakeMotor.setDirection(CRServo.Direction.FORWARD);        
        
        backIntakeMotor = hardwareMap.get(CRServo.class,"backIntakeMotor");
        backIntakeMotor.setDirection(CRServo.Direction.FORWARD);
    }

    private void initFeeder()
    {
       feederMotor = hardwareMap.get(CRServo.class,"feederMotor");
       feederMotor.setDirection(CRServo.Direction.FORWARD);
    }

    // private void initTurret()
    // {
    //     turretServo = hardwareMap.get(CRServo.class,"turretServo");
    //     turretServo.setDirection(CRServo.Direction.FORWARD);
    // }

    private void initShooter()
    {
        shooterMotor = hardwareMap.get(CRServo.class,"shooterMotor");
        shooterMotor.setDirection(CRServo.Direction.FORWARD);

        jspCommentTappeler = hardwareMap.get(Servo.class, "hoodServo");
    }

    private void intake()
    {
        frontIntakePower = gamepad2.right_trigger;
        frontIntakeMotor.setPower(frontIntakePower);

        backIntakePower = gamepad2.left_trigger;
        backIntakeMotor.setPower(backIntakePower);
    }

    // private void turret()
    // {
    //     servoPower = -gamepad2.left_stick_x;
    //     turretServo.setPower(servoPower);
    // }

    private void shooter()
    {
        shooterPower = -gamepad2.right_stick_y;
        shooterMotor.setPower(shooterPower);

        if(gamepad2.triangleWasPressed())
        {
            hoodTargetPos += 0.05;
        }
        else if (gamepad2.crossWasPressed())
        {
            hoodTargetPos -= 0.05;
        }

        if(hoodTargetPos > maxHoodPos)
        {
            hoodTargetPos = maxHoodPos;
        }
        else if (hoodTargetPos < minHoodPos)
        {
            hoodTargetPos = minHoodPos;
        }

        jspCommentTappeler.setPosition(hoodTargetPos);
    }

    private void feeder()
    {
       if(!gamepad2.circle)
       {
           feederMotor.setPower(shooterPower);
       }
       else
       {
           feederMotor.setPower(0.0);
       }
    }

    
}
