package org.firstinspires.ftc.teamcode.teleops;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.CRServoImpl;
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
    private DcMotorEx frontIntakeMotor, backIntakeMotor;
    private double frontIntakePower;
    private double backIntakePower;

    // --- Turret ---
    private CRServoImpl turretServo;
    private double servoPower;

    // --- Feeder ---
    private DcMotorEx feederMotor;
    private double feederPower;

    // --- Shooter ---
    private DcMotorEx shooterMotor;
    private double shooterPower;
    private Servo jspCommentTappeler;
    public static double minHoodPos = 0.7, maxHoodPos = 0.8; //TODO
    public double hoodTargetPos = 0.5; //TODO

    @Override
    public void init()
    {
        robotContainer = new RobotContainer(telemetry,
                new GamepadExEx(gamepad1), new GamepadExEx(gamepad2), RobotContainer.RobotMode.TELEOP_RED);
        robotContainer.initializeOnlyDrivetrain(hardwareMap);
        initIntakes();
        initTurret();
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

        turret();
        shooter();
        intake();
        feeder();

        telemetry.addData("ShooterMotorRPMFront", shooterMotor.getVelocity());
        telemetry.update();
    }

    @Override
    public void stop()
    {
        robotContainer.end();
    }

    private void initIntakes()
    {
        frontIntakeMotor = hardwareMap.get(DcMotorEx.class,"frontIntakeMotor");
        frontIntakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        frontIntakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontIntakeMotor.setDirection(DcMotor.Direction.FORWARD);        
        
        backIntakeMotor = hardwareMap.get(DcMotorEx.class,"backIntakeMotor");
        backIntakeMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        backIntakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backIntakeMotor.setDirection(DcMotor.Direction.FORWARD);
    }

    private void initFeeder()
    {
        feederMotor = hardwareMap.get(DcMotorEx.class,"feederMotor");
        feederMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        feederMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        feederMotor.setDirection(DcMotor.Direction.FORWARD);
    }

    private void initTurret()
    {
        turretServo = hardwareMap.get(CRServoImpl.class,"turretServo");
        turretServo.setDirection(CRServoImpl.Direction.FORWARD);
    }

    private void initShooter()
    {
        shooterMotor = hardwareMap.get(DcMotorEx.class,"shooterMotor");
        shooterMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterMotor.setDirection(DcMotor.Direction.FORWARD);

        jspCommentTappeler = hardwareMap.get(Servo.class, "hoodServo");
    }

    private void intake()
    {
        frontIntakePower = gamepad2.right_trigger;
        frontIntakeMotor.setPower(frontIntakePower);

        backIntakePower = gamepad2.left_trigger;
        backIntakeMotor.setPower(backIntakePower);
    }

    private void turret()
    {
        servoPower = -gamepad2.left_stick_x;
        turretServo.setPower(servoPower);
    }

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
