package org.firstinspires.ftc.teamcode.tests.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainConstants;
import org.firstinspires.ftc.teamcode.subsystems.localization.OTOS;
import org.firstinspires.ftc.teamcode.subsystems.localization.OdometryWithPinpoint;

/**
 * Use this OpMode to find the correct Angular Scalar to apply to a GoBilda Pinpoint or a Sparkfun OTOS.
 * To choose which sensor you'll use you must activate the section concerning your sensor in the TUNEME section and
 * convert the other sensor code into comment. You can use ctrl+F to find these sections more easily))
 *
 *
 * To use it you must run the OpMode after placing your robot in a position where you'll be able to replace it
 * the more precisely as possible (in particular for is heading). You can for example place your robot against a wall so that
 * it will be able to recover the same heading just placing the robot against the same wall again.
 *
 * Once you lunched the OpMode you must apart the robot from any obstacles (including what can be your starting position landmark)
 * and rotate it approximately 90 deg counter-clockwise.
 * If need you can reset the IMU value pressing the Y or Triangle button on the gamepad.
 *
 * Once the robot is ready for the test just press the X or Square button so that it will start rotating counter-clockwise alone.
 *
 * Caution : the robot may not rotate perfectly in one point and will maybe slide a bit, this is normal but that's also why
 * you must take care that there are no obstacles next to it.
 * You can stop the robot rotating at anytime just pressing the B or Circle button.
 *
 * Once it has done 10 rotations it will stop (it will probably do a little more than 10 but that's normal). When the robot stops, you
 * must replace it in its exact starting position rotating it as less as possible, just what you need to replace it at its starting heading.
 * When the robot is correctly placed you will just need to press the A or Cross button to calculate your new angular scalar value and print it.
 *
 * You can then repeat this as many times as you want and try to get the most precise Angular scalar you can.
 * If you want to try the rotations with the new calculated angular scalar you can just press the right bumper to apply it to the gyro before
 * start the robot rotations.
 *
 * Caution : this OpMode won't save the calculated values and new ngular scalars applied to the gyro will be overwritten by the factory value
 * the next time you will turn off an on the device so you must write the value somewhere to be able to apply it in your code.
 */
@TeleOp(group = "DrivetrainTuning", name = "AngularScalarFinder")

public class AngularScalarFinder extends OpMode {


    //TUNEME
    private OdometryWithPinpoint sensor;
    // private OTOS sensor;

    private DcMotor frontLeftMotor;
    private DcMotor frontRightMotor;
    private DcMotor rearLeftMotor;
    private DcMotor rearRightMotor;

    private boolean isRunning = false;

    private boolean hasFinishedRotations = false;

    private double prevHeading = 0.0;

    private double nbOfRotations = 0;

    private double calculatedAngularScalar;

    @Override
    public void init()
    {
        //TUNEME
        OdometryWithPinpoint.OdometryPod frontPod = new OdometryWithPinpoint.OdometryPod(
               DrivetrainConstants.POD1_OFFSETS.xMeters, DrivetrainConstants.POD1_OFFSETS.yMeters, DrivetrainConstants.POD1_OFFSETS.headingRadians,
               DrivetrainConstants.POD1_WHEEL_RADIUS, DrivetrainConstants.POD1_ENCODER_RESOLUTION, DrivetrainConstants.POD1_ENCODER_REVERSED, DrivetrainConstants.POD1_ENCODER_RESOLUTION);

        OdometryWithPinpoint.OdometryPod strafePod = new OdometryWithPinpoint.OdometryPod(
               DrivetrainConstants.POD2_OFFSETS.xMeters, DrivetrainConstants.POD2_OFFSETS.yMeters, DrivetrainConstants.POD2_OFFSETS.headingRadians,
               DrivetrainConstants.POD2_WHEEL_RADIUS, DrivetrainConstants.POD2_ENCODER_RESOLUTION, DrivetrainConstants.POD2_ENCODER_REVERSED, DrivetrainConstants.POD2_ENCODER_RESOLUTION);

        sensor = new OdometryWithPinpoint(
           hardwareMap, DrivetrainConstants.PINPOINT_NAME, frontPod, strafePod, new Pose2d(0.01, 0.01, 0.001),0.0);

        // sensor = new OTOS(hardwareMap, DrivetrainConstants.OTOS_NAME, DrivetrainConstants.OTOS_X_OFFSET, DrivetrainConstants.OTOS_Y_OFFSET, DrivetrainConstants.OTOS_HEADING_OFFSET, new Pose2d(),0.0);

        frontLeftMotor = motorInit(DrivetrainConstants.FRONT_LEFT_NAME, DrivetrainConstants.FRONT_LEFT_REVERSED);
        frontRightMotor = motorInit(DrivetrainConstants.FRONT_RIGHT_NAME, DrivetrainConstants.FRONT_RIGHT_REVERSED);
        rearLeftMotor = motorInit(DrivetrainConstants.REAR_LEFT_NAME, DrivetrainConstants.REAR_LEFT_REVERSED);
        rearRightMotor = motorInit(DrivetrainConstants.REAR_RIGHT_NAME, DrivetrainConstants.REAR_RIGHT_REVERSED);

        sensor.Init(new Pose2d());
    }

    @Override
    public void loop()
    {
        double heading = sensor.Update().headingRadians;
        telemetry.addData("IMU value : ", Math.toDegrees(heading));

        if(isRunning)
        {
            frontLeftMotor.setPower(-0.4);
            frontRightMotor.setPower(0.4);
            rearLeftMotor.setPower(-0.4);
            rearRightMotor.setPower(0.4);

            if(prevHeading < 0.0 && heading > 0.0)
            {
                nbOfRotations++;
            }

            if (gamepad1.b || gamepad1.circle)
            {
                isRunning = false;

                frontLeftMotor.setPower(0.0);
                frontRightMotor.setPower(0.0);
                rearLeftMotor.setPower(0.0);
                rearRightMotor.setPower(0.0);
            }

            if (nbOfRotations == 10)
            {
                isRunning = false;
                hasFinishedRotations = true;

                frontLeftMotor.setPower(0.0);
                frontRightMotor.setPower(0.0);
                rearLeftMotor.setPower(0.0);
                rearRightMotor.setPower(0.0);
            }

            telemetry.addData("number of rotations", nbOfRotations);
        }
        else if (hasFinishedRotations)
        {
            telemetry.addLine("Place the robot at the exact same position where it started rotating and press A/Cross");

            if (gamepad1.a || gamepad1.cross)
            {
                calculatedAngularScalar = (sensor.GetAngularScalar() * 20*Math.PI) / (20*Math.PI + heading);
                hasFinishedRotations = false;
            }
        }
        else
        {
            telemetry.addData("Current angular scalar : ",sensor.GetAngularScalar());
            telemetry.addData("Calculated angular scalar : ",calculatedAngularScalar);
            telemetry.addLine("Press X/square to start the test");
            telemetry.addLine("Press Y/Triangle to reset the IMU");
            telemetry.addLine("Press Right Bumper to apply the calculated angular scalar to the IMU (only work if a scalar has already been calculated)");

            if (gamepad1.x|| gamepad1.square)
            {
                isRunning = true;
                nbOfRotations = 0;
            }

            if (gamepad1.y || gamepad1.triangle)
            {
                sensor.SetPosition(new Pose2d());
            }

            if (gamepad1.right_bumper && calculatedAngularScalar != 0.0)
            {
                sensor.SetAngularScalar(calculatedAngularScalar);
            }
        }

        prevHeading = heading;

        telemetry.update();
    }

    private DcMotor motorInit( String deviceName, boolean reversed)
    {
        DcMotor motor = hardwareMap.get(DcMotor.class, deviceName);
        motor.setDirection(reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return motor;
    }
}
