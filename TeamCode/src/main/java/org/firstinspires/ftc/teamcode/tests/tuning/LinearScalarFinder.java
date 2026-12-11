package org.firstinspires.ftc.teamcode.tests.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.ArrayList;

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
@TeleOp(group = "DrivetrainTuning", name = "LinearScalarFinder")

public class LinearScalarFinder extends OpMode {


    //TUNEME
    private OdometryWithPinpoint sensor;
    // private OTOS sensor;

    private ArrayList<Double> measuredValues = new ArrayList<Double>();

    private OdometryWithPinpoint.OdometryPod pod;

    private double calculatedLinearScalar;

    @Override
    public void init()
    {
        //TUNEME
        OdometryWithPinpoint.OdometryPod frontPod = new OdometryWithPinpoint.OdometryPod(
               DrivetrainConstants.POD1_OFFSETS.xMeters, DrivetrainConstants.POD1_OFFSETS.yMeters, DrivetrainConstants.POD1_OFFSETS.headingRadians,
               DrivetrainConstants.POD1_WHEEL_RADIUS, DrivetrainConstants.POD1_ENCODER_RESOLUTION, DrivetrainConstants.POD1_ENCODER_REVERSED, 1.0);

        OdometryWithPinpoint.OdometryPod strafePod = new OdometryWithPinpoint.OdometryPod(
               DrivetrainConstants.POD2_OFFSETS.xMeters, DrivetrainConstants.POD2_OFFSETS.yMeters, DrivetrainConstants.POD2_OFFSETS.headingRadians,
               DrivetrainConstants.POD2_WHEEL_RADIUS, DrivetrainConstants.POD2_ENCODER_RESOLUTION, DrivetrainConstants.POD2_ENCODER_REVERSED, 1.0);

        pod = strafePod;

        sensor = new OdometryWithPinpoint(
           hardwareMap, DrivetrainConstants.PINPOINT_NAME, frontPod, strafePod, new Pose2d(0.01, 0.01, 0.001),0.0);

        // sensor = new OTOS(hardwareMap, DrivetrainConstants.OTOS_NAME, DrivetrainConstants.OTOS_X_OFFSET, DrivetrainConstants.OTOS_Y_OFFSET, DrivetrainConstants.OTOS_HEADING_OFFSET, new Pose2d(),DrivetrainConstants.OTOS_ANGULAR_SCALAR, DrivetrainConstants.OTOS_LINEAR_SCALAR);

        // sensor.Init(new Pose2d());
    }

    @Override
    public void loop()
    {
        sensor.Update();

        telemetry.addData("Current linear scalar : ", pod.linearScalar);
        telemetry.addData("Calculated linear scalar : ", calculatedLinearScalar);
        telemetry.addData("Nuber of measures", measuredValues.size());
        telemetry.addLine("Press X/square to save a value");
        telemetry.addLine("Press B/circle to suppress the last saved value");
        telemetry.addLine("Press Y/Triangle to reset the IMU");
        telemetry.addLine("Press A/Cross to calculate a new linear scalar");
        telemetry.addLine("Press Right Bumper to apply the calculated linear scalar to the sensor");
        telemetry.addLine();
        telemetry.addData("Estimated Pose : ", sensor.GetLastEstimatedPos());


        if (gamepad1.xWasPressed() || gamepad1.squareWasPressed())
        {
            measuredValues.add(sensor.GetLastEstimatedPos().yMeters);
        }

        if(gamepad1.bWasPressed() || gamepad1.circleWasPressed())
        {
            measuredValues.remove(measuredValues.size()-1);//TODO
        }

        if (gamepad1.y || gamepad1.triangle)
        {
            sensor.SetPosition(new Pose2d());
        }

        if(gamepad1.a || gamepad1.cross)
        {
            double valuesSum = 0.0;
            for(double value : measuredValues)
            {
                valuesSum+= value;
            }
            calculatedLinearScalar = valuesSum/measuredValues.size();
        }

        if (gamepad1.right_bumper && calculatedLinearScalar != 0.0)
        {
            pod.linearScalar = calculatedLinearScalar;
        }


        telemetry.update();
    }
}
