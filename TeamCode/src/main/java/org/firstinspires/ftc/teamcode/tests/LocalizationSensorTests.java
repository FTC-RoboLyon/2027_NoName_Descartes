package org.firstinspires.ftc.teamcode.tests;

import org.firstinspires.ftc.LyonLib.kinematics.Pose2d;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.drivetrain.DrivetrainConstants;
import org.firstinspires.ftc.teamcode.subsystems.localization.OTOS;
import org.firstinspires.ftc.teamcode.subsystems.localization.OdometryWithPinpoint;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.sparkfun.SparkFunOTOS;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class LocalizationSensorTests extends OpMode{
    GoBildaPinpointDriver pinpoint;
    SparkFunOTOS directOtos;

    OdometryWithPinpoint odo;
    OTOS otos;

    @Override
    public void init()
    {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "odoPinpoint");
        directOtos = hardwareMap.get(SparkFunOTOS.class,"otos");

        OdometryWithPinpoint.OdometryPod frontPod = new OdometryWithPinpoint.OdometryPod(
        DrivetrainConstants.POD1_OFFSETS.xMeters, DrivetrainConstants.POD1_OFFSETS.yMeters, DrivetrainConstants.POD1_OFFSETS.headingRadians,
        DrivetrainConstants.POD1_WHEEL_RADIUS, DrivetrainConstants.POD1_ENCODER_RESOLUTION, DrivetrainConstants.POD1_ENCODER_REVERSED, DrivetrainConstants.POD1_ENCODER_RESOLUTION);

        OdometryWithPinpoint.OdometryPod strafePod = new OdometryWithPinpoint.OdometryPod(
                DrivetrainConstants.POD2_OFFSETS.xMeters, DrivetrainConstants.POD2_OFFSETS.yMeters, DrivetrainConstants.POD2_OFFSETS.headingRadians,
                DrivetrainConstants.POD2_WHEEL_RADIUS, DrivetrainConstants.POD2_ENCODER_RESOLUTION, DrivetrainConstants.POD2_ENCODER_REVERSED, DrivetrainConstants.POD2_ENCODER_RESOLUTION);

        odo = new OdometryWithPinpoint(
                hardwareMap, "odoPinpoint", frontPod, strafePod, new Pose2d(0.01, 0.01, 1e-3),0.9997);

        otos = new OTOS(hardwareMap, DrivetrainConstants.OTOS_NAME,
                0.0, 0.0, DrivetrainConstants.OTOS_HEADING_OFFSET, new Pose2d(0.0,0.0,0.0),DrivetrainConstants.OTOS_ANGULAR_SCALAR, DrivetrainConstants.OTOS_LINEAR_SCALAR);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        
        odo.Init(new Pose2d());
        otos.Init(new Pose2d());
    }

    @Override
    public void loop()
    {
        odo.Update();
        otos.Update();

        telemetry.addLine("--- Odometry ---");
        telemetry.addLine();
        telemetry.addData("Odo Estimated Position", odo.GetLastEstimatedPos().toString());
        telemetry.addLine();
        telemetry.addData("Pinpoints Status", odo.GetDeviceStatus());
        telemetry.addData("XEncoder",pinpoint.getEncoderX());
        telemetry.addData("YEncoder",pinpoint.getEncoderY());
        telemetry.addData("XVelocity",pinpoint.getVelX(DistanceUnit.METER));
        telemetry.addData("YVelocity",pinpoint.getVelY(DistanceUnit.METER));
        telemetry.addLine();
        telemetry.addLine("--- OTOS ---");
        telemetry.addLine();
        telemetry.addData("OTOS Estimated Position", otos.GetLastEstimatedPos().toString());
        telemetry.addLine();
        telemetry.addData("Is Connected", directOtos.isConnected());
        telemetry.addData("Status", directOtos.getStatus().get());
        telemetry.update();
    }
}
