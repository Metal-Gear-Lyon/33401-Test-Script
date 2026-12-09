package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;


import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

@Autonomous(name = "BioBuzz Odometry Test", group = "BioBuzz")
  public class BioBuzzAutonomous extends LinearOpMode {
     // Drive motors
    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;

    // IMU
    private IMU imu;

    //Robot geometry
    private static final double WHEEL_DIAMETER = 104.0;
    private static final double TICKS_PER_REV = 19.2;

    private static final double ROTATION_RADIUS =
      (TRACK_WIDTH + WHEEL_BASE) / 2.0;
     private static final double MM_PER_TICK =
            Math.PI * WHEEL_DIAMETER / TICKS_PER_REV;

    // Estimated field position (mm, radians)
    private double x = 0;
    private double y = 0;
    private double heading = 0;

    // Previous encoder positions
    private int lastLF;
    private int lastRF;
    private int lastLB;
    private int lastRB;

    
  }
