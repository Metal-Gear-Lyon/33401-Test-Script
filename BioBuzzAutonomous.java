package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "BioBuzz Odometry Test", group = "BioBuzz")
public class BioBuzzAutonomous extends LinearOpMode {

    // Drive motors
    private DcMotor leftFrontDrive;
    private DcMotor rightFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightBackDrive;

    // IMU
    private IMU imu;

    // Robot geometry (millimeters)
    private static final double WHEEL_DIAMETER = 104.0;
    private static final double TICKS_PER_REV = 537.7;

    private static final double TRACK_WIDTH = 410.0;
    private static final double WHEEL_BASE = 264.0;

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

    @Override
    public void runOpMode() {

        // Hardware initialization
        leftFrontDrive = hardwareMap.get(
                DcMotor.class, "left_front_drive");

        rightFrontDrive = hardwareMap.get(
                DcMotor.class, "right_front_drive");

        leftBackDrive = hardwareMap.get(
                DcMotor.class, "left_back_drive");

        rightBackDrive = hardwareMap.get(
                DcMotor.class, "right_back_drive");

        // Motor directions (same as TeleOp)
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // Brake mode
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        // Reset encoders
        leftFrontDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightFrontDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftBackDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightBackDrive.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        leftFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightFrontDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightBackDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // IMU initialization
        imu = hardwareMap.get(IMU.class, "imu");

        // IMPORTANT: Adapt these two directions to the actual
        // physical orientation of your REV Control Hub.
        RevHubOrientationOnRobot orientation =
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
                );

        imu.initialize(new IMU.Parameters(orientation));

        telemetry.addLine("BioBuzz Odometry initialized");
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        imu.resetYaw();

        // Initial encoder readings
        lastLF = leftFrontDrive.getCurrentPosition();
        lastRF = rightFrontDrive.getCurrentPosition();
        lastLB = leftBackDrive.getCurrentPosition();
        lastRB = rightBackDrive.getCurrentPosition();

        while (opModeIsActive()) {

            // Read encoders
            int currentLF = leftFrontDrive.getCurrentPosition();
            int currentRF = rightFrontDrive.getCurrentPosition();
            int currentLB = leftBackDrive.getCurrentPosition();
            int currentRB = rightBackDrive.getCurrentPosition();

            // Encoder differences
            double dLF = (currentLF - lastLF) * MM_PER_TICK;
            double dRF = (currentRF - lastRF) * MM_PER_TICK;
            double dLB = (currentLB - lastLB) * MM_PER_TICK;
            double dRB = (currentRB - lastRB) * MM_PER_TICK;

            // Mecanum inverse kinematics
            double forward =
                    (dLF + dRF + dLB + dRB) / 4.0;

            double strafe =
                    (dLF - dRF - dLB + dRB) / 4.0;

            double encoderRotation =
                    (dLF - dRF + dLB - dRB)
                    / (4.0 * ROTATION_RADIUS);

            // IMU heading
            double yaw = imu.getRobotYawPitchRollAngles()
                    .getYaw(AngleUnit.RADIANS);

            double deltaHeading = normalizeAngle(yaw - heading);

            double middleHeading = heading + deltaHeading / 2.0;

            // Robot coordinates -> field coordinates
            double dx =
                    strafe * Math.cos(middleHeading)
                    - forward * Math.sin(middleHeading);

            double dy =
                    strafe * Math.sin(middleHeading)
                    + forward * Math.cos(middleHeading);

            // Update position
            x += dx;
            y += dy;
            heading = yaw;

            // Save encoder positions
            lastLF = currentLF;
            lastRF = currentRF;
            lastLB = currentLB;
            lastRB = currentRB;

            // Telemetry
            telemetry.addLine("=== BioBuzz Odometry ===");

            telemetry.addData("X", "%.1f mm", x);
            telemetry.addData("Y", "%.1f mm", y);
            telemetry.addData("Heading", "%.1f deg",
                    Math.toDegrees(heading));

            telemetry.addLine("--- Robot movement ---");

            telemetry.addData("Forward", "%.2f mm", forward);
            telemetry.addData("Strafe", "%.2f mm", strafe);

            telemetry.addData("Encoder rotation", "%.2f deg",
                    Math.toDegrees(encoderRotation));

            telemetry.addData("IMU yaw", "%.2f deg",
                    Math.toDegrees(yaw));

            telemetry.update();
        }
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) {
            angle -= 2.0 * Math.PI;
        }

        while (angle < -Math.PI) {
            angle += 2.0 * Math.PI;
        }

        return angle;
    }
}
