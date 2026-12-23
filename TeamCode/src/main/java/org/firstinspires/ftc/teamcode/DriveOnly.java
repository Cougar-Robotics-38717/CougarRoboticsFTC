package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Driving only. Needs just the four drive motors, so it works when the intake, turret
 * or servo are not configured.
 *
 * Left stick:  drive and strafe
 * Right stick: turn
 * X (press):   toggle field-centric / robot-centric
 * Y (press):   calibrate heading (point the robot's front away from the driver first)
 */
@TeleOp(name = "Drive Only")
public class DriveOnly extends LinearOpMode {

    // Change these four names to match the robot configuration on the Driver Station.
    private static final String FRONT_LEFT = "frontLeft";
    private static final String BACK_LEFT = "backLeft";
    private static final String FRONT_RIGHT = "frontRight";
    private static final String BACK_RIGHT = "backRight";

    private static final double SPEED = 0.70;
    private static final double STRAFE_CORRECTION = 1.1; // field-centric only

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.tryGet(DcMotor.class, FRONT_LEFT);
        DcMotor backLeft = hardwareMap.tryGet(DcMotor.class, BACK_LEFT);
        DcMotor frontRight = hardwareMap.tryGet(DcMotor.class, FRONT_RIGHT);
        DcMotor backRight = hardwareMap.tryGet(DcMotor.class, BACK_RIGHT);

        // If a name is wrong, show what is configured instead of crashing.
        if (frontLeft == null || backLeft == null || frontRight == null || backRight == null) {
            telemetry.addLine("DRIVE MOTOR NAMES DO NOT MATCH");
            telemetry.addData(FRONT_LEFT, frontLeft != null ? "found" : "MISSING");
            telemetry.addData(BACK_LEFT, backLeft != null ? "found" : "MISSING");
            telemetry.addData(FRONT_RIGHT, frontRight != null ? "found" : "MISSING");
            telemetry.addData(BACK_RIGHT, backRight != null ? "found" : "MISSING");
            telemetry.addData("Configured motors", hardwareMap.getAllNames(DcMotor.class));
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) {
                sleep(50); // keep the message on screen
            }
            return;
        }

        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Control Hub is vertical: USB ports up, logo toward the robot's right side.
        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        boolean imuReady = imu != null && imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP)));

        boolean fieldCentric = imuReady;
        boolean previousX = false;
        boolean previousY = false;

        telemetry.addData("Status", "Ready");
        telemetry.addData("IMU", imuReady ? "Ready" : "NOT WORKING - robot-centric only");
        telemetry.update();

        waitForStart();

        if (imuReady) {
            imu.resetYaw();
        }

        while (opModeIsActive()) {
            boolean currentX = gamepad1.x;
            if (currentX && !previousX && imuReady) {
                fieldCentric = !fieldCentric;
            }
            previousX = currentX;

            boolean currentY = gamepad1.y;
            if (currentY && !previousY && imuReady) {
                imu.resetYaw();
            }
            previousY = currentY;

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            double heading = imuReady
                    ? imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)
                    : 0;

            if (fieldCentric) {
                // Rotate the stick direction so it is relative to the field, not the robot.
                double fieldX = x;
                double fieldY = y;
                x = fieldX * Math.cos(-heading) - fieldY * Math.sin(-heading);
                y = fieldX * Math.sin(-heading) + fieldY * Math.cos(-heading);
                x *= STRAFE_CORRECTION;
            }

            // Scale all wheels together so none goes over full power.
            double max = Math.max(1.0, Math.abs(y) + Math.abs(x) + Math.abs(turn));
            frontLeft.setPower((y + x + turn) / max * SPEED);
            backLeft.setPower((y - x + turn) / max * SPEED);
            frontRight.setPower((y - x - turn) / max * SPEED);
            backRight.setPower((y + x - turn) / max * SPEED);

            telemetry.addData("Drive mode (X)", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            telemetry.addData("Heading (Y to calibrate)", "%.1f", Math.toDegrees(heading));
            telemetry.update();
        }
    }
}
