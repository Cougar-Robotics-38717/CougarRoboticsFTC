package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Drive, intake, turret and launch servo in one TeleOp, all on gamepad 1.
 *
 * Left stick:  drive and strafe
 * Right stick: turn
 * Left bumper: toggle precision (slow) mode
 * A (hold):    run intake
 * B (press):   toggle turret on/off
 * X (press):   toggle field-centric / robot-centric driving
 * Y (press):   calibrate heading (point the robot's front away from the driver first)
 * Right bumper: toggle launch servo up/down
 * D-pad:       tune the launch servo (up/down = big steps, right/left = small steps)
 *
 * Field-centric: pushing the stick away from you always drives away from you.
 * Robot-centric: pushing the stick away from you drives toward the robot's front.
 */
@TeleOp(name = "Cougar TeleOp")
public class CougarTeleOp extends LinearOpMode {

    private static final double NORMAL_SPEED = 0.70;
    private static final double PRECISION_SPEED = 0.35;
    private static final double INTAKE_POWER = 1.0;

    // How fast the turret spins, from 0 to 1.0. Starts slow on purpose.
    // Make it negative to spin the other way.
    private static final double TURRET_POWER = 0.3;

    // Launch servo positions, from 0 to 1.0. These are placeholders: tune them with the
    // d-pad, then copy the numbers shown on the Driver Station here.
    private static final double LAUNCH_SERVO_DOWN = 0.50;
    private static final double LAUNCH_SERVO_UP = 0.60;
    private static final double SERVO_BIG_STEP = 0.05;
    private static final double SERVO_SMALL_STEP = 0.01;

    // Which drive mode TeleOp starts in. X switches it while driving.
    private static final boolean START_FIELD_CENTRIC = true;

    // Extra sideways power in field-centric mode, because mecanum wheels strafe slower.
    private static final double STRAFE_CORRECTION = 1.1;

    // How the Control Hub is mounted: vertical, USB ports up, logo toward the robot's right side.
    private static final RevHubOrientationOnRobot HUB_ORIENTATION = new RevHubOrientationOnRobot(
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
            RevHubOrientationOnRobot.UsbFacingDirection.UP);

    @Override
    public void runOpMode() {

        // These names must match the robot configuration on the Driver Station.
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "backRight");

        // Optional, so the robot can still drive with only the Control Hub attached.
        DcMotor intake = hardwareMap.tryGet(DcMotor.class, "intake");
        DcMotor turret = hardwareMap.tryGet(DcMotor.class, "turret");

        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (turret != null) {
            turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Optional, so the robot can still drive if the servo is not configured yet.
        Servo launchServo = hardwareMap.tryGet(Servo.class, "launchServo");

        // Without a working IMU the robot can still be driven robot-centric.
        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        boolean imuReady = imu != null && imu.initialize(new IMU.Parameters(HUB_ORIENTATION));

        boolean fieldCentric = imuReady && START_FIELD_CENTRIC;
        boolean precisionMode = false;
        boolean turretOn = false;
        boolean previousLB = false;
        boolean previousB = false;
        boolean previousX = false;
        boolean previousY = false;
        boolean previousRB = false;
        boolean previousDpad = false;

        double servoDown = LAUNCH_SERVO_DOWN;
        double servoUp = LAUNCH_SERVO_UP;
        boolean launchServoUp = false;
        boolean launchServoMoved = false; // stays still until a servo button is pressed

        telemetry.addData("Status", "Initialized");
        telemetry.addData("IMU", imuReady ? "Ready" : "NOT WORKING - robot-centric only");
        telemetry.addData("Launch servo", launchServo != null ? "Ready" : "NOT FOUND");
        telemetry.addLine("Point the robot's front away from the driver before pressing Play.");
        telemetry.update();

        waitForStart();

        if (imuReady) {
            imu.resetYaw();
        }

        while (opModeIsActive()) {

            // Toggles only switch at the moment the button goes down.
            boolean currentLB = gamepad1.left_bumper;
            if (currentLB && !previousLB) {
                precisionMode = !precisionMode;
            }
            previousLB = currentLB;

            boolean currentB = gamepad1.b;
            if (currentB && !previousB) {
                turretOn = !turretOn;
            }
            previousB = currentB;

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

            boolean currentRB = gamepad1.right_bumper;
            if (currentRB && !previousRB) {
                launchServoUp = !launchServoUp;
                launchServoMoved = true;
            }
            previousRB = currentRB;

            // Each d-pad press adjusts whichever position (up or down) the servo is in now.
            double servoStep = 0;
            if (gamepad1.dpad_up) servoStep = SERVO_BIG_STEP;
            else if (gamepad1.dpad_down) servoStep = -SERVO_BIG_STEP;
            else if (gamepad1.dpad_right) servoStep = SERVO_SMALL_STEP;
            else if (gamepad1.dpad_left) servoStep = -SERVO_SMALL_STEP;

            boolean currentDpad = servoStep != 0;
            if (currentDpad && !previousDpad) {
                if (launchServoUp) {
                    servoUp = Range.clip(servoUp + servoStep, 0.0, 1.0);
                } else {
                    servoDown = Range.clip(servoDown + servoStep, 0.0, 1.0);
                }
                launchServoMoved = true;
            }
            previousDpad = currentDpad;

            // Drive
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

            // Heading is 0 facing away from the driver and goes up as the robot turns left.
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

            double frontLeftPower = y + x + turn;
            double backLeftPower = y - x + turn;
            double frontRightPower = y - x - turn;
            double backRightPower = y + x - turn;

            // Scale all wheels together so none goes over full power.
            double max = Math.max(1.0, Math.max(
                    Math.max(Math.abs(frontLeftPower), Math.abs(backLeftPower)),
                    Math.max(Math.abs(frontRightPower), Math.abs(backRightPower))
            ));
            double speed = precisionMode ? PRECISION_SPEED : NORMAL_SPEED;

            frontLeft.setPower((frontLeftPower / max) * speed);
            backLeft.setPower((backLeftPower / max) * speed);
            frontRight.setPower((frontRightPower / max) * speed);
            backRight.setPower((backRightPower / max) * speed);

            // Intake and turret
            if (intake != null) {
                intake.setPower(gamepad1.a ? INTAKE_POWER : 0);
            }
            if (turret != null) {
                turret.setPower(turretOn ? TURRET_POWER : 0);
            }

            // Launch servo
            if (launchServo != null && launchServoMoved) {
                launchServo.setPosition(launchServoUp ? servoUp : servoDown);
            }

            telemetry.addData("Drive mode (X)", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            if (imuReady) {
                telemetry.addData("Heading (Y to calibrate)", "%.1f", Math.toDegrees(heading));
            } else {
                telemetry.addData("WARNING", "IMU not working - robot-centric only");
            }
            telemetry.addData("Speed", precisionMode ? "PRECISION" : "NORMAL");
            telemetry.addData("Intake", intake == null ? "NOT FOUND" : gamepad1.a ? "ON" : "OFF");
            telemetry.addData("Turret", turret == null ? "NOT FOUND" : turretOn ? "ON" : "OFF");
            if (launchServo == null) {
                telemetry.addData("Launch servo", "NOT FOUND - add \"launchServo\" to the configuration");
            } else {
                telemetry.addData("Launch servo (RB)",
                        !launchServoMoved ? "not moved yet" : launchServoUp ? "UP" : "DOWN");
                telemetry.addData("Servo positions (D-pad)", "down %.2f, up %.2f", servoDown, servoUp);
            }
            telemetry.update();
        }
    }
}
