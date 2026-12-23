package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * BIOBUZZ autonomous. Shows on the Driver Station as "BioBuzzAuto".
 *
 * 1. Drive to the hive, turn to aim, launch the first pollen.
 * 2. Turn back, drive forward to intake a second pollen, return and launch it.
 * 3. Back up, straighten out and park.
 *
 * Distances and turns are measured with the drive motor encoders only (no IMU).
 * The routine is the same for both alliances.
 */
@Autonomous(name = "BioBuzzAuto", group = "BIOBUZZ")
public class elliotauto extends LinearOpMode {

    // Launcher and intake
    private static final double LAUNCH_TARGET_TPS = 2800.0; // encoder ticks per second
    private static final int LAUNCH_SPIN_UP_MS = 800;
    private static final int LAUNCH_DURATION_MS = 2500;     // includes the spin-up time
    private static final double INTAKE_POWER = 1.0;
    private static final double FEED_POWER = 0.8;

    // Drivetrain measurements
    private static final double COUNTS_PER_MOTOR_REV = 537.7;
    private static final double DRIVE_GEAR_REDUCTION = 1.0;
    private static final double WHEEL_DIAMETER_INCHES = 3.77953;
    private static final double COUNTS_PER_INCH =
            (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI);

    // Tune this if turns are off: decrease if they overshoot, increase if they undershoot.
    private static final double ROBOT_TRACK_WIDTH = 14.5;
    private static final double COUNTS_PER_DEGREE =
            (ROBOT_TRACK_WIDTH * Math.PI * COUNTS_PER_INCH) / 360.0;

    // Battery voltage the drive powers were chosen for
    private static final double NOMINAL_VOLTAGE = 13.0;

    // Field distances (inches) and aiming angle (negative turns left)
    private static final double DISTANCE_TO_HIVE = 54.0;
    private static final double AIM_DEGREES = -45.0;
    private static final double DISTANCE_TO_INTAKE = 30.0;
    private static final double BACKUP_DISTANCE = 12.0;
    private static final double PARK_DISTANCE = 42.0;

    private Robot robot;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        while (opModeInInit()) {
            showInitTelemetry();
            idle();
        }

        waitForStart();
        if (isStopRequested()) {
            robot.stopAll();
            return;
        }

        ElapsedTime matchTimer = new ElapsedTime();

        try {
            // Score the first pollen
            encoderDrive(0.60, DISTANCE_TO_HIVE, 5.0);
            encoderTurn(0.35, AIM_DEGREES, 3.5);
            launchPollen();

            // Pick up a second pollen
            encoderTurn(0.35, -AIM_DEGREES, 3.5);
            robot.setIntakePower(INTAKE_POWER);
            encoderDrive(0.50, DISTANCE_TO_INTAKE, 3.5);
            sleep(1000);
            robot.setIntakePower(0);

            // Return and score it
            encoderDrive(0.60, -DISTANCE_TO_INTAKE, 3.5);
            encoderTurn(0.35, AIM_DEGREES, 3.5);
            launchPollen();

            // Park
            encoderDrive(0.50, -BACKUP_DISTANCE, 3.0);
            encoderTurn(0.35, -AIM_DEGREES, 3.5);
            encoderDrive(0.60, PARK_DISTANCE, 4.5);

            robot.stopAll();
            while (opModeIsActive()) {
                telemetry.addData("Status", "Autonomous complete");
                telemetry.addData("Match Runtime", "%.2f s", matchTimer.seconds());
                telemetry.update();
                sleep(50);
            }
        } finally {
            robot.stopAll();
        }
    }

    private void showInitTelemetry() {
        telemetry.addData("Status", robot.warnings.isEmpty() ? "Ready" : "CHECK HARDWARE");
        for (String warning : robot.warnings) {
            telemetry.addData("WARNING", warning);
        }
        telemetry.addData("Battery Voltage", robot.voltageSensor != null
                ? String.format(Locale.US, "%.2fV", robot.voltageSensor.getVoltage())
                : "N/A");
        telemetry.addLine("Press PLAY to begin autonomous routine.");
        telemetry.update();
    }

    /** Drives straight. Negative inches drives backward. Gives up on timeout or stall. */
    private void encoderDrive(double power, double inches, double timeoutS) {
        double startLeft = robot.leftTicks();
        double startRight = robot.rightTicks();
        double targetTicks = Math.abs(inches) * COUNTS_PER_INCH;
        double dir = Math.signum(inches);

        ElapsedTime timeout = new ElapsedTime();
        ElapsedTime stallTimer = new ElapsedTime();
        double lastMoved = 0;

        while (opModeIsActive() && timeout.seconds() < timeoutS) {
            double movedLeft = Math.abs(robot.leftTicks() - startLeft);
            double movedRight = Math.abs(robot.rightTicks() - startRight);
            double avgMoved = (movedLeft + movedRight) / 2.0;

            if (avgMoved >= targetTicks) {
                break;
            }

            if (Math.abs(avgMoved - lastMoved) > 5.0) {
                stallTimer.reset();
                lastMoved = avgMoved;
            } else if (stallTimer.seconds() > 0.6) {
                telemetry.addData("STALL WARNING", "Encoders not responding! Aborting step.");
                telemetry.update();
                break;
            }

            // Slow down whichever side is ahead to keep the robot straight.
            double scaledPower = robot.applyVoltageCompensation(power);
            double correction = (movedLeft - movedRight) * 0.0005;
            robot.setDrive((scaledPower - correction) * dir, (scaledPower + correction) * dir);
            sleep(25);
        }
        robot.setDrive(0, 0);
        sleep(200);
    }

    /** Turns in place. Positive degrees turns right, negative turns left. */
    private void encoderTurn(double power, double degrees, double timeoutS) {
        double startLeft = robot.leftTicks();
        double startRight = robot.rightTicks();
        double targetTicks = Math.abs(degrees) * COUNTS_PER_DEGREE;
        double dir = Math.signum(degrees);
        ElapsedTime timeout = new ElapsedTime();

        while (opModeIsActive() && timeout.seconds() < timeoutS) {
            double movedLeft = Math.abs(robot.leftTicks() - startLeft);
            double movedRight = Math.abs(robot.rightTicks() - startRight);

            if ((movedLeft + movedRight) / 2.0 >= targetTicks) {
                break;
            }

            double scaledPower = robot.applyVoltageCompensation(power);
            robot.setDrive(scaledPower * dir, -scaledPower * dir);
            sleep(25);
        }
        robot.setDrive(0, 0);
        sleep(200);
    }

    /** Spins up the launcher, then feeds pollen until LAUNCH_DURATION_MS is up. */
    private void launchPollen() {
        ElapsedTime shootTimer = new ElapsedTime();

        robot.setLauncherTps(LAUNCH_TARGET_TPS);
        robot.setIntakePower(INTAKE_POWER * 0.5);
        sleep(LAUNCH_SPIN_UP_MS);

        while (opModeIsActive() && shootTimer.milliseconds() < LAUNCH_DURATION_MS) {
            robot.setWindmillPower(FEED_POWER);

            telemetry.addData("Launching Pollen", "Time: %.1f / %.1f s",
                    shootTimer.seconds(), LAUNCH_DURATION_MS / 1000.0);
            telemetry.addData("Flywheel TPS", "%.0f", robot.launcherVelocity());
            telemetry.update();
            sleep(25);
        }

        robot.setWindmillPower(0);
        robot.setIntakePower(0);
        robot.setLauncherTps(0);
    }

    /**
     * The robot's hardware. The names here must match the robot configuration on the
     * Driver Station. Anything missing is skipped so the rest of the auto can still run.
     */
    private static class Robot {
        final List<String> warnings = new ArrayList<>();

        DcMotorEx frontLeft, frontRight, backLeft, backRight;
        DcMotorEx launcher, windmill, intake, leftIntake, rightIntake;
        VoltageSensor voltageSensor;

        Robot(HardwareMap hwMap) {
            try {
                frontLeft = hwMap.get(DcMotorEx.class, "frontLeft");
                frontRight = hwMap.get(DcMotorEx.class, "frontRight");
                backLeft = hwMap.get(DcMotorEx.class, "backLeft");
                backRight = hwMap.get(DcMotorEx.class, "backRight");

                // Keep these the same as in CougarTeleOp.
                frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
                backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
                frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
                backRight.setDirection(DcMotorSimple.Direction.FORWARD);

                for (DcMotorEx motor : new DcMotorEx[]{frontLeft, frontRight, backLeft, backRight}) {
                    motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                    motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                }
            } catch (Exception e) {
                warnings.add("Drive motor missing or not set up.");
            }

            try {
                launcher = hwMap.get(DcMotorEx.class, "launcher");
                launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            } catch (Exception e) {
                warnings.add("Launcher motor not found.");
            }

            windmill = hwMap.tryGet(DcMotorEx.class, "windmill");
            if (windmill == null) {
                warnings.add("Windmill motor not found.");
            }

            // The robot may have one intake motor or a left/right pair.
            intake = hwMap.tryGet(DcMotorEx.class, "intake");
            leftIntake = hwMap.tryGet(DcMotorEx.class, "leftIntake");
            rightIntake = hwMap.tryGet(DcMotorEx.class, "rightIntake");
            if (intake == null && leftIntake == null && rightIntake == null) {
                warnings.add("No intake motor found.");
            }

            // The corner servos only need to be held at their starting position.
            for (String name : new String[]{"cornerServo", "cornerServo2"}) {
                Servo servo = hwMap.tryGet(Servo.class, name);
                if (servo != null) {
                    servo.setPosition(0.0);
                }
            }

            if (hwMap.voltageSensor.iterator().hasNext()) {
                voltageSensor = hwMap.voltageSensor.iterator().next();
            }
        }

        void setDrive(double leftPower, double rightPower) {
            if (frontLeft != null && backLeft != null) {
                frontLeft.setPower(leftPower);
                backLeft.setPower(leftPower);
            }
            if (frontRight != null && backRight != null) {
                frontRight.setPower(rightPower);
                backRight.setPower(rightPower);
            }
        }

        double leftTicks() {
            return frontLeft != null ? frontLeft.getCurrentPosition() : 0;
        }

        double rightTicks() {
            return frontRight != null ? frontRight.getCurrentPosition() : 0;
        }

        void setIntakePower(double power) {
            if (intake != null) intake.setPower(power);
            if (leftIntake != null) leftIntake.setPower(power);
            if (rightIntake != null) rightIntake.setPower(power);
        }

        void setWindmillPower(double power) {
            if (windmill != null) windmill.setPower(power);
        }

        void setLauncherTps(double tps) {
            if (launcher == null) return;
            if (tps > 0) {
                // Set power as well as velocity so the simulator registers the RPM.
                launcher.setPower(1.0);
                launcher.setVelocity(tps);
            } else {
                launcher.setVelocity(0);
                launcher.setPower(0);
            }
        }

        double launcherVelocity() {
            return launcher != null ? launcher.getVelocity() : 0;
        }

        void stopAll() {
            setDrive(0, 0);
            setLauncherTps(0);
            setWindmillPower(0);
            setIntakePower(0);
        }

        /** Raises power on a low battery (and lowers it on a full one) for consistent speed. */
        double applyVoltageCompensation(double power) {
            double voltage = voltageSensor != null ? voltageSensor.getVoltage() : 0;
            if (voltage <= 0) return power;
            return Range.clip(power * (NOMINAL_VOLTAGE / voltage), -1.0, 1.0);
        }
    }
}
