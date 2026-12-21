/*
 * ============================================================================
 * FTC TEAM CODE - BIOBUZZ AUTONOMOUS PROGRAM (TARGET & RPM FIXED EDITION)
 * ============================================================================
 * OpMode Name: "BioBuzzAuto"
 * Target Game: FIRST Tech Challenge - BIOBUZZ
 * Architecture: Non-IMU Encoder Dead-Reckoning, Pre-Start Menus, Hybrid 
 *               Power+Velocity Flywheel, -45° Target Aiming, and FeedGate.
 * ============================================================================
 */
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.robot.Robot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@Autonomous(name = "BioBuzzAuto", group = "BIOBUZZ")
public class elliotauto extends LinearOpMode {

    // =========================================================================
    // CONSTANTS & FIELD METRICS
    // =========================================================================
    public static final double LAUNCH_TARGET_TPS       = 2800.0;
    public static final double LAUNCH_MIN_TPS          = 2500.0;
    public static final double INTAKE_POWER            = 1.0;
    public static final double FEED_POWER              = 0.8;

    private static final double COUNTS_PER_MOTOR_REV   = 537.7;  
    private static final double DRIVE_GEAR_REDUCTION   = 1.0;     
    private static final double WHEEL_DIAMETER_INCHES  = 3.77953; 
    private static final double COUNTS_PER_INCH        = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
                                                             (WHEEL_DIAMETER_INCHES * Math.PI);
    
    // Tune this value if turns slightly overshoot (decrease) or undershoot (increase)
    private static final double ROBOT_TRACK_WIDTH      = 14.5;    
    private static final double COUNTS_PER_DEGREE      = (ROBOT_TRACK_WIDTH * Math.PI * COUNTS_PER_INCH) / 360.0;

    // Field Navigation & Aiming Targets
    private static final double DISTANCE_TO_HIVE       = 54.0; 
    private static final double UNIFIED_AIM_DEGREES    = -45.0; // Corrected from -90.0 to align with the blue target zone
    private static final double DISTANCE_TO_INTAKE     = 30.0; 
    private static final double BACKUP_DISTANCE        = 12.0; 
    private static final double PARK_DISTANCE          = 42.0; 
    private static final int    LAUNCH_DURATION_MS     = 2500;

    // =========================================================================
    // CONFIGURATION & STATE VARIABLES
    // =========================================================================
    private Robot r;
    private ElapsedTime matchTimer = null;
    private ElapsedTime stateTimer = null;

    public enum AllianceColor { RED, BLUE }
    public enum StartPosition { NEAR_HIVE, FAR_PARK }

    private AllianceColor currentAlliance = AllianceColor.RED;
    private StartPosition startPosition   = StartPosition.NEAR_HIVE;

    @Override
    public void runOpMode() {
        r = Robot.init(hardwareMap);

        while (!isStarted() && !isStopRequested()) {
            handlePreStartConfiguration();
            idle();
        }

        matchTimer = new ElapsedTime();
        stateTimer = new ElapsedTime();
        matchTimer.reset();
        stateTimer.reset();

        waitForStart();
        if (isStopRequested()) {
            r.stopAll();
            return;
        }

        try {
            // --- CYCLE 1: Drive to Hive, Aim at Target (-45°), and Score First Pollen ---
            encoderDrive(0.60, DISTANCE_TO_HIVE, 5.0);
            encoderTurn(0.35, UNIFIED_AIM_DEGREES, 3.5);
            launchPollenIntoHive(LAUNCH_DURATION_MS);

            // --- CYCLE 2: Return to Field Axis & Intake Second Pollen ---
            encoderTurn(0.35, -UNIFIED_AIM_DEGREES, 3.5); 
            r.intakePower(INTAKE_POWER);
            encoderDrive(0.50, DISTANCE_TO_INTAKE, 3.5); 
            sleep(1000); 
            r.intakePower(0.0);

            // Return to Hive, Aim at Target (-45°), and Score Second Pollen
            encoderDrive(0.60, -DISTANCE_TO_INTAKE, 3.5);
            encoderTurn(0.35, UNIFIED_AIM_DEGREES, 3.5);
            launchPollenIntoHive(LAUNCH_DURATION_MS);

            // --- PARK ---
            encoderDrive(0.50, -BACKUP_DISTANCE, 3.0);
            encoderTurn(0.35, -UNIFIED_AIM_DEGREES, 3.5);
            encoderDrive(0.60, PARK_DISTANCE, 4.5);

            r.stopAll();
            while (opModeIsActive()) {
                telemetry.addData("Status", "Autonomous Complete & Parked Securely.");
                telemetry.addData("Match Runtime", "%.2f s", matchTimer.seconds());
                telemetry.update();
                sleep(50);
            }

        } finally {
            r.stopAll();
        }
    }

    private void handlePreStartConfiguration() {
        if (gamepad1.x) {
            currentAlliance = AllianceColor.BLUE;
        } else if (gamepad1.b) {
            currentAlliance = AllianceColor.RED;
        }

        if (gamepad1.dpad_up) {
            startPosition = StartPosition.NEAR_HIVE;
        } else if (gamepad1.dpad_down) {
            startPosition = StartPosition.FAR_PARK;
        }

        telemetry.addData("=== BIOBUZZ AUTO CONFIG ===", "READY");
        telemetry.addData("Alliance (Gamepad X/B)", currentAlliance.toString());
        telemetry.addData("Start Pos (Dpad Up/Down)", startPosition.toString());
        telemetry.addData("Drive Architecture", r.driveKind);
        telemetry.addData("Battery Voltage", r.voltageSensor != null ? String.format(Locale.US, "%.2fV", r.voltageSensor.getVoltage()) : "N/A");
        telemetry.addData("Launcher Status", r.launcher != null ? "Connected" : "Missing");
        telemetry.addLine("Press PLAY to begin autonomous routine.");
        telemetry.update();
    }

    private void encoderDrive(double power, double inches, double timeoutS) {
        double startLeft = r.leftTicks();
        double startRight = r.rightTicks();
        double targetTicks = Math.abs(inches) * COUNTS_PER_INCH;
        double dir = Math.signum(inches);
        
        ElapsedTime timeout = new ElapsedTime();
        ElapsedTime stallTimer = new ElapsedTime();
        double lastMoved = 0;

        while (opModeIsActive() && timeout.seconds() < timeoutS) {
            double movedLeft = Math.abs(r.leftTicks() - startLeft);
            double movedRight = Math.abs(r.rightTicks() - startRight);
            double avgMoved = (movedLeft + movedRight) / 2.0;

            if (avgMoved >= targetTicks) {
                break;
            }

            if (Math.abs(avgMoved - lastMoved) > 5.0) {
                stallTimer.reset();
                lastMoved = avgMoved;
            } else if (stallTimer.seconds() > 0.6 && Math.abs(power) > 0.1) {
                telemetry.addData("STALL WARNING", "Encoders not responding! Aborting step.");
                telemetry.update();
                break;
            }

            double scaledPower = r.applyVoltageCompensation(power);
            double encoderDiff = (movedLeft - movedRight) * 0.0005;
            double leftOut = (scaledPower - encoderDiff) * dir;
            double rightOut = (scaledPower + encoderDiff) * dir;

            r.setDrive(leftOut, rightOut);
            sleep(25);
        }
        r.setDrive(0, 0);
        sleep(200);
    }

    private void encoderTurn(double power, double degrees, double timeoutS) {
        double startLeft = r.leftTicks();
        double startRight = r.rightTicks();
        double targetTicks = Math.abs(degrees) * COUNTS_PER_DEGREE;
        double dir = Math.signum(degrees);
        ElapsedTime timeout = new ElapsedTime();

        while (opModeIsActive() && timeout.seconds() < timeoutS) {
            double movedLeft = Math.abs(r.leftTicks() - startLeft);
            double movedRight = Math.abs(r.rightTicks() - startRight);
            double avgTurnMoved = (movedLeft + movedRight) / 2.0;

            if (avgTurnMoved >= targetTicks) {
                break;
            }

            double scaledPower = r.applyVoltageCompensation(power);
            r.setDrive(scaledPower * dir, -scaledPower * dir);
            sleep(25);
        }
        r.setDrive(0, 0);
        sleep(200);
    }

    private void launchPollenIntoHive(int durationMs) {
        ElapsedTime shootTimer = new ElapsedTime();

        // Command both velocity and power so simulator registers RPM and spins up
        r.launcherTps(LAUNCH_TARGET_TPS);
        r.intakePower(INTAKE_POWER * 0.5);
        sleep(800);

        while (opModeIsActive() && shootTimer.milliseconds() < durationMs) {
            r.windmill(FEED_POWER);

            telemetry.addData("Launching Pollen", "Time: %.1f / %.1f s", shootTimer.seconds(), (durationMs / 1000.0));
            telemetry.addData("Flywheel TPS", "%.0f", r.launcherVelocity());
            telemetry.update();
            sleep(25);
        }

        r.windmill(0);
        r.intakePower(0);
        r.launcherTps(0);
    }

    // =========================================================================
    // NESTED FEED GATE UTILITY
    // =========================================================================
    public static class FeedGate {
        private final double minTps;
        private final double targetTps;
        private double lastSpeed = 0;
        public int shots = 0;
        private boolean dipping = false;

        public FeedGate(double min, double target) {
            this.minTps = min;
            this.targetTps = target;
        }

        public boolean update(double currentVelocity, double time) {
            lastSpeed = currentVelocity;
            if (currentVelocity < minTps && !dipping) {
                dipping = true;
                shots++;
            } else if (currentVelocity > targetTps - 100) {
                dipping = false;
            }
            return currentVelocity >= minTps;
        }

        public double speed() {
            return lastSpeed;
        }
    }

    // =========================================================================
    // ROBOT HARDWARE WRAPPER CLASS
    // =========================================================================
    public static class Robot {
        public HardwareMap hwMap;
        public String driveKind = "Encoder-Only (No IMU)";
        public List<String> notes = new ArrayList<>();

        public DcMotorEx frontLeft, frontRight, backLeft, backRight;
        public DcMotorEx launcher, windmill, intake, leftIntake, rightIntake;
        public Servo cornerServo1, cornerServo2;
        public IMU imu;
        public VoltageSensor voltageSensor = null;

        public double ticksPerInch = COUNTS_PER_INCH;

        public static Robot init(HardwareMap hwMap) {
            Robot r = new Robot();
            r.hwMap = hwMap;

            try {
                r.frontLeft = hwMap.get(DcMotorEx.class, "frontLeft");
                r.frontRight = hwMap.get(DcMotorEx.class, "frontRight");
                r.backLeft = hwMap.get(DcMotorEx.class, "backLeft");
                r.backRight = hwMap.get(DcMotorEx.class, "backRight");

                r.frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
                r.backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
                r.frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
                r.backRight.setDirection(DcMotorSimple.Direction.FORWARD);

                r.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                r.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                r.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            } catch (Exception e) {
                r.notes.add("Warning: Drivetrain motor mapping incomplete.");
            }

            try {
                r.launcher = hwMap.get(DcMotorEx.class, "launcher");
                r.launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            } catch (Exception e) {
                r.notes.add("Launcher motor not found.");
            }

            try {
                r.windmill = hwMap.get(DcMotorEx.class, "windmill");
            } catch (Exception e) {
                r.notes.add("Windmill motor not found.");
            }

            try { r.intake = hwMap.get(DcMotorEx.class, "intake"); } catch (Exception ignored) {}
            try { r.leftIntake = hwMap.get(DcMotorEx.class, "leftIntake"); } catch (Exception ignored) {}
            try { r.rightIntake = hwMap.get(DcMotorEx.class, "rightIntake"); } catch (Exception ignored) {}
            
            try { 
                r.cornerServo1 = hwMap.get(Servo.class, "cornerServo"); 
                r.cornerServo1.setPosition(0.0); 
            } catch (Exception ignored) {}
            
            try { 
                r.cornerServo2 = hwMap.get(Servo.class, "cornerServo2"); 
                r.cornerServo2.setPosition(0.0); 
            } catch (Exception ignored) {}

            try {
                r.imu = hwMap.get(IMU.class, "imu");
                r.imu.initialize(new IMU.Parameters(new com.qualcomm.hardware.rev.RevHubOrientationOnRobot(
                        com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            } catch (Exception e) {
                r.notes.add("IMU missing or uninitialized.");
            }

            try {
                if (hwMap.voltageSensor.iterator().hasNext()) {
                    r.voltageSensor = hwMap.voltageSensor.iterator().next();
                }
            } catch (Exception ignored) {}

            return r;
        }

        public void setDrive(double leftPower, double rightPower) {
            if (frontLeft != null && backLeft != null) {
                frontLeft.setPower(leftPower);
                backLeft.setPower(leftPower);
            }
            if (frontRight != null && backRight != null) {
                frontRight.setPower(rightPower);
                backRight.setPower(rightPower);
            }
        }

        public void setMode(DcMotor.RunMode mode) {
            if (frontLeft != null) frontLeft.setMode(mode);
            if (frontRight != null) frontRight.setMode(mode);
            if (backLeft != null) backLeft.setMode(mode);
            if (backRight != null) backRight.setMode(mode);
        }

        public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
            if (frontLeft != null) frontLeft.setZeroPowerBehavior(behavior);
            if (frontRight != null) frontRight.setZeroPowerBehavior(behavior);
            if (backLeft != null) backLeft.setZeroPowerBehavior(behavior);
            if (backRight != null) backRight.setZeroPowerBehavior(behavior);
        }

        public void stopAll() {
            setDrive(0, 0);
            if (launcher != null) {
                launcher.setVelocity(0);
                launcher.setPower(0);
            }
            if (windmill != null) windmill.setPower(0);
            if (intake != null) intake.setPower(0);
            if (leftIntake != null) leftIntake.setPower(0);
            if (rightIntake != null) rightIntake.setPower(0);
        }

        public double leftTicks() {
            return frontLeft != null ? frontLeft.getCurrentPosition() : 0;
        }

        public double rightTicks() {
            return frontRight != null ? frontRight.getCurrentPosition() : 0;
        }

        public void resetHeading() {
            if (imu != null) {
                imu.resetYaw();
            }
        }

        public double headingDeg() {
            if (imu != null) {
                try {
                    YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
                    return angles.getYaw(AngleUnit.DEGREES);
                } catch (Exception ignored) {}
            }
            return ((leftTicks() - rightTicks()) / ticksPerInch) * (360.0 / (14.5 * Math.PI));
        }

        public void intakePower(double p) {
            if (intake != null) intake.setPower(p);
            if (leftIntake != null) leftIntake.setPower(p);
            if (rightIntake != null) rightIntake.setPower(p);
        }

        public void cornerServos(double pos) {
            if (cornerServo1 != null) cornerServo1.setPosition(pos);
            if (cornerServo2 != null) cornerServo2.setPosition(pos);
        }

        public void windmill(double p) {
            if (windmill != null) windmill.setPower(p);
        }

        public void launcherTps(double tps) {
            if (launcher != null) {
                if (tps > 0) {
                    // Hybrid velocity + power command so simulator registers active RPM
                    launcher.setPower(1.0);
                    launcher.setVelocity(tps);
                } else {
                    launcher.setVelocity(0);
                    launcher.setPower(0);
                }
            }
        }

        public double launcherVelocity() {
            return launcher != null ? launcher.getVelocity() : 0;
        }

        public double applyVoltageCompensation(double targetPower) {
            if (voltageSensor != null) {
                double currentVoltage = voltageSensor.getVoltage();
                if (currentVoltage > 0.0) {
                    double nominalVoltage = 13.0;
                    return Range.clip(targetPower * (nominalVoltage / currentVoltage), -1.0, 1.0);
                }
            }
            return targetPower;
        }
    }
}