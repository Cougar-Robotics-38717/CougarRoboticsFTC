package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Drive, intake and turret in one TeleOp, all on gamepad 1.
 *
 * Left stick:  drive and strafe
 * Right stick: turn
 * Left bumper: toggle precision (slow) mode
 * A (hold):    run intake
 * B (press):   toggle turret on/off
 */
@TeleOp(name = "Cougar TeleOp")
public class CougarTeleOp extends LinearOpMode {

    private static final double NORMAL_SPEED = 0.70;
    private static final double PRECISION_SPEED = 0.35;
    private static final double INTAKE_POWER = 1.0;

    // How fast the turret spins, from 0 to 1.0. Starts slow on purpose.
    // Make it negative to spin the other way.
    private static final double TURRET_POWER = 0.3;

    @Override
    public void runOpMode() {

        // These names must match the robot configuration on the Driver Station.
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "backRight");
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        DcMotor turret = hardwareMap.get(DcMotor.class, "turret");

        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        boolean precisionMode = false;
        boolean turretOn = false;
        boolean previousLB = false;
        boolean previousB = false;

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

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

            // Drive
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double turn = gamepad1.right_stick_x;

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
            intake.setPower(gamepad1.a ? INTAKE_POWER : 0);
            turret.setPower(turretOn ? TURRET_POWER : 0);

            telemetry.addData("Drive mode", precisionMode ? "PRECISION" : "NORMAL");
            telemetry.addData("Intake", gamepad1.a ? "ON" : "OFF");
            telemetry.addData("Turret", turretOn ? "ON" : "OFF");
            telemetry.update();
        }
    }
}
