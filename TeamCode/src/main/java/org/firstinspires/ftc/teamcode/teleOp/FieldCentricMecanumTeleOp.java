package org.firstinspires.ftc.teamcode.teleOp;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class FieldCentricMecanumTeleOp extends LinearOpMode {

    private double alpha = 0;
    private double deadzone = 0.25;
    private double currentAngle = 0;

    public static double p = 0;
    public static double i = 0;
    public static double d = 0;
    public static double f = 0;
    public static double maxIntegral = 1;
    private double integralSum = 0;

    private double lastError;

    private ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        // Declare our motors
        // Make sure your ID's match your configuration
        DcMotor frontLeftMotor = hardwareMap.dcMotor.get("frontLeftMotor");
        DcMotor backLeftMotor = hardwareMap.dcMotor.get("backLeftMotor");
        DcMotor frontRightMotor = hardwareMap.dcMotor.get("frontRightMotor");
        DcMotor backRightMotor = hardwareMap.dcMotor.get("backRightMotor");

        // Reverse the right side motors. This may be wrong for your setup.
        // If your robot moves backwards when commanded to go forwards,
        // reverse the left side instead.
        // See the note about this earlier on this page.
        frontRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backRightMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // Retrieve the IMU from the hardware map
        IMU imu = hardwareMap.get(IMU.class, "imu");
        // Adjust the orientation parameters to match your robot
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        // Without this, the REV Hub's orientation is assumed to be logo up / USB forward
        imu.initialize(parameters);

        waitForStart();
        timer.reset();

        if (isStopRequested()) return;

        while (opModeIsActive()) {
            while (opModeIsActive()) {
                // ---- Input ----
                double y = -gamepad1.left_stick_y;   // forward +
                double x = gamepad1.left_stick_x;    // right +
                double rx = -gamepad1.right_stick_x;
                double ry = -gamepad1.right_stick_y;

                // Only update the target while the stick is pushed far enough
                if (Math.hypot(rx, ry) > deadzone) {
                    alpha = Math.atan2(rx, ry);      // up = 0, left = +90° (matches IMU yaw)
                }

                if (gamepad1.options) {
                    imu.resetYaw();
                    alpha = 0;                       // face the new "forward"
                }

                // ---- Sensors (read once) ----
                currentAngle = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
                double angVel = imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;

                // ---- Heading controller (called ONCE) ----
                double turn = clamp(PIDF(angVel), -1, 1);

                // ---- Field-centric translation ----
                double rotX = x * Math.cos(-currentAngle) - y * Math.sin(-currentAngle);
                double rotY = x * Math.sin(-currentAngle) + y * Math.cos(-currentAngle);

                // ---- Mecanum mixing (+turn = counter-clockwise) ----
                double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(turn), 1);
                double frontLeftPower  = (rotY + rotX - turn) / denominator;
                double backLeftPower   = (rotY - rotX - turn) / denominator;
                double frontRightPower = (rotY - rotX + turn) / denominator;
                double backRightPower  = (rotY + rotX + turn) / denominator;

                frontLeftMotor.setPower(frontLeftPower);
                backLeftMotor.setPower(backLeftPower);
                frontRightMotor.setPower(frontRightPower);
                backRightMotor.setPower(backRightPower);

                telemetry.addData("Target", Math.toDegrees(alpha));
                telemetry.addData("Heading", Math.toDegrees(currentAngle));
                telemetry.addData("Turn", turn);
                telemetry.update();
            }
        }
    }

    public double PIDF(double angVel) {
        double error = alpha - currentAngle;
        while (error > Math.PI)  error -= 2 * Math.PI;
        while (error < -Math.PI) error += 2 * Math.PI;

        double dt = timer.seconds();
        timer.reset();

        double iTerm = 0;
        if (i != 0) {
            integralSum += error * dt;
            integralSum = clamp(integralSum, -maxIntegral / i, maxIntegral / i);
            iTerm = i * integralSum;
        }

        return p * error + iTerm - d * angVel + f * Math.signum(error);
    }

    public double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }
}