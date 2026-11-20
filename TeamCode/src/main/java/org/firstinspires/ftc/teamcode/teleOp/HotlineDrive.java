package org.firstinspires.ftc.teamcode.teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.PanelsGamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * "Hotline Miami" drive:
 *   - Left stick  = field-centric translation
 *   - Right stick = point it where you want the robot to FACE (absolute heading)
 *   - Release right stick = robot holds its last heading
 *   - Options/Share = reset field heading
 *   - Left bumper = slow mode
 *
 * All tuning values are editable live in Panels (Configurables tab).
 * Gamepad input comes from the Driver Hub AND the Panels browser gamepad.
 */
@Configurable
@TeleOp(name = "Hotline Drive", group = "Drive")
public class HotlineDrive extends LinearOpMode {

    // ---- Tuning (public static, NOT final -> editable in Panels) ----
    public static double kP = 1.6;
    public static double kD = 0.08;
    public static double MAX_TURN = 0.8;
    public static double kS = 0.06;                 // min turn power to beat friction
    public static double AIM_ENGAGE = 0.7;          // stick must be pushed this far to aim
    public static double AIM_RELEASE = 0.4;         // below this = released
    public static double RELEASE_LOOKBACK_MS = 80;  // on release, use the angle from this long ago
    public static double HEADING_TOLERANCE_DEG = 1.0;
    public static double STRAFE_MULT = 1.1;
    public static double SLOW_MULT = 0.4;
    public static boolean USE_PANELS_GAMEPAD = true;

    private DcMotor fl, fr, bl, br;
    private IMU imu;

    private boolean aiming = false;
    private final java.util.ArrayDeque<double[]> history = new java.util.ArrayDeque<>();

    @Override
    public void runOpMode() {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        fl = hardwareMap.get(DcMotor.class, "frontLeft");
        fr = hardwareMap.get(DcMotor.class, "frontRight");
        bl = hardwareMap.get(DcMotor.class, "rearLeft");
        br = hardwareMap.get(DcMotor.class, "rearRight");

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        imu.resetYaw();

        double targetHeading = 0.0;

        waitForStart();

        while (opModeIsActive()) {
            // Merge Driver Hub gamepad1 with Panels' virtual gamepad 1 (every loop)
            Gamepad gp = USE_PANELS_GAMEPAD
                    ? PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1)
                    : gamepad1;

            if (gp.options || gp.share) {
                imu.resetYaw();
                targetHeading = 0.0;
            }

            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double angVel = imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;

            // ---- Aim ----
            double ax = gp.right_stick_x;
            double ay = gp.right_stick_y;
            double mag = Math.hypot(ax, ay);
            long now = System.nanoTime();

            if (mag > AIM_ENGAGE) {
                aiming = true;
                double stickAngle = Math.atan2(-ax, -ay); // up = 0, left = +90°
                targetHeading = stickAngle;
                history.addLast(new double[]{now, stickAngle});
                // keep only ~0.5 s of samples
                while (!history.isEmpty() && now - history.peekFirst()[0] > 500e6) {
                    history.removeFirst();
                }
            } else if (aiming && mag < AIM_RELEASE) {
                // Released: the last samples are polluted by the stick springing back,
                // so take the angle from RELEASE_LOOKBACK_MS ago instead.
                double cutoff = now - RELEASE_LOOKBACK_MS * 1e6;
                double[] pick = null;
                for (double[] s : history) {
                    if (s[0] <= cutoff) pick = s; else break;
                }
                if (pick == null && !history.isEmpty()) pick = history.peekFirst();
                if (pick != null) targetHeading = pick[1];
                history.clear();
                aiming = false;
            }
            // between AIM_RELEASE and AIM_ENGAGE: hold the current target (hysteresis)

            double error = angleWrap(targetHeading - heading);
            double turn = 0.0;
            if (Math.abs(error) > Math.toRadians(HEADING_TOLERANCE_DEG)) {
                turn = kP * error - kD * angVel + Math.signum(error) * kS;
                turn = Range.clip(turn, -MAX_TURN, MAX_TURN);
            }

            // ---- Move (field-centric) ----
            double y = -gp.left_stick_y;
            double x = gp.left_stick_x;

            double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
            double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);
            rotX *= STRAFE_MULT;

            double speed = gp.left_bumper ? SLOW_MULT : 1.0;
            rotX *= speed;
            rotY *= speed;

            double flP = rotY + rotX - turn;
            double blP = rotY - rotX - turn;
            double frP = rotY - rotX + turn;
            double brP = rotY + rotX + turn;

            double max = Math.max(1.0, Math.max(
                    Math.max(Math.abs(flP), Math.abs(blP)),
                    Math.max(Math.abs(frP), Math.abs(brP))));

            fl.setPower(flP / max);
            bl.setPower(blP / max);
            fr.setPower(frP / max);
            br.setPower(brP / max);

            panels.debug("Heading: " + String.format("%.1f°", Math.toDegrees(heading)));
            panels.debug("Target: " + String.format("%.1f°", Math.toDegrees(targetHeading)));
            panels.debug("Error: " + String.format("%.1f°", Math.toDegrees(error)));
            panels.debug("Stick: " + String.format("x=%.2f y=%.2f mag=%.2f", ax, ay, mag));
            panels.debug("Aiming: " + aiming);
            panels.debug("Turn power: " + String.format("%.3f", turn));
            panels.debug("AngVel: " + String.format("%.1f°/s", Math.toDegrees(angVel)));            panels.update(telemetry); // also sends to Driver Hub
        }
    }

    private static double angleWrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}