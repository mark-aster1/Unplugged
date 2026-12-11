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
 *       (snaps to 0/90/180/270 if within SNAP_DEG on release)
 *   - Options/Share = reset field heading (right stick ignored until released)
 *   - Left bumper = slow mode
 *
 * All tuning values are editable live in Panels (Configurables tab).
 * Gamepad input comes from the Driver Hub AND the Panels browser gamepad.
 */
@Configurable
@TeleOp(name = "Hotline Drive", group = "Drive")
public class HotlineDrive extends LinearOpMode {

    // ---- Tuning (public static, NOT final -> editable in Panels) ----
    public static double kP = 1.5;
    public static double kD = 0.16;
    public static double MAX_TURN = 1;
    public static double kS = 0.06;                 // min turn power to beat friction
    public static double AIM_ENGAGE = 0.7;          // stick must be pushed this far to aim
    public static double AIM_RELEASE = 0.4;         // below this = released
    public static double RELEASE_LOOKBACK_MS = 80;  // on release, use the angle from this long ago
    public static double HEADING_TOLERANCE_DEG = 1.0;
    public static double STRAFE_MULT = 1.1;
    public static double SLOW_MULT = 0.4;
    public static boolean USE_PANELS_GAMEPAD = true;
    public static boolean SNAP_ENABLED = true;
    public static double SNAP_DEG = 10.0;           // within ±10° of 0/90/180/270 -> lock to it
    public static boolean AIM_ON_RELEASE_ONLY = false; // true = robot only turns after you let go

    private DcMotor fl, fr, bl, br;
    private IMU imu;

    private boolean aiming = false;
    private boolean waitForStickRelease = false;
    private boolean lastResetPressed = false;
    private final java.util.ArrayDeque<double[]> history = new java.util.ArrayDeque<>();

    @Override
    public void runOpMode() {
        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        fl = hardwareMap.get(DcMotor.class, "frontLeft");
        fr = hardwareMap.get(DcMotor.class, "frontRight");
        bl = hardwareMap.get(DcMotor.class, "rearLeft");
        br = hardwareMap.get(DcMotor.class, "rearRight");

        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        imu.resetYaw();

        double targetHeading = 0.0;

        waitForStart();

        while (opModeIsActive()) {
            // Merge Driver Hub gamepad1 with Panels' virtual gamepad 1 (every loop)
            Gamepad gp = USE_PANELS_GAMEPAD
                    ? PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1)
                    : gamepad1;

            // ---- Field heading reset (only on the press, not every loop while held) ----
            boolean resetPressed = gp.options || gp.share;
            if (resetPressed && !lastResetPressed) {
                imu.resetYaw();
                targetHeading = 0.0;
                history.clear();             // stored angles belong to the old frame
                aiming = false;
                waitForStickRelease = true;  // ignore the right stick until it's let go
            }
            lastResetPressed = resetPressed;

            double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double angVel = imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;

            // ---- Aim ----
            double ax = gp.right_stick_x;
            double ay = gp.right_stick_y;
            double mag = Math.hypot(ax, ay);
            long now = System.nanoTime();

            if (waitForStickRelease) {
                if (mag < AIM_RELEASE) waitForStickRelease = false;   // stick back at center
            } else if (mag > AIM_ENGAGE) {
                aiming = true;
                double stickAngle = Math.atan2(-ax, -ay);
                if (!AIM_ON_RELEASE_ONLY) targetHeading = stickAngle;  // raw while holding, no snap
                history.addLast(new double[]{now, stickAngle});
                while (!history.isEmpty() && now - history.peekFirst()[0] > 500e6) {
                    history.removeFirst();
                }
            } else if (aiming && mag < AIM_RELEASE) {
                double cutoff = now - RELEASE_LOOKBACK_MS * 1e6;
                double[] pick = null;
                for (double[] s : history) {
                    if (s[0] <= cutoff) pick = s; else break;
                }
                if (pick == null && !history.isEmpty()) pick = history.peekFirst();
                if (pick != null) targetHeading = snapCardinal(pick[1]);   // snap only on release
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
            panels.debug("Aiming: " + aiming + "  WaitRelease: " + waitForStickRelease);
            panels.debug("Turn power: " + String.format("%.3f", turn));
            panels.debug("AngVel: " + String.format("%.1f°/s", Math.toDegrees(angVel)));
            panels.update(telemetry); // also sends to Driver Hub
        }
    }

    private static double angleWrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private static double snapCardinal(double a) {
        if (!SNAP_ENABLED) return a;
        double quarter = Math.PI / 2;
        double nearest = Math.round(a / quarter) * quarter;   // nearest multiple of 90°
        if (Math.abs(angleWrap(a - nearest)) < Math.toRadians(SNAP_DEG)) {
            return angleWrap(nearest);
        }
        return a;
    }
}