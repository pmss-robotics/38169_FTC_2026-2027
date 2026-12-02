package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.Team4Drive;

/*
 * DRIVE DIAGNOSTICS (test tool, not for matches)
 *
 * Finds out HOW the robot leans, with no hardware changes. It drives forward, backward, left
 * and right at low power, one at a time, and measures:
 *   - how many degrees the robot TURNED during each move (from the IMU), and
 *   - how fast each wheel spun (from the motor encoders, if the encoder cables are plugged in).
 *
 * Then it prints suggested WHEEL_SCALE numbers for Team4Drive.
 *
 * BEFORE YOU RUN IT: put the robot on the floor with about 8 feet of clear space in all four
 * directions, charge the battery, and have a spotter ready. Press Y at any time to stop.
 * Controls (gamepad 1):  A = run the tests   Y = emergency stop
 */
@TeleOp(name = "Drive Diagnostics", group = "Test")
public class DriftDiagnostics extends LinearOpMode {

    private static final double TEST_POWER = 0.4;
    private static final double TEST_SECONDS = 1.5;
    private static final double MEASURE_AFTER = 0.7;    // only average wheel speed after this many seconds
    private static final double PAUSE_SECONDS = 1.0;

    private DcMotorEx fl, bl, fr, br;
    private IMU imu;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotorEx.class, "fl");
        bl = hardwareMap.get(DcMotorEx.class, "bl");
        fr = hardwareMap.get(DcMotorEx.class, "fr");
        br = hardwareMap.get(DcMotorEx.class, "br");
        // Same directions as Team4Drive (including the MOTORS_FLIPPED switch)
        DcMotor.Direction leftDir = Team4Drive.MOTORS_FLIPPED ? DcMotor.Direction.FORWARD : DcMotor.Direction.REVERSE;
        DcMotor.Direction rightDir = Team4Drive.MOTORS_FLIPPED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD;
        fl.setDirection(leftDir);
        bl.setDirection(leftDir);
        fr.setDirection(rightDir);
        br.setDirection(rightDir);
        for (DcMotorEx m : new DcMotorEx[]{fl, bl, fr, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // plain power control; encoders still count
        }

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));

        telemetry.addLine("WATCH THE ROBOT: during 'Forward' it must physically move FORWARD.");
        telemetry.addLine("Clear about 8 ft in every direction.");
        telemetry.addLine("Press START, then A to run the tests. Y stops everything.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive() && !gamepad1.a) {
            telemetry.addLine("Press A to run the four tests.");
            telemetry.update();
        }

        // Each test is {forward, strafe right}
        String[] names = {"Forward", "Backward", "Strafe left", "Strafe right"};
        double[][] moves = {{1, 0}, {-1, 0}, {0, -1}, {0, 1}};
        double[] yawChange = new double[4];
        double[][] wheelSpeed = new double[4][4];     // [test][fl, bl, fr, br] in ticks per second
        boolean aborted = false;

        for (int t = 0; t < 4 && opModeIsActive() && !aborted; t++) {
            telemetry.addData("Running", names[t]);
            telemetry.update();
            aborted = runTest(moves[t][0], moves[t][1], yawChange, wheelSpeed, t);
            sleep((long) (PAUSE_SECONDS * 1000));
        }
        stopAll();

        // ---------- show the results until STOP ----------
        while (opModeIsActive()) {
            if (aborted) {
                telemetry.addLine("STOPPED EARLY with Y. Press STOP, then run again.");
            }
            double[] sc = Team4Drive.WHEEL_SCALE;
            telemetry.addData("WHEEL_SCALE used (fl bl fr br)", "%.2f  %.2f  %.2f  %.2f", sc[0], sc[1], sc[2], sc[3]);
            for (int t = 0; t < 4; t++) {
                telemetry.addData(names[t], describeTurn(yawChange[t]));
            }

            double[] fwd = wheelSpeed[0];
            double min = Double.MAX_VALUE, max = 0;
            for (double v : fwd) { min = Math.min(min, v); max = Math.max(max, v); }
            if (max < 50) {
                telemetry.addLine("NO ENCODER DATA. The drive motors' encoder cables may not be plugged in.");
                telemetry.addLine("Skip WHEEL_SCALE and rely on heading hold in Team4Drive.");
            } else {
                telemetry.addData("Forward wheel speeds (fl bl fr br)", "%.0f  %.0f  %.0f  %.0f", fwd[0], fwd[1], fwd[2], fwd[3]);
                telemetry.addData("Strafe-right wheel speeds", "%.0f  %.0f  %.0f  %.0f",
                        wheelSpeed[3][0], wheelSpeed[3][1], wheelSpeed[3][2], wheelSpeed[3][3]);
                telemetry.addData("Slowest vs fastest wheel", "%.0f%% apart", 100.0 * (max - min) / max);
                telemetry.addLine("Suggested WHEEL_SCALE for Team4Drive:");
                telemetry.addLine(String.format("{%.3f, %.3f, %.3f, %.3f}",
                        min / fwd[0], min / fwd[1], min / fwd[2], min / fwd[3]));
            }
            telemetry.addLine("Turns are measured in degrees. LEFT means counterclockwise from above.");
            telemetry.update();
        }
    }

    /** Runs one move. Returns true if Y was pressed (abort). */
    private boolean runTest(double forward, double strafeRight, double[] yawChange, double[][] wheelSpeed, int index) {
        double yawStart = yawDeg();
        double[] sum = new double[4];
        int samples = 0;

        // Same mecanum mixing as the teleop (strafe right is positive), with the same
        // WHEEL_SCALE numbers that Team4Drive uses, so you can test a change.
        double[] s = Team4Drive.WHEEL_SCALE;
        fl.setPower(TEST_POWER * (forward + strafeRight) * s[0]);
        bl.setPower(TEST_POWER * (forward - strafeRight) * s[1]);
        fr.setPower(TEST_POWER * (forward - strafeRight) * s[2]);
        br.setPower(TEST_POWER * (forward + strafeRight) * s[3]);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < TEST_SECONDS) {
            if (gamepad1.y) {
                stopAll();
                return true;
            }
            if (timer.seconds() > MEASURE_AFTER) {
                sum[0] += Math.abs(fl.getVelocity());
                sum[1] += Math.abs(bl.getVelocity());
                sum[2] += Math.abs(fr.getVelocity());
                sum[3] += Math.abs(br.getVelocity());
                samples++;
            }
        }
        stopAll();
        if (samples > 0) {
            for (int i = 0; i < 4; i++) wheelSpeed[index][i] = sum[i] / samples;
        }
        yawChange[index] = wrapDeg(yawDeg() - yawStart);
        return false;
    }

    private String describeTurn(double deg) {
        if (Math.abs(deg) < 1.0) return String.format("straight (%.1f deg)", deg);
        return String.format("%s %.1f deg", deg > 0 ? "turned LEFT" : "turned RIGHT", Math.abs(deg));
    }

    private double yawDeg() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private static double wrapDeg(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    private void stopAll() {
        fl.setPower(0);
        bl.setPower(0);
        fr.setPower(0);
        br.setPower(0);
    }
}