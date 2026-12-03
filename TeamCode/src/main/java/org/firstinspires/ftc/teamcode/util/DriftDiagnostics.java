package org.firstinspires.ftc.teamcode.util;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.Team4Drive;

/*
 * Drift Diagnostics
 *
 *
 * This test drives forward, backward, left and right at low power,
 * one at a time, and measures how many degrees the robot turned during each move.
 *
 * Step 1: Watch the Robot.
 *   - During "Forward" it must physically move forward.
 *   - During "Strafe left" it must physically move to its left.
 *   If it moves the wrong way, change motorsFlipped in Team4Drive (true <-> false) and run again.
 *
 * Step 2: Read the Drift Direction:
 *   - Forward turned LEFT  -> the right side is stronger: lower wheelScale for fr and br.
 *   - Forward turned RIGHT -> the left side is stronger: lower wheelScale for fl and bl.
 *
 * Before you run it: about 8 feet of clear floor in every direction, charged battery, a spotter.
 * Controls (gamepad 1):  A = run the tests   Y = emergency stop
 */
@TeleOp(name = "Drive Diagnostics", group = "Test")
public class DriftDiagnostics extends LinearOpMode {

    private static final double testPower = 0.4;
    private static final double testSeconds = 1.5;
    private static final double pauseSeconds = 1.0;

    @Override
    public void runOpMode() {
        Team4Drive drive = new Team4Drive(hardwareMap);
        drive.setHeadingHold(false);          // we want to see the raw lean

        telemetry.addLine("Watch the Robot: during 'Forward' it must physically move forward.");
        telemetry.addLine("Clear about 8 ft in cross shape formation.");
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
        double[] turnDeg = new double[4];
        boolean aborted = false;

        for (int t = 0; t < 4 && opModeIsActive() && !aborted; t++) {
            telemetry.addData("Running", names[t]);
            telemetry.update();

            double start = drive.getHeadingDegrees();
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < testSeconds) {
                if (gamepad1.y) {
                    aborted = true;
                    break;
                }
                // x is strafe right, y is forward, no turning, linear curve
                drive.driveRobotCentric(moves[t][1] * testPower, moves[t][0] * testPower, 0, 1);
            }
            drive.stop();
            turnDeg[t] = wrap(drive.getHeadingDegrees() - start);
            sleep((long) (pauseSeconds * 1000));
        }
        drive.stop();

        // Show the results until STOP
        while (opModeIsActive()) {
            if (aborted) {
                telemetry.addLine("STOPPED EARLY with Y. Press STOP, then run again.");
            }
            telemetry.addData("motorsFlipped now", Team4Drive.motorsFlipped);
            double[] sc = Team4Drive.wheelScale;
            telemetry.addData("wheelScale (fl bl fr br)", "%.2f  %.2f  %.2f  %.2f", sc[0], sc[1], sc[2], sc[3]);
            for (int t = 0; t < 4; t++) {
                telemetry.addData(names[t], describeTurn(turnDeg[t]));
            }
            telemetry.addLine("Only trust the turns if Forward really moved forward.");
            telemetry.addLine("LEFT means counterclockwise when seen from above.");
            telemetry.update();
        }
    }

    @SuppressLint("DefaultLocale")
    private String describeTurn(double deg) {
        if (Math.abs(deg) < 1.0) return String.format("straight (%.1f deg)", deg);
        return String.format("%s %.1f deg", deg > 0 ? "turned LEFT" : "turned RIGHT", Math.abs(deg));
    }

    private static double wrap(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }
}