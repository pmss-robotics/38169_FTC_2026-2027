package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.KickerSubsystem;

/*
 * KICKER TUNER (gamepad 1): drive the kicker by joystick and read off the numbers to
 * type into KickerSubsystem.
 *
 *   Left stick up/down  : move the kicker slowly (further = faster, max MAX_DEG_PER_SEC)
 *   Right stick up/down : extra-slow fine adjust
 *   A                   : MARK the current spot as CLOSED (idle / rest)
 *   B                   : MARK the current spot as KICK
 *   X                   : jump back to the CLOSED mark
 *   Y                   : jump back to the KICK mark
 *
 * Unlike "Kicker Test", this one is NOT limited to the current REST/KICK range: it can go
 * over the servo's whole 300 deg travel (-150 to +150 deg). Go slowly near the ends so the
 * arm doesn't hit the robot.
 *
 * Telemetry prints the exact CLOSED_ANGLE and KICK_SWING lines to copy into
 * KickerSubsystem.java, and warns if a mark is at the servo's limit.
 */
@TeleOp(name = "Kicker Tuner", group = "Test")
public class KickerTunerTeleop extends LinearOpMode {

    private static final double MAX_DEG_PER_SEC = 45.0;   // left stick fully pushed
    private static final double FINE_DEG_PER_SEC = 8.0;   // right stick fully pushed
    private static final double DEADZONE = 0.05;
    // Stick up = counterclockwise (more negative angle), which raised the arm in earlier tests.
    // If stick up moves the arm DOWN, flip this to false.
    private static final boolean STICK_UP_IS_COUNTERCLOCKWISE = true;

    private static final double LIMIT = KickerSubsystem.SERVO_RANGE_DEG / 2.0;  // 150 deg

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, "kicker");
        KickerSubsystem.widenPwmRange(servo);   // same signal range as the real kicker
        servo.setDirection(KickerSubsystem.DIRECTION);

        double angle = Range.clip(KickerSubsystem.REST_ANGLE, -LIMIT, LIMIT);
        double closedMark = KickerSubsystem.REST_ANGLE;   // start from the current config
        double kickMark = Range.clip(KickerSubsystem.KICK_ANGLE, -LIMIT, LIMIT);

        telemetry.addLine("Kicker Tuner: press START, the kicker moves to the current CLOSED angle.");
        telemetry.addData("Current config", "CLOSED_ANGLE %.1f, KICK_SWING %.1f (kick = %.1f deg)",
                KickerSubsystem.CLOSED_ANGLE, KickerSubsystem.KICK_SWING, KickerSubsystem.KICK_ANGLE);
        telemetry.update();
        waitForStart();

        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            double coarse = Math.abs(gamepad1.left_stick_y) > DEADZONE ? gamepad1.left_stick_y : 0.0;
            double fine = Math.abs(gamepad1.right_stick_y) > DEADZONE ? gamepad1.right_stick_y : 0.0;
            // stick_y is negative when pushed UP
            double up = -(coarse * MAX_DEG_PER_SEC + fine * FINE_DEG_PER_SEC);
            double sign = STICK_UP_IS_COUNTERCLOCKWISE ? -1.0 : 1.0;
            angle += sign * up * dt;

            if (gamepad1.a) closedMark = angle;
            if (gamepad1.b) kickMark = angle;
            if (gamepad1.x) angle = closedMark;
            if (gamepad1.y) angle = kickMark;

            angle = Range.clip(angle, -LIMIT, LIMIT);
            servo.setPosition(KickerSubsystem.angleToPosition(angle));

            double swing = kickMark - closedMark;

            telemetry.addData("NOW", "%.1f deg from center  (servo pos %.3f)%s",
                    angle, KickerSubsystem.angleToPosition(angle),
                    Math.abs(angle) >= LIMIT - 0.01 ? "  << AT SERVO LIMIT" : "");
            telemetry.addData("CLOSED mark (A)", "%.1f deg%s", closedMark, atLimit(closedMark));
            telemetry.addData("KICK mark (B)", "%.1f deg%s", kickMark, atLimit(kickMark));
            telemetry.addLine();
            telemetry.addLine("Put these in KickerSubsystem.java:");
            telemetry.addLine(String.format("  CLOSED_ANGLE = %.1f;", closedMark));
            telemetry.addLine(String.format("  KICK_SWING = %.1f;", swing));
            telemetry.addLine();
            telemetry.addData("Code now has", "CLOSED_ANGLE %.1f, KICK_SWING %.1f -> kick %.1f deg%s",
                    KickerSubsystem.CLOSED_ANGLE, KickerSubsystem.KICK_SWING, KickerSubsystem.KICK_ANGLE,
                    Math.abs(KickerSubsystem.KICK_ANGLE) > LIMIT ? " (PAST LIMIT, servo stops at 150)" : "");
            telemetry.addLine("L stick = move, R stick = fine, A/B = mark closed/kick, X/Y = go to mark");
            telemetry.update();
        }
    }

    private static String atLimit(double deg) {
        return Math.abs(deg) >= LIMIT - 0.01 ? "  << AT SERVO LIMIT (real target may be further)" : "";
    }
}
