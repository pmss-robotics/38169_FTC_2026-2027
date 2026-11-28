package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.KickerSubsystem;

/*
 * KICKER TEST (gamepad 1): find out why the kicker servo won't move, and tune its positions.
 *
 *   A          : go to KICK_POSITION (from KickerSubsystem)
 *   B          : go to REST_POSITION (from KickerSubsystem)
 *   Y          : go to 0 deg = servo CENTER (position 0.5)
 *   D-pad up   : nudge 5 deg clockwise
 *   D-pad down : nudge 5 deg counterclockwise
 *   X          : sweep slowly between REST and KICK (hold)
 *   Everything is limited to the safe range between REST_ANGLE and KICK_ANGLE.
 *
 * Telemetry shows WHICH HUB AND PORT the "kicker" config name points to. Make sure the
 * servo cable is plugged into exactly that port, with the black/brown wire toward the edge
 * marked "-" (ground). It uses the same direction as KickerSubsystem (KickerSubsystem.DIRECTION).
 */
@TeleOp(name = "Kicker Test", group = "Test")
public class KickerTestTeleop extends LinearOpMode {

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, "kicker");
        KickerSubsystem.widenPwmRange(servo);   // same signal range as the real kicker
        servo.setDirection(KickerSubsystem.DIRECTION);

        double position = KickerSubsystem.REST_POSITION;
        boolean lastUp = false, lastDown = false;
        double sweepStep = 0.005;
        // Never go outside the builder's safe range (between REST and KICK angles)
        double minPos = Math.min(KickerSubsystem.REST_POSITION, KickerSubsystem.KICK_POSITION);
        double maxPos = Math.max(KickerSubsystem.REST_POSITION, KickerSubsystem.KICK_POSITION);

        telemetry.addData("kicker is on", describe(servo));
        telemetry.addLine("Check the cable is in THAT port, then press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.a) position = KickerSubsystem.KICK_POSITION;
            if (gamepad1.b) position = KickerSubsystem.REST_POSITION;
            if (gamepad1.y) position = KickerSubsystem.angleToPosition(0.0);
            if (gamepad1.dpad_up && !lastUp) position += 5.0 / KickerSubsystem.SERVO_RANGE_DEG;
            if (gamepad1.dpad_down && !lastDown) position -= 5.0 / KickerSubsystem.SERVO_RANGE_DEG;
            if (gamepad1.x) {
                position += sweepStep;
                if (position >= maxPos || position <= minPos) sweepStep = -sweepStep;
            }
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            position = Range.clip(position, minPos, maxPos);
            servo.setPosition(position);

            telemetry.addData("kicker is on", describe(servo));
            telemetry.addData("Commanded position", "%.3f  (%.0f deg from center, + = clockwise)",
                    position, KickerSubsystem.positionToAngle(position));
            telemetry.addData("REST / KICK", "%.0f deg / %.0f deg",
                    KickerSubsystem.REST_ANGLE, KickerSubsystem.KICK_ANGLE);
            telemetry.addLine("A = kick, B = closed, Y = center (0 deg), D-pad = 5 deg nudge, hold X = sweep");
            telemetry.update();
            sleep(20);
        }
    }

    private static String describe(Servo servo) {
        return servo.getController().getDeviceName() + " (" + servo.getController().getConnectionInfo()
                + "), servo port " + servo.getPortNumber();
    }
}
