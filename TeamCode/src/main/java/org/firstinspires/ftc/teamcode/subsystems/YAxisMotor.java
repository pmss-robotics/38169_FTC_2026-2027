package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * Y-AXIS SHOOTER RAMP: one goBILDA servo in POSITION mode (not continuous).
 * (Class is still called YAxisMotor so existing OpModes keep working.)
 *
 * Configure Robot: add a "Servo" named "rampServo".
 *
 * All angles here are SERVO SHAFT degrees:
 *   0 deg   = ramp fully retracted
 *   240 deg = 2/3 of a turn, the builder's maximum. The code never goes past this.
 * Extension is CLOCKWISE (looking at the servo shaft).
 *
 * SETUP (do this with the servo horn / ramp DISCONNECTED first):
 *   1. Run the teleop and press INIT: the servo goes to 0 deg (retracted end).
 *   2. Hold D-pad up. Watch the shaft: it must turn CLOCKWISE. If it turns counterclockwise,
 *      change EXTEND_DIRECTION below to REVERSE and try again.
 *   3. Press INIT again (back to 0 deg), then attach the ramp in its fully RETRACTED spot.
 *   4. Now D-pad up extends, and the code stops at MAX_ANGLE (240 deg).
 *
 * NOTE: servos have no position feedback, so "angle" is just the last command.
 * The servo moves to 0 deg as soon as INIT is pressed, so keep hands clear.
 */
public class YAxisMotor extends SubsystemBase {
    // ---- TUNE THESE ----
    public static final double MIN_ANGLE = 0.0;      // fully retracted (servo degrees)
    public static final double MAX_ANGLE = 240.0;    // 2/3 turn, do NOT raise this
    // Flip to REVERSE if D-pad up turns the shaft counterclockwise
    public static final Servo.Direction EXTEND_DIRECTION = Servo.Direction.FORWARD;

    // goBILDA 2000-series servo in position mode: 300 deg over a 500-2500 us pulse.
    // (The hub's default 600-2400 us would only give ~270 deg, so we widen it.)
    private static final double SERVO_RANGE_DEG = 300.0;
    private static final double PWM_MIN_US = 500.0;
    private static final double PWM_MAX_US = 2500.0;

    private final Telemetry telemetry;
    private final Servo rampServo;
    private double targetAngle = MIN_ANGLE;

    public YAxisMotor(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        rampServo = hardwareMap.get(Servo.class, "rampServo");
        if (rampServo instanceof ServoImplEx) {
            ((ServoImplEx) rampServo).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        }
        rampServo.setDirection(EXTEND_DIRECTION);
        setTargetAngle(MIN_ANGLE);
    }

    /** Move the ramp to a servo angle in degrees (clamped to MIN_ANGLE..MAX_ANGLE). */
    public void setTargetAngle(double degrees) {
        targetAngle = Math.max(MIN_ANGLE, Math.min(degrees, MAX_ANGLE));
        rampServo.setPosition(targetAngle / SERVO_RANGE_DEG);
    }

    public void adjustAngle(double deltaDegrees) {
        setTargetAngle(targetAngle + deltaDegrees);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    /** Servos can't report where they are; this is the last commanded angle. */
    public double getCurrentAngle() {
        return targetAngle;
    }

    public double getServoPosition() {
        return rampServo.getPosition();
    }

    @Override
    public void periodic() {
        telemetry.addData("Ramp (servo deg)", "%.0f / %.0f max", targetAngle, MAX_ANGLE);
        telemetry.addData("Ramp servo pos", "%.3f", getServoPosition());
    }
}
