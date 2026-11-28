package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
 * Y-AXIS SHOOTER RAMP: one goBILDA servo in POSITION mode (not continuous).
 * (Class is still called YAxisMotor so existing OpModes keep working.)
 *
 * Configure Robot: add a "Servo" named "rampServo".
 *
 * The rest of the code works in ramp DEGREES (MIN_ANGLE..MAX_ANGLE). This class turns
 * degrees into a servo position (0..1) using SERVO_AT_MIN_ANGLE and SERVO_AT_MAX_ANGLE.
 *
 * TUNING:
 *   1. Start with the two servo positions close together so the ramp can't over-travel.
 *   2. Lower the ramp fully with the D-pad; set SERVO_AT_MIN_ANGLE to the "Ramp servo pos"
 *      shown in telemetry where it's fully down.
 *   3. Do the same at the fully raised spot for SERVO_AT_MAX_ANGLE.
 *   4. If D-pad up lowers the ramp, swap the two numbers (or set direction to REVERSE).
 *
 * NOTE: servos have no position feedback, so "current angle" is just the last command.
 * The servo moves to MIN_ANGLE as soon as INIT is pressed, so keep hands clear.
 */
public class YAxisMotor extends SubsystemBase {
    // ---- TUNE THESE ----
    public static final double MIN_ANGLE = 0.0;            // ramp fully down (degrees)
    public static final double MAX_ANGLE = 60.0;           // ramp fully up (degrees)
    public static final double SERVO_AT_MIN_ANGLE = 0.0;   // placeholder servo position, 0..1
    public static final double SERVO_AT_MAX_ANGLE = 0.2;   // placeholder (~60 deg on a 300 deg servo)

    private final Telemetry telemetry;
    private final Servo rampServo;
    private double targetAngle = MIN_ANGLE;

    public YAxisMotor(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        rampServo = hardwareMap.get(Servo.class, "rampServo");
        rampServo.setDirection(Servo.Direction.FORWARD);
        setTargetAngle(MIN_ANGLE);
    }

    /** Move the ramp to an absolute angle in degrees (clamped to MIN_ANGLE..MAX_ANGLE). */
    public void setTargetAngle(double degrees) {
        targetAngle = Math.max(MIN_ANGLE, Math.min(degrees, MAX_ANGLE));
        double fraction = (targetAngle - MIN_ANGLE) / (MAX_ANGLE - MIN_ANGLE);
        rampServo.setPosition(SERVO_AT_MIN_ANGLE + fraction * (SERVO_AT_MAX_ANGLE - SERVO_AT_MIN_ANGLE));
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
        telemetry.addData("Ramp angle (deg)", "%.1f", targetAngle);
        telemetry.addData("Ramp servo pos", "%.3f", getServoPosition());
    }
}
