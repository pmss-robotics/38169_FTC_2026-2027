package org.firstinspires.ftc.teamcode.subsystems;

import android.annotation.SuppressLint;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class Team4Drive {

    // ---- TUNE THESE ----
    public static boolean HEADING_HOLD_ON = true;      // starts on; can be toggled in teleop
    public static double HEADING_KP = 0.8;             // how hard it fixes a lean (higher = stronger)
    public static double HEADING_KD = 0.06;            // damping so the fix doesn't wobble
    public static double HEADING_SIGN = 1.0;           // change to -1.0 if the fix pushes the wrong way
    public static double MAX_CORRECTION = 0.15;        // the fix never adds more turn than this
    public static double HOLD_DEADBAND_DEG = 0.7;      // ignore leans smaller than this
    public static double TURN_STICK_DEADBAND = 0.05;   // right stick below this = not turning
    public static double MOVE_STICK_DEADBAND = 0.05;   // left stick below this = not moving
    public static double SETTLE_SECONDS = 0.25;        // wait after a turn before holding the new heading
    public static double STRAFE_GAIN = 1.0;            // try 1.1 if strafing feels weak
    public static double STICTION = 0.05;              // smallest power a wheel gets when asked to move
    // Flips all four motor directions. The robot was driving backward and strafing the wrong way,
    // so this starts on. Set it to false if forward is already forward.
    public static boolean MOTORS_FLIPPED = false;
    // Field centric only: if "stick up" moves the robot TOWARD you instead of away, set this to 180.
    public static double FIELD_OFFSET_DEG = 180.0;
    // If pushing the right stick right turns the robot LEFT, set this to true.
    public static boolean TURN_INVERTED = false;
    // Wheel scale order: front left, back left, front right, back right
    // Leave at 1.0 until the directions are right, then retune with Drive Diagnostics.
    public static double[] WHEEL_SCALE = {1.0, 1.0, 0.85, 1.0};   // fl, bl, fr, br

    // Hardware components are private and encapsulated
    private final DcMotor frontLeftDrive;
    private final DcMotor backLeftDrive;
    private final DcMotor frontRightDrive;
    private final DcMotor backRightDrive;
    private final IMU imu;

    // Heading hold memory
    private boolean holdEnabled = HEADING_HOLD_ON;
    private double targetHeading = 0.0;                // radians
    private final ElapsedTime sinceTurn = new ElapsedTime();
    private boolean holding = false;                   // true while the fix is active (for telemetry)

    // constructor
    public Team4Drive(HardwareMap hardwareMap) {
        // Hardware Mapping
        frontLeftDrive = hardwareMap.get(DcMotor.class, "fl");
        backLeftDrive = hardwareMap.get(DcMotor.class, "bl");
        frontRightDrive = hardwareMap.get(DcMotor.class, "fr");
        backRightDrive = hardwareMap.get(DcMotor.class, "br");

        // Motor Directions (MOTORS_FLIPPED swaps them all)
        DcMotor.Direction leftDir = MOTORS_FLIPPED ? DcMotor.Direction.FORWARD : DcMotor.Direction.REVERSE;
        DcMotor.Direction rightDir = MOTORS_FLIPPED ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD;
        frontLeftDrive.setDirection(leftDir);
        backLeftDrive.setDirection(leftDir);
        frontRightDrive.setDirection(rightDir);
        backRightDrive.setDirection(rightDir);

        // Brake Behavior
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // IMU Setup
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD
        ));
        boolean imOK = imu.initialize(parameters);
        sinceTurn.reset();
    }

    /**
     * Robot drive parameters for drive method
     *
     * @param rawX            X joystick input
     * @param rawY            Y joystick input
     * @param rawRx           Turning joystick input
     * @param inputCurve      Int for joystick multiplier curve (ex 1 is linear, 2 is quadratic, 3 cubic)
     */
    // method drive controls the mecanum drive (field centric)
    public void drive(double rawX, double rawY, double rawRx, int inputCurve) {
        // input curve
        double x = Math.copySign(Math.pow(Math.abs(rawX), inputCurve), rawX);
        double y = Math.copySign(Math.pow(Math.abs(rawY), inputCurve), rawY);
        double rx = Math.copySign(Math.pow(Math.abs(rawRx), inputCurve), rawRx);

        // get robot direction from IMU
        double botDirection = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // add the automatic lean fix to the turning
        rx = headingHold(x, y, rx, botDirection);

        // movement relative to robot direction aka Field Centric Driving
        // (FIELD_OFFSET_DEG fixes a heading that is turned around, for example by 180)
        double fieldDirection = botDirection + Math.toRadians(FIELD_OFFSET_DEG);
        double rotX = x * Math.cos(-fieldDirection) - y * Math.sin(-fieldDirection);
        double rotY = x * Math.sin(-fieldDirection) + y * Math.cos(-fieldDirection);

        setMotors(rotX, rotY, rx);
    }

    /**
     * BACKUP robot-centric drive: same as drive() but ignores the IMU for steering, so "stick up"
     * is always the robot's own front. Use this if field-centric goes wrong (bad heading / IMU glitch).
     */
    public void driveRobotCentric(double rawX, double rawY, double rawRx, int inputCurve) {
        // input curve
        double x = Math.copySign(Math.pow(Math.abs(rawX), inputCurve), rawX);
        double y = Math.copySign(Math.pow(Math.abs(rawY), inputCurve), rawY);
        double rx = Math.copySign(Math.pow(Math.abs(rawRx), inputCurve), rawRx);

        // add the automatic lean fix to the turning
        double botDirection = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        rx = headingHold(x, y, rx, botDirection);

        setMotors(x, y, rx);
    }

    // ---- helper methods ----

    // Heading hold: when driving without turning, keep the robot pointed the same way.
    // A positive turn command spins the robot clockwise, but IMU yaw goes up counterclockwise,
    // so the fix is negative when the error is positive.
    private double headingHold(double x, double y, double rx, double yaw) {
        holding = false;
        boolean turning = Math.abs(rx) > TURN_STICK_DEADBAND;
        boolean moving = Math.hypot(x, y) > MOVE_STICK_DEADBAND;

        // driver is turning (or hold is off): just follow the stick and remember this heading
        if (!holdEnabled || turning) {
            targetHeading = yaw;
            sinceTurn.reset();
            return rx;
        }
        // standing still, or just finished a turn: keep following the robot
        if (!moving || sinceTurn.seconds() < SETTLE_SECONDS) {
            targetHeading = yaw;
            return rx;
        }

        // driving straight: push the robot back toward the remembered heading
        double error = wrapAngle(targetHeading - yaw);
        if (Math.abs(error) < Math.toRadians(HOLD_DEADBAND_DEG)) {
            error = 0;
        }
        double turnRate = imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
        double fix = HEADING_SIGN * (-HEADING_KP * error + HEADING_KD * turnRate);
        holding = true;
        return Range.clip(fix, -MAX_CORRECTION, MAX_CORRECTION);
    }

    // Mecanum math: turns x, y and turning into power for each motor
    private void setMotors(double x, double y, double rx) {
        x *= STRAFE_GAIN;
        if (TURN_INVERTED) {
            rx = -rx;   // the stick turn and the lean fix are both flipped here
        }

        // Denominator scaling to equally put power in each motor
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);

        double flPower = (y + x + rx) / denominator;
        double blPower = (y - x + rx) / denominator;
        double frPower = (y - x - rx) / denominator;
        double brPower = (y + x - rx) / denominator;

        // put power in motors
        frontLeftDrive.setPower(finalPower(flPower, 0));
        backLeftDrive.setPower(finalPower(blPower, 1));
        frontRightDrive.setPower(finalPower(frPower, 2));
        backRightDrive.setPower(finalPower(brPower, 3));
    }

    // Adds the small minimum power and the wheel scale to one motor's power
    private static double finalPower(double power, int wheel) {
        if (Math.abs(power) < 0.02) {
            return 0.0;
        }
        double boosted = Math.copySign(STICTION + (1.0 - STICTION) * Math.abs(power), power);
        return Range.clip(boosted * WHEEL_SCALE[wheel], -1.0, 1.0);
    }

    // Keeps an angle between -pi and pi
    private static double wrapAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    // utility methods

    // reset imu
    public void resetHeading() {
        imu.resetYaw();
        targetHeading = 0.0;
        sinceTurn.reset();
    }

    //get direction
    public double getHeadingDegrees() {
        return Math.toDegrees(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
    }

    // turn the lean fix on or off
    public void setHeadingHold(boolean on) {
        holdEnabled = on;
        sinceTurn.reset();
    }

    public boolean isHeadingHoldOn() {
        return holdEnabled;
    }

    // true while the lean fix is being applied this loop
    public boolean isHolding() {
        return holding;
    }

    public double getTargetHeadingDegrees() {
        return Math.toDegrees(targetHeading);
    }

    // stop all drive motors
    public void stop() {
        frontLeftDrive.setPower(0);
        backLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backRightDrive.setPower(0);
    }

    @SuppressLint("DefaultLocale")
    public String getAnglesDebug() {
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        return String.format("yaw %.1f  pitch %.1f  roll %.1f",
                a.getYaw(AngleUnit.DEGREES), a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
    }
}