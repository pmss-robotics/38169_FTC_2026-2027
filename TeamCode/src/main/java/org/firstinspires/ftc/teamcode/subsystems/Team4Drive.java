package org.firstinspires.ftc.teamcode.subsystems;

import android.annotation.SuppressLint;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

public class Team4Drive {

    // Tuning Parameters;

    // heading hold = keeps the robot pointed the same way when you drive without turning
    public static boolean headingHoldOn = true;       // starts on, can be toggled in teleop
    public static double headingKp = 0.8;             // how hard it fixes a lean (higher = stronger)
    public static double headingKd = 0.06;            // damping so the fix doesn't wobble
    public static double headingSign = 1.0;           // change to -1.0 if the fix pushes the wrong way
    public static double maxCorrection = 0.15;        // the fix never adds more turn than this
    public static double holdDeadbandDeg = 0.7;       // ignore leans smaller than this
    public static double turnStickDeadband = 0.05;    // right stick below this = not turning
    public static double moveStickDeadband = 0.05;    // left stick below this = not moving
    public static double settleSeconds = 0.25;        // wait after a turn before holding the new heading

    // driving feel
    public static double strafeGain = 1.0;            // try 1.1 if strafing feels weak
    public static double minPower = 0.05;             // smallest power a wheel gets when asked to move

    // direction fixes (change one at a time and test)
    public static boolean motorsFlipped = false;      // flips all four motor directions
    public static double fieldOffsetDeg = 180.0;      // field centric only, 180 fixes "forward goes backward"
    public static boolean turnInverted = false;       // true if the right stick turns the robot the wrong way

    // wheel scale order: front left, back left, front right, back right
    // lower a number to slow down a wheel that is stronger than the others
    public static double[] wheelScale = {1.0, 1.0, 0.85, 1.0};

    // Hardware components are private and encapsulated
    private final DcMotor frontLeftDrive;
    private final DcMotor backLeftDrive;
    private final DcMotor frontRightDrive;
    private final DcMotor backRightDrive;
    private final IMU imu;

    // heading hold memory
    private boolean holdEnabled = headingHoldOn;
    private double targetHeading = 0.0;               // the direction we want to keep (radians)
    private final ElapsedTime sinceTurn = new ElapsedTime();
    private boolean holding = false;                  // true while the fix is active (for telemetry)

    // constructor
    public Team4Drive(HardwareMap hardwareMap) {
        // Hardware Mapping
        frontLeftDrive = hardwareMap.get(DcMotor.class, "fl");
        backLeftDrive = hardwareMap.get(DcMotor.class, "bl");
        frontRightDrive = hardwareMap.get(DcMotor.class, "fr");
        backRightDrive = hardwareMap.get(DcMotor.class, "br");

        // Motor Directions (motorsFlipped swaps them all)
        DcMotor.Direction leftDirection = motorsFlipped ? DcMotor.Direction.FORWARD : DcMotor.Direction.REVERSE;
        DcMotor.Direction rightDirection = motorsFlipped ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD;
        frontLeftDrive.setDirection(leftDirection);
        backLeftDrive.setDirection(leftDirection);
        frontRightDrive.setDirection(rightDirection);
        backRightDrive.setDirection(rightDirection);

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
     * Robot drive parameters for drive method DONT EDIT PLS PLS PLS
     *
     * @param rawX            X joystick input
     * @param rawY            Y joystick input
     * @param rawRx           Turning joystick input
     * @param inputCurve      Int for joystick multiplier curve (ex 1 is linear, 2 is quadratic, 3 cubic)
     */
    // method drive controls the mecanum drive (field centric)
    public void drive(double rawX, double rawY, double rawRx, int inputCurve) {
        // input curve
        double x = curve(rawX, inputCurve);
        double y = curve(rawY, inputCurve);
        double rx = curve(rawRx, inputCurve);

        // get robot direction from IMU
        double botDirection = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // movement relative to robot direction aka Field Centric Driving
        double rotX = x * Math.cos(-botDirection) - y * Math.sin(-botDirection);
        double rotY = x * Math.sin(-botDirection) + y * Math.cos(-botDirection);

        // Denominator scaling to equally put power in each motor
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1.0);

        double flPower = (rotY + rotX + rx) / denominator;
        double blPower = (rotY - rotX + rx) / denominator;
        double frPower = (rotY - rotX - rx) / denominator;
        double brPower = (rotY + rotX - rx) / denominator;

        // put power in motors with speed multiplier
        frontLeftDrive.setPower(flPower);
        backLeftDrive.setPower(blPower);
        frontRightDrive.setPower(frPower);
        backRightDrive.setPower(brPower);
    }

    // Field-centric driving with externally controlled rotation
    public void driveWithRotation(
            double rawX,
            double rawY,
            double rotationPower,
            int inputCurve
    ) {
        double x = Math.copySign(Math.pow(Math.abs(rawX), inputCurve), rawX);
        double y = Math.copySign(Math.pow(Math.abs(rawY), inputCurve), rawY);

        // Do NOT apply joystick curve to PID output
        double rx = Range.clip(rotationPower, -1.0, 1.0);

        // get robot direction from IMU
        double botDirection = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // add the automatic lean fix to the turning
        rx = headingHold(x, y, rx, botDirection);

        // movement relative to robot direction aka Field Centric Driving
        // (fieldOffsetDeg fixes a heading that is turned around, for example by 180)
        double fieldDirection = botDirection + Math.toRadians(fieldOffsetDeg);
        double rotX = x * Math.cos(-fieldDirection) - y * Math.sin(-fieldDirection);
        double rotY = x * Math.sin(-fieldDirection) + y * Math.cos(-fieldDirection);

        setMotors(rotX, rotY, rx);
    }

    public void driveRobotCentric(double rawX, double rawY,
                                  double rawRx, int inputCurve) {
        double x = curve(rawX, inputCurve);
        double y = curve(rawY, inputCurve);
        double rx = curve(rawRx, inputCurve);

        holding = false;
        sinceTurn.reset();

        setMotors(x, y, rx);
    }

    // helper methods

    // makes small stick movements smaller so slow driving is easier to control (input curving)
    private static double curve(double value, int power) {
        return Math.copySign(Math.pow(Math.abs(value), power), value);
    }

    // Heading hold: when driving without turning, keep the robot pointed the same way.
    // A positive turn spins the robot clockwise, but IMU yaw goes up counterclockwise,
    // so the fix is negative when the error is positive.
    private double headingHold(double x, double y, double rx, double yaw) {
        holding = false;
        boolean turning = Math.abs(rx) > turnStickDeadband;
        boolean moving = Math.hypot(x, y) > moveStickDeadband;

        // driver is turning (or hold is off): follow the stick and remember this heading
        if (!holdEnabled || turning) {
            targetHeading = yaw;
            sinceTurn.reset();
            return rx;
        }

        // standing still or just finished a turn: keep following the robot
        if (!moving || sinceTurn.seconds() < settleSeconds) {
            targetHeading = yaw;
            return rx;
        }

        // driving straight: push the robot back toward the remembered heading
        double error = wrapAngle(targetHeading - yaw);
        if (Math.abs(error) < Math.toRadians(holdDeadbandDeg)) {
            error = 0;
        }
        double turnRate = imu.getRobotAngularVelocity(AngleUnit.RADIANS).zRotationRate;
        double fix = headingSign * (-headingKp * error + headingKd * turnRate);
        holding = true;
        return Range.clip(fix, -maxCorrection, maxCorrection);
    }

    // Mecanum math: turns x, y and turning into power for each motor
    private void setMotors(double x, double y, double rx) {
        x *= strafeGain;
        if (turnInverted) {
            rx = -rx;   // flips the stick turn and the lean fix together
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

    // adds the small minimum power and the wheel scale to one motor's power
    private static double finalPower(double power, int wheel) {
        // too small to bother moving
        if (Math.abs(power) < 0.02) {
            return 0.0;
        }
        // gives a sticky wheel enough power to actually start moving
        double boosted = Math.copySign(minPower + (1.0 - minPower) * Math.abs(power), power);
        return Range.clip(boosted * wheelScale[wheel], -1.0, 1.0);
    }

    // keeps an angle between -pi and pi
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

    // get direction
    public double getHeadingDegrees() {
        return Math.toDegrees(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS));
    }
    @SuppressLint("DefaultLocale")
    public String getAnglesDebug() {
        YawPitchRollAngles a = imu.getRobotYawPitchRollAngles();
        return String.format("yaw %.1f  pitch %.1f  roll %.1f",
                a.getYaw(AngleUnit.DEGREES), a.getPitch(AngleUnit.DEGREES), a.getRoll(AngleUnit.DEGREES));
    }

    // Stop all drivetrain motors
    public void stop() {
        frontLeftDrive.setPower(0);
        backLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backRightDrive.setPower(0);
    }
}
