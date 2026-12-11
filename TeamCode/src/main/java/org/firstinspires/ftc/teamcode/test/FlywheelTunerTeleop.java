package org.firstinspires.ftc.teamcode.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.FlyWheelSubsystem;

/*
 * FLYWHEEL TUNER (gamepad 1): tune the shooter's velocity PIDF live, then copy the numbers
 * into FlyWheelSubsystem.java. Uses the same motor setup as FlyWheelSubsystem
 * ("outtakeMotor", REVERSE, FLOAT, RUN_USING_ENCODER, 28 ticks/rev).
 *
 *   A            : spin up to target RPM
 *   B            : stop
 *   Dpad up/down : target RPM +/- 250
 *   Bumpers R/L  : target RPM +/- 50
 *   X            : pick which number to change (P -> I -> D -> F)
 *   Dpad right/left : raise / lower the picked number
 *   Y            : change step size (x10 / x1 / x0.1 / x0.01 style)
 *   BACK (hold 1 s while STOPPED) : auto-find kF (runs flywheel at full power ~2 s)
 *
 * Open FTC Dashboard (192.168.43.1:8080/dash) and graph "targetRPM" and "actualRPM"
 * to see the spin-up curve and the dip when a ball goes through.
 *
 * Tuning order:
 *   1. Auto-find kF (BACK) or set it by hand so the wheel gets close to target with P = 0.
 *   2. Raise P until spin-up is fast and recovery after a shot is quick, but it doesn't
 *      overshoot a lot or oscillate (RPM bouncing up and down).
 *   3. Add a little D only if it overshoots. Leave I at 0 unless it settles below target.
 */
@TeleOp(name = "Flywheel Tuner", group = "Test")
public class FlywheelTunerTeleop extends LinearOpMode {

    // Starting values: copied from FlyWheelSubsystem.java. Update these if you change them there.
    private double kP = 25.0, kI = 0.0, kD = 0.2, kF = 12.0;
    private double targetRPM = 4500.0;

    private static final double TICKS_PER_REV = FlyWheelSubsystem.TICKS_PER_REV;  // 28
    private static final double MAX_RPM = 6000.0;
    private static final double AT_SPEED_TOL_RPM = 50.0;   // "at speed" if within this
    private static final double SHOT_DIP_RPM = 150.0;      // a drop this big = a ball went through

    private static final String[] NAMES = {"P", "I", "D", "F"};
    private static final double[] STEPS = {10.0, 1.0, 0.1, 0.01};

    private DcMotorEx motor;
    private int selected = 0;      // 0=P 1=I 2=D 3=F
    private int stepIndex = 1;     // start at step 1.0
    private boolean spinning = false;

    // Measurements
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private boolean measuringSpinUp = false;
    private double lastSpinUpMs = -1;
    private double peakRPM = 0;          // highest RPM since last spin-up (overshoot)
    private boolean inDip = false;
    private double dipMinRPM = 0;
    private final ElapsedTime dipTimer = new ElapsedTime();
    private double lastDipRPM = -1;      // how far RPM fell on the last shot
    private double lastRecoveryMs = -1;  // how long to get back to speed after the last shot
    private int shotsSeen = 0;

    // Button edge detection
    private boolean prevA, prevB, prevX, prevY, prevUp, prevDown, prevLeft, prevRight, prevLB, prevRB;
    private final ElapsedTime backHeld = new ElapsedTime();
    private boolean prevBack = false;

    @Override
    public void runOpMode() {
        Telemetry t = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        motor = hardwareMap.get(DcMotorEx.class, "outtakeMotor");
        motor.setDirection(DcMotorEx.Direction.REVERSE);   // same as FlyWheelSubsystem
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPIDF();

        t.addLine("Flywheel Tuner ready. Press START.");
        t.addLine("A = spin, B = stop, X = pick P/I/D/F, dpad L/R = change it, Y = step size");
        t.update();
        waitForStart();

        while (opModeIsActive()) {
            handleButtons();

            double actualRPM = motor.getVelocity() * 60.0 / TICKS_PER_REV;
            measure(actualRPM);

            double error = spinning ? targetRPM - actualRPM : 0;
            double volts = batteryVoltage();

            // Numbers for the Dashboard graph
            t.addData("targetRPM", spinning ? targetRPM : 0);
            t.addData("actualRPM", actualRPM);
            t.addData("errorRPM", error);

            t.addLine();
            t.addData("State", spinning ? (Math.abs(error) <= AT_SPEED_TOL_RPM ? "AT SPEED" : "spinning up / recovering") : "STOPPED");
            t.addData("Battery", "%.2f V%s", volts, volts < 12.5 ? "  (low! numbers will be off)" : "");
            t.addLine();
            t.addData("Editing", "%s   step %.2f   (X = next, Y = step)", NAMES[selected], STEPS[stepIndex]);
            t.addLine(String.format("%s P = %.3f", selected == 0 ? ">" : " ", kP));
            t.addLine(String.format("%s I = %.3f", selected == 1 ? ">" : " ", kI));
            t.addLine(String.format("%s D = %.3f", selected == 2 ? ">" : " ", kD));
            t.addLine(String.format("%s F = %.3f", selected == 3 ? ">" : " ", kF));
            t.addLine();
            t.addData("Spin-up time", lastSpinUpMs < 0 ? "-" : String.format("%.0f ms", lastSpinUpMs));
            t.addData("Overshoot", spinning ? String.format("%.0f RPM", Math.max(0, peakRPM - targetRPM)) : "-");
            t.addData("Shots seen", shotsSeen);
            t.addData("Last shot dip", lastDipRPM < 0 ? "-" : String.format("%.0f RPM", lastDipRPM));
            t.addData("Last recovery", lastRecoveryMs < 0 ? "-" : String.format("%.0f ms", lastRecoveryMs));
            t.addLine();
            t.addLine("Put these in FlyWheelSubsystem.java:");
            t.addLine(String.format("  kP = %.3f, kI = %.3f, kD = %.3f;", kP, kI, kD));
            t.addLine(String.format("  kF = %.3f;", kF));
            t.addLine(String.format("  shooter RPM = %.0f", targetRPM));
            t.update();
        }
        motor.setVelocity(0);
    }

    private void handleButtons() {
        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y;
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper;
        boolean back = gamepad1.back;

        if (a && !prevA) startSpin();
        if (b && !prevB) { spinning = false; measuringSpinUp = false; motor.setVelocity(0); }

        double oldTarget = targetRPM;
        if (up && !prevUp) targetRPM += 250;
        if (down && !prevDown) targetRPM -= 250;
        if (rb && !prevRB) targetRPM += 50;
        if (lb && !prevLB) targetRPM -= 50;
        targetRPM = Math.max(0, Math.min(targetRPM, MAX_RPM));
        if (spinning && targetRPM != oldTarget) startSpin();   // re-time spin-up at new target

        if (x && !prevX) selected = (selected + 1) % 4;
        if (y && !prevY) stepIndex = (stepIndex + 1) % STEPS.length;

        if ((right && !prevRight) || (left && !prevLeft)) {
            double delta = (right ? 1 : -1) * STEPS[stepIndex];
            switch (selected) {
                case 0: kP = Math.max(0, kP + delta); break;
                case 1: kI = Math.max(0, kI + delta); break;
                case 2: kD = Math.max(0, kD + delta); break;
                case 3: kF = Math.max(0, kF + delta); break;
            }
            applyPIDF();
        }

        // Hold BACK for 1 second while stopped to auto-find kF
        if (back && !prevBack) backHeld.reset();
        if (back && !spinning && backHeld.seconds() > 1.0) {
            findKF();
            backHeld.reset();
        }

        prevA = a; prevB = b; prevX = x; prevY = y; prevUp = up; prevDown = down;
        prevLeft = left; prevRight = right; prevLB = lb; prevRB = rb; prevBack = back;
    }

    private void startSpin() {
        spinning = true;
        motor.setVelocity(targetRPM * TICKS_PER_REV / 60.0);
        spinUpTimer.reset();
        measuringSpinUp = true;
        peakRPM = 0;
        inDip = false;
    }

    private void measure(double rpm) {
        if (!spinning) return;
        peakRPM = Math.max(peakRPM, rpm);

        // Spin-up: time from pressing A until within tolerance
        if (measuringSpinUp && Math.abs(targetRPM - rpm) <= AT_SPEED_TOL_RPM) {
            lastSpinUpMs = spinUpTimer.milliseconds();
            measuringSpinUp = false;
        }
        if (measuringSpinUp) return;

        // Shot detection: RPM suddenly falls well below target
        if (!inDip && rpm < targetRPM - SHOT_DIP_RPM) {
            inDip = true;
            dipMinRPM = rpm;
            dipTimer.reset();
            shotsSeen++;
        }
        if (inDip) {
            dipMinRPM = Math.min(dipMinRPM, rpm);
            if (Math.abs(targetRPM - rpm) <= AT_SPEED_TOL_RPM) {
                lastDipRPM = targetRPM - dipMinRPM;
                lastRecoveryMs = dipTimer.milliseconds();
                inDip = false;
            }
        }
    }

    /** Runs the flywheel at full power with no PID, measures top speed, sets kF = 32767 / maxTicksPerSec. */
    private void findKF() {
        telemetry.addLine("Finding kF: flywheel going FULL POWER for 2 seconds...");
        telemetry.update();

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(1.0);
        ElapsedTime timer = new ElapsedTime();
        double maxTicks = 0;
        while (opModeIsActive() && timer.seconds() < 2.5) {
            if (timer.seconds() > 1.5) maxTicks = Math.max(maxTicks, motor.getVelocity());  // after it settles
        }
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        if (maxTicks > 0) {
            kF = 32767.0 / maxTicks;
            selected = 3;
        }
        applyPIDF();
    }

    private void applyPIDF() {
        motor.setVelocityPIDFCoefficients(kP, kI, kD, kF);
    }

    private double batteryVoltage() {
        double min = Double.POSITIVE_INFINITY;
        for (VoltageSensor s : hardwareMap.voltageSensor) {
            double v = s.getVoltage();
            if (v > 0) min = Math.min(min, v);
        }
        return min == Double.POSITIVE_INFINITY ? 0 : min;
    }
}