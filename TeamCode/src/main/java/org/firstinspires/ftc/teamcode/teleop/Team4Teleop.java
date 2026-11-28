package org.firstinspires.ftc.teamcode.teleop;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.FlyWheelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.KickerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.Team4Drive;
import org.firstinspires.ftc.teamcode.subsystems.TransferSubsystem;
// import org.firstinspires.ftc.teamcode.subsystems.XAxisMotor;
import org.firstinspires.ftc.teamcode.subsystems.YAxisMotor;

/*
 * TEAM 4 COMPETITION TELEOP (everything on gamepad 1)
 *
 *   Left stick         : field-centric drive (move)
 *   Right stick X      : turn (heading)
 *   Left trigger (hold): shoot, kicker cycles KICK/REST to load balls into the flywheel
 *   Y (tap)            : toggle intake/transfer (one shared motor)
 *   X (tap)            : toggle shooter flywheel
 *   Back (hold)        : reverse intake/transfer + flywheel to clear jams
 *   D-pad up / down    : extend / retract shooter ramp (max 2/3 turn)
 *   D-pad left / right : (unused, no turret X on the robot)
 *   Start (tap)        : re-zero heading (point robot straight away from the drivers first)
 *                        gamepad rumbles once to confirm
 *   Guide (tap)        : SAFETY NET, toggle field-centric <-> robot-centric drive
 *                        (Logitech logo / PS button; the MODE button can't be read by code)
 *                        rumbles 1 blip = field-centric, 2 blips = robot-centric
 *
 * FUTURE (not wired yet):
 *   B                  : blocker toggle
 *   VisionAim toggle   : auto-aim turret with the Limelight, disables D-pad left/right
 */
@TeleOp(name = "Team 4 Teleop", group = "Teleop")
public class Team4Teleop extends LinearOpMode {

    // ---- TUNE THESE ----
    private static final double TELEOP_LENGTH = 120.0;     // teleop match length in seconds
    private static final int INPUT_CURVE = 3;              // 1 linear, 2 quadratic, 3 cubic
    // Drive direction flips (left stick only; turning on the right stick is never flipped)
    private static final boolean REVERSE_FORWARD_BACK = true;  // flip left stick up/down
    private static final boolean REVERSE_STRAFE = true;        // flip left stick left/right
    private static final double SHOOT_RPM = 4500.0;        // flywheel speed when X is on
    private static final double AT_SPEED_TOLERANCE_RPM = 150.0;
    private static final double REVERSE_RPM = 1500.0;      // flywheel speed while Back is held
    private static final double TRIGGER_THRESHOLD = 0.5;   // how far to pull LT to shoot
    private static final double RAMP_DEG_PER_SEC = 120.0;  // ramp servo deg/s while D-pad held (0-240 in ~2 s)
    // private static final double TURRET_POWER = 0.4;        // turret power while D-pad held

    // What a group of mechanisms is currently doing (only send hardware commands on change)
    private enum Mode { OFF, FORWARD, REVERSE }

    private Team4Drive drive;
    private TransferSubsystem transfer;
    private FlyWheelSubsystem flywheel;
    private KickerSubsystem kicker;
    // private XAxisMotor turret;
    private YAxisMotor ramp;
    private final ElapsedTime teleopTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        // FTCLib subsystems register themselves with the scheduler. Clear any left over
        // from a previous OpMode so nothing stale ever runs.
        CommandScheduler.getInstance().reset();

        drive = new Team4Drive(hardwareMap);
        // Intake and transfer share ONE motor ("transfer"), so TransferSubsystem drives both
        transfer = new TransferSubsystem();
        transfer.init(hardwareMap);
        flywheel = new FlyWheelSubsystem(hardwareMap, telemetry);
        kicker = new KickerSubsystem(hardwareMap);
        // turret = new XAxisMotor(hardwareMap, telemetry);  // zeroes turret encoder: start CENTERED
        ramp = new YAxisMotor(hardwareMap, telemetry);    // ramp servo moves to fully DOWN at INIT

        // Toggle states
        boolean intakeOn = false;
        boolean flywheelOn = false;

        // Last loop's button states, so one press only counts once
        boolean lastY = false, lastX = false, lastStart = false, lastGuide = false;

        // Drive safety net + heading reset feedback
        boolean fieldCentric = true;     // Guide toggles to robot-centric if field-centric misbehaves
        int headingResets = 0;           // how many times START re-zeroed the heading
        double lastResetTime = -1;       // match time of the last reset (-1 = never)

        // What we last told the hardware, so we only send commands when something changes
        Mode intakeMode = Mode.OFF;
        Mode flywheelMode = Mode.OFF;
        // boolean turretMoving = false;

        telemetry.addLine("Team 4 Teleop ready");
        telemetry.addLine("Robot facing away from drivers (ramp servo moves DOWN at INIT)");
        telemetry.addData("IMU angles", drive.getAnglesDebug());
        telemetry.update();

        waitForStart();
        teleopTimer.reset();
        drive.resetHeading();
        ElapsedTime loopTimer = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();

            // ---------------- DRIVE ----------------
            if (gamepad1.start && !lastStart) {
                drive.resetHeading();
                headingResets++;
                lastResetTime = teleopTimer.seconds();
                gamepad1.rumble(250);                     // one buzz = heading reset done
            }
            if (gamepad1.guide && !lastGuide) {
                fieldCentric = !fieldCentric;
                gamepad1.rumbleBlips(fieldCentric ? 1 : 2);  // 1 = field-centric, 2 = robot-centric
            }
            double moveX = (REVERSE_STRAFE ? -1.0 : 1.0) * gamepad1.left_stick_x;
            double moveY = (REVERSE_FORWARD_BACK ? -1.0 : 1.0) * -gamepad1.left_stick_y;
            if (fieldCentric) {
                drive.drive(moveX, moveY, gamepad1.right_stick_x, INPUT_CURVE);
            } else {
                drive.driveRobotCentric(moveX, moveY, gamepad1.right_stick_x, INPUT_CURVE);
            }

            // ---------------- TOGGLES ----------------
            if (gamepad1.y && !lastY) intakeOn = !intakeOn;
            if (gamepad1.x && !lastX) flywheelOn = !flywheelOn;

            // ---------------- INTAKE / TRANSFER / FLYWHEEL ----------------
            // Back overrides everything while held; toggles resume when it's released.
            boolean clearing = gamepad1.back;

            Mode wantIntake = clearing ? Mode.REVERSE : (intakeOn ? Mode.FORWARD : Mode.OFF);
            if (wantIntake != intakeMode) {
                intakeMode = wantIntake;
                switch (intakeMode) {
                    case FORWARD: transfer.run();     break;
                    case REVERSE: transfer.reverse(); break;
                    default:      transfer.stop();    break;
                }
            }

            Mode wantFlywheel = clearing ? Mode.REVERSE : (flywheelOn ? Mode.FORWARD : Mode.OFF);
            if (wantFlywheel != flywheelMode) {
                flywheelMode = wantFlywheel;
                switch (flywheelMode) {
                    case FORWARD: flywheel.setVelocityRPM(SHOOT_RPM); break;
                    case REVERSE: flywheel.reverse(REVERSE_RPM);      break;
                    default:      flywheel.stop();                    break;
                }
            }

            // ---------------- SHOOT (kicker) ----------------
            boolean shooting = !clearing && gamepad1.left_trigger > TRIGGER_THRESHOLD;
            kicker.update(shooting);

            // ---------------- RAMP (D-pad up/down) ----------------
            if (gamepad1.dpad_up && !gamepad1.dpad_down) {
                ramp.adjustAngle(RAMP_DEG_PER_SEC * dt);
            } else if (gamepad1.dpad_down && !gamepad1.dpad_up) {
                ramp.adjustAngle(-RAMP_DEG_PER_SEC * dt);
            }

            // ---------------- TURRET (D-pad left/right) ----------------
            // TURRET X IS NOT ON THE ROBOT: everything turret-related is commented out.
            // To bring it back, uncomment every line mentioning "turret" (import, field, init,
            // this block, telemetry, stop) and add "turretMotorX" to the robot config.
            // TODO VisionAim: when VisionAim is on, skip this block and aim from the Limelight.
            // If left/right is backwards, swap true/false below (or flip the motor direction).
            // if (gamepad1.dpad_right && !gamepad1.dpad_left) {
                // turret.movement(TURRET_POWER, true);
                // turretMoving = true;
            // } else if (gamepad1.dpad_left && !gamepad1.dpad_right) {
                // turret.movement(TURRET_POWER, false);
                // turretMoving = true;
            // } else if (turretMoving) {
                // turret.stop();
                // turretMoving = false;
            // }

            // TODO Blocker: B toggles blocker.deploy() / blocker.retract() once BlockerMatthew is fixed.

            lastY = gamepad1.y;
            lastX = gamepad1.x;
            lastStart = gamepad1.start;
            lastGuide = gamepad1.guide;

            // ---------------- TELEMETRY ----------------
            telemetry.addData("DRIVE MODE", fieldCentric ? "FIELD-centric" : "ROBOT-centric (backup)");
            telemetry.addData("Heading reset (START)", headingResets == 0 ? "not pressed yet"
                    : String.format("x%d, last at %.1fs", headingResets, lastResetTime));
            // Live button check: these should flip to PRESSED while you hold the button
            telemetry.addData("Button test", "START %s | GUIDE %s",
                    gamepad1.start ? "PRESSED" : "-", gamepad1.guide ? "PRESSED" : "-");
            telemetry.addData("Heading (deg)", "%.1f", drive.getHeadingDegrees());
            telemetry.addData("Intake/Transfer", clearing ? "REVERSING" : (intakeOn ? "ON" : "off"));
            telemetry.addData("Flywheel", clearing ? "REVERSING"
                    : (!flywheelOn ? "off"
                    : (flywheel.isAtSpeed(AT_SPEED_TOLERANCE_RPM) ? "READY" : "spinning up")));
            telemetry.addData("Kicker", shooting ? "SHOOTING" : "rest");
            flywheel.periodic();  // target / actual RPM
            ramp.periodic();      // ramp angle / servo position
            // turret.periodic();    // turret ticks
            // calculate remaining teleop time
            double timeLeft = Math.max(0.0, TELEOP_LENGTH - teleopTimer.seconds());

            // telemetry display
            telemetry.addData("Time left", "%.1f", timeLeft);
            if (timeLeft <= 20.0) {
                telemetry.addLine("ENDGAME - Return to LOADING ZONE");
            } else if (timeLeft <= 60.0) {
                telemetry.addLine("FLOWERS UNLOCKED (NECTAR allowed)");
            }
            telemetry.update();
        }

        // Make sure nothing keeps running after STOP, and leave the scheduler clean
        transfer.stop();
        flywheel.stop();
        // turret.stop();
        CommandScheduler.getInstance().reset();
    }
}
