package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * KICKER: one standard (positional) servo that pushes balls into the flywheel.
 *
 * While shooting, it flips back and forth between KICK and REST as fast as the servo can
 * physically travel, so each kick loads one ball. When not shooting it sits at REST (closed).
 *
 * Configure Robot name: "kicker".
 *
 * ANGLES are servo angles in degrees, looking at the shaft:
 *   0 deg = the servo's CENTER (position 0.5, a 1500 us pulse, the middle of its 300 deg travel)
 *   positive = clockwise, negative = counterclockwise.
 *
 * The CLOSED position is the reference: set CLOSED_ANGLE, and the kick is always
 * KICK_SWING degrees from closed (+ = clockwise, - = counterclockwise). Moving CLOSED_ANGLE
 * shifts the whole motion.
 *   Tune 3: closed = -50 deg (was -20, moved 30 deg higher).
 *   Tune 4: kick swing reversed to counterclockwise, so kick = -50 - 80 = -130 deg.
 *   If it swings the wrong way entirely, flip DIRECTION.
 *
 * TUNING (do this with the flywheel OFF):
 *   1. Set KICK_TIME and REST_TIME large (0.5) so you can watch each move.
 *   2. Check the arm stops in the right spots (use the "Kicker Test" OpMode).
 *   3. Lower the two times until the servo just barely reaches each position before
 *      turning around. Too short = it never finishes a full kick.
 */
public class KickerSubsystem {

    // ---- TUNE THESE ----
    public static final double CLOSED_ANGLE = -35.0; // closed (reference): 50 deg counterclockwise of center
    public static final double KICK_SWING = -50.0;   // kick = closed + this (negative = counterclockwise)

    //KICK SHOULD BE -95.0. HOWEVER IN CURRENT TUNING CLOSED_ANGLE IS SET TO BLOCK AND KICK IS SET TO NEUTRAL (-60.0)

    public static final double KICK_TIME = 0.35;     // seconds to swing REST -> KICK (80 deg)
    public static final double REST_TIME = 0.35;     // seconds to swing KICK -> REST (80 deg)
    // FORWARD after robot test 3 (wiring fixed). Flip to REVERSE if it kicks the wrong way.
    public static final Servo.Direction DIRECTION = Servo.Direction.FORWARD;

    // goBILDA 2000-series servo in position mode: 300 deg over a 500-2500 us pulse,
    // center = position 0.5. (Change SERVO_RANGE_DEG if the kicker uses a different servo.)
    public static final double SERVO_RANGE_DEG = 300.0;
    private static final double PWM_MIN_US = 500.0;
    private static final double PWM_MAX_US = 2500.0;

    /** Servo position (0..1) for an angle in degrees from center (+ = clockwise). */
    public static double angleToPosition(double degrees) {
        return 0.5 + degrees / SERVO_RANGE_DEG;
    }

    /** Servo angle in degrees from center for a position (0..1). */
    public static double positionToAngle(double position) {
        return (position - 0.5) * SERVO_RANGE_DEG;
    }

    public static final double REST_ANGLE = CLOSED_ANGLE;               // -50 deg
    public static final double KICK_ANGLE = CLOSED_ANGLE + KICK_SWING;  // -130 deg
    public static final double REST_POSITION = angleToPosition(REST_ANGLE);  // ~0.333
    public static final double KICK_POSITION = angleToPosition(KICK_ANGLE);  // ~0.067

    private final Servo servo;
    private final ElapsedTime timer = new ElapsedTime();
    private boolean kicking = false;   // true = currently at/moving to KICK_POSITION
    private boolean active = false;    // true = cycling (shoot button held)

    public KickerSubsystem(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "kicker");
        widenPwmRange(servo);
        servo.setDirection(DIRECTION);
        rest();
    }

    /** Use the goBILDA servo's full 500-2500 us range so angles match SERVO_RANGE_DEG. */
    public static void widenPwmRange(Servo servo) {
        if (servo instanceof ServoImplEx) {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        }
    }

    /**
     * Call once every loop.
     * @param shoot true while the shoot button is held: kicker cycles KICK/REST nonstop.
     *              false: kicker goes to REST and waits.
     */
    public void update(boolean shoot) {
        if (!shoot) {
            if (active) rest();
            return;
        }

        if (!active) {
            // Just started shooting: kick right away.
            active = true;
            goTo(true);
            return;
        }

        double waitTime = kicking ? KICK_TIME : REST_TIME;
        if (timer.seconds() >= waitTime) {
            goTo(!kicking);
        }
    }

    /** Go to REST and stop cycling. */
    public void rest() {
        active = false;
        goTo(false);
    }

    private void goTo(boolean kick) {
        kicking = kick;
        servo.setPosition(kick ? KICK_POSITION : REST_POSITION);
        timer.reset();
    }

    public boolean isActive() { return active; }
    public boolean isKicking() { return kicking; }
    public double getPosition() { return servo.getPosition(); }
}
