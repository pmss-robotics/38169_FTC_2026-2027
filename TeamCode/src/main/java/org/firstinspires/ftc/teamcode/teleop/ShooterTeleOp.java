package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
@TeleOp(name="Shooter Teleop", group="Linear OpMode")
public class ShooterTeleOp extends LinearOpMode {
    private ElapsedTime runtime = new ElapsedTime();
    // declare OpMode for the shooter
    private DcMotor shooterMotor = null;
    private boolean shooterOn = false;
    private boolean previousA = false;
    @Override
    public void runOpMode() {
        // match to the name on the control hub                  this👇
        // shooter name
        shooterMotor = hardwareMap.get(DcMotor.class, "shooter");

        // shooter direction set
        shooterMotor.setDirection(DcMotor.Direction.FORWARD);

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {


            // Show the stuff
            telemetry.addData("Status", "Run Time: " + runtime.toString());
            telemetry.addData("Shooter Power", shooterMotor.getPower());
            telemetry.update();

            //the shooter button check
            // Shooter controls
            /* game pad 2 is for another driver to run it if we dont want a second driver just make it
            game pad 1 like the wheels*/
            if (gamepad1.a && !previousA) {
                shooterOn = !shooterOn;
            }

            previousA = gamepad1.a;

            if (shooterOn) {
                shooterMotor.setPower(1.0);
            } else {
                shooterMotor.setPower(0.0);
            }
        }
    }}
