package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name="ShootAutoPark", group="Pedro", preselectTeleOp = "Team 4 Teleop")
public class ShootAutoPark extends LinearOpMode {
    //robot starts in coordinates 0, 0

    //shooting pose setup
    private static final double shootX = 5;
    private static final double shootY = 45;
    private static final double shootHeading = 0;

    //shoot position control setup
    private static final double shootControl = 0;

    //end position setup
    private static final double endX = 10;
    private static final double endY = 90;
    private static final double endHeading = 0;


    @Override
    public void runOpMode(){

    }
}
