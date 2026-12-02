package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/*
 *
- Points: +3 for leave (robot no longer touching the perimeter wall)
-         +5 for park (robot at least somewhat inside the loading zone)
-         Important: Points are assessed by the end of Auto
 *
- Parameters:
-         - parkX
-         - parkY
-         - parkHeading
-         - controlX / controlY (pulls the curve out to avoid obstacles/robots)
 */
@Autonomous(name = "CurveAutoPark", group = "Pedro", preselectTeleOp = "Team 4 Teleop")
public class CurveAutoPark extends LinearOpMode {
    private static final double parkX = 10;        // length of field is 144 in
    private static final double parkY = 90;       // length of field is 144 in
    private static final double parkHeading = 0;  // direction

    // Control point: increase controlX to curve farther forward (+X) around obstacles
    private static final double controlX = 36;
    private static final double controlY = 35;

    private static final double autoLength = 30.0; // seconds

    private Follower follower;
    private final ElapsedTime autoTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        follower = Constants.createFollower(hardwareMap);
        Pose start = new Pose(0, 0, 0);
        follower.setStartingPose(start);

        telemetry.addLine("Place robot against the wall in the designated starting area");
        telemetry.addData("Target", "x=%.1f y=%.1f", parkX, parkY);
        telemetry.update();

        waitForStart();
        autoTimer.reset();

        Pose controlPose = new Pose(controlX, controlY, parkHeading);
        Pose parkPose = new Pose(parkX, parkY, parkHeading);

        // Curve away from the wall/obstacle and park in the zone
        if (opModeIsActive()) {
            PathChain toPark = follower.pathBuilder()
                    .addPath(new BezierCurve(start, controlPose, parkPose))
                    .setConstantHeadingInterpolation(parkHeading)
                    .build();
            followUntilDone(toPark, autoLength - autoTimer.seconds() - 1.0);
        }

        // Hold the park spot till the 30s end of auto
        follower.holdPoint(parkPose);
        while (opModeIsActive() && autoTimer.seconds() < autoLength) {
            follower.update();
            telemetry.addData("Auto Time Left", "%.1f", Math.max(0.0, autoLength - autoTimer.seconds()));
            telemetry.addData("x", follower.getPose().getX());
            telemetry.addData("y", follower.getPose().getY());
            telemetry.update();
        }
    }

    private void followUntilDone(PathChain path, double timeLimitSeconds) {
        double startTime = autoTimer.seconds();
        follower.followPath(path);
        while (opModeIsActive() && follower.isBusy()
                && autoTimer.seconds() - startTime < timeLimitSeconds) {
            follower.update();
            telemetry.addData("Auto Time Left", "%.1f", Math.max(0.0, autoLength - autoTimer.seconds()));
            telemetry.addLine("Get Ready For Auto Transition into Team4Teleop");
            telemetry.addData("x", follower.getPose().getX());
            telemetry.addData("y", follower.getPose().getY());
            telemetry.update();
        }
    }
}