    package org.firstinspires.ftc.teamcode.pedro;

    import com.pedropathing.follower.Follower;
    import com.pedropathing.geometry.BezierLine;
    import com.pedropathing.geometry.Pose;
    import com.pedropathing.paths.PathChain;
    import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
    import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
    import com.qualcomm.robotcore.util.ElapsedTime;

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
     *
    - The parkX and parkY control the park destination coordinates (robot relative)
    - and the parkHeading controls the direction the robots faces
     */
    @Autonomous(name = "Auto Leave Park", group = "Pedro", preselectTeleOp = "Team 4 Teleop")
    public class AutoLeaveParkLeft extends LinearOpMode {
        private static final double parkX = 8;      // length of field is 144 in
        private static final double parkY = 70;       // length of field is 144 in
        private static final double parkHeading = 0;  //direction

        private static final double autoLength = 30.0; // seconds

        private Follower follower;
        private final ElapsedTime autoTimer = new ElapsedTime();

        @Override
        public void runOpMode() {
            follower = Constants.createFollower(hardwareMap);
            Pose start = new Pose(0, 0, 0);
            follower.setStartingPose(start);

            telemetry.addLine("Place robot against the wall in the designated starting area");
            telemetry.addData("Park spot", "x=%.1f y=%.1f", parkX, parkY);
            telemetry.update();

            waitForStart();
            autoTimer.reset();

            Pose parkPose = new Pose(parkX, parkY, parkHeading);

            // Leave the wall and park in the zone
            if (opModeIsActive()) {
                PathChain toPark = follower.pathBuilder()
                        .addPath(new BezierLine(start, parkPose))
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

        //path follower function stuff
        private void followUntilDone(PathChain path, double timeLimitSeconds) {
            double startTime = autoTimer.seconds();
            follower.followPath(path);
            while (opModeIsActive() && follower.isBusy()
                    && autoTimer.seconds() - startTime < timeLimitSeconds) {
                follower.update();
                telemetry.addData("Auto Time Left", "%.1f", Math.max(0.0, autoLength - autoTimer.seconds()));
                telemetry.addData("x", follower.getPose().getX());
                telemetry.addData("y", follower.getPose().getY());
                telemetry.update();
            }
        }
    }