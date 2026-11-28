package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * BIOBUZZ AUTO: leave the wall and park in the loading zone, in FIELD coordinates.
 * Pedro 2.1.2 calls, the same ones your earlier auto files use.
 *
 * Points: +3 LEAVE (robot no longer touching the perimeter wall)
 *         +5 AUTO PARK (robot at least partly inside the loading zone)
 * Both are judged at the END of AUTO, so the robot must be there and at rest at 30 s.
 *
 * Field coordinates (inches): x and y run from 0 to 144, with the origin at a corner of the
 * field. Heading is in radians: 0 faces +x, PI/2 faces +y, PI faces -x.
 *
 * This is the shared code. The two small files AutoLeaveParkRight and AutoLeaveParkLeft only
 * provide the start, control and park points. Edit the numbers in AutoLeaveParkRight.
 */
public abstract class AutoLeaveParkBase extends LinearOpMode {

    protected static final double FIELD_SIZE = 144.0;
    protected static final double AUTO_LENGTH = 30.0; // seconds

    /** Where the robot starts. Heading is the way the robot faces. */
    protected abstract Pose startPose();

    /** Bends the path. It is not a place the robot visits. Use the start pose's x and y for a straight line. */
    protected abstract Pose controlPoint();

    /** Where the robot ends. Part of it must be inside the loading zone. */
    protected abstract Pose parkPose();

    /**
     * The same point on the opposite side of the field. The BIOBUZZ field is turned half a
     * turn between alliances (not mirrored), so x and y flip and the heading turns 180 degrees.
     */
    protected static Pose rotated(Pose p) {
        return new Pose(FIELD_SIZE - p.getX(), FIELD_SIZE - p.getY(), p.getHeading() + Math.PI);
    }

    private Follower follower;
    private final ElapsedTime autoTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        Pose start = startPose();
        Pose control = controlPoint();
        Pose park = parkPose();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(start);

        PathChain toPark = follower.pathBuilder()
                .addPath(new BezierCurve(start, control, park))
                .setConstantHeadingInterpolation(park.getHeading())
                .build();

        telemetry.addLine("Place the robot touching the wall on its start spot.");
        telemetry.addData("Start", "x=%.1f y=%.1f heading=%.0f deg",
                start.getX(), start.getY(), Math.toDegrees(start.getHeading()));
        telemetry.addData("Park", "x=%.1f y=%.1f heading=%.0f deg",
                park.getX(), park.getY(), Math.toDegrees(park.getHeading()));
        telemetry.update();

        waitForStart();
        autoTimer.reset();

        // Leave the wall and drive to the park spot. Stop one second early on a stall.
        if (opModeIsActive()) {
            followUntilDone(toPark, AUTO_LENGTH - autoTimer.seconds() - 1.0);
        }

        // Hold the park spot until AUTO ends. Points are judged at the end.
        follower.holdPoint(park);
        while (opModeIsActive() && autoTimer.seconds() < AUTO_LENGTH) {
            follower.update();
            showTelemetry();
        }
    }

    /** Follows a path until it finishes or the time limit passes. */
    private void followUntilDone(PathChain path, double timeLimitSeconds) {
        double startTime = autoTimer.seconds();
        follower.followPath(path);
        while (opModeIsActive() && follower.isBusy()
                && autoTimer.seconds() - startTime < timeLimitSeconds) {
            follower.update();
            showTelemetry();
        }
    }

    private void showTelemetry() {
        telemetry.addData("Auto time left", "%.1f", Math.max(0.0, AUTO_LENGTH - autoTimer.seconds()));
        telemetry.addData("x", "%.1f", follower.getPose().getX());
        telemetry.addData("y", "%.1f", follower.getPose().getY());
        telemetry.addData("heading (deg)", "%.0f", Math.toDegrees(follower.getPose().getHeading()));
        telemetry.update();
    }
}