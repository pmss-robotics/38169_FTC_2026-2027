package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

import java.util.ArrayList;
import java.util.Collections;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

@TeleOp(name = "BIOBUZZ Hive Targeting", group = "Vision")
public class HiveTargetingTeleOp extends LinearOpMode {

    // ==========================================
    // 1. CONFIGURATION
    // ==========================================

    private static final int APRILTAG_PIPELINE = 3;

    private static final int DRIVE_CURVE = 2;

    // Actual AprilTag IDs grouped by HIVE cluster.
    private static final int[][] HIVE_CLUSTER_TAG_IDS = {
            {30, 31, 32, 33},
            {34, 35, 36, 37},
            {38, 39, 40, 41},
            {42, 43, 44, 45}
    };

    private static final String[] HIVE_NAMES = {
            "RED SCOREBOARD HIVE",
            "RED AUDIENCE HIVE",
            "BLUE AUDIENCE HIVE",
            "BLUE SCOREBOARD HIVE"
    };

    // ==========================================
    // 2. TARGETING SETTINGS
    // ==========================================

    private static final double TURN_KP = 0.02;

    private static final double MAX_TURN_POWER = 0.25;

    private static final double MIN_TURN_POWER = 0.06;

    private static final double ANGLE_TOLERANCE = 1.5;

    private static final long MAX_RESULT_AGE_MS = 200;

    private static final long TARGET_LOSS_TIMEOUT_MS = 150;

    private long targetLossStartTime = -1;

    // ==========================================
    // 3. HARDWARE
    // ==========================================

    private Limelight3A limelight;

    private Team4Drive drive;

    // ==========================================
    // 4. TARGETING STATE
    // ==========================================

    private boolean targetingEnabled = false;

    private boolean previousButtonState = false;

    private boolean targetFound = false;

    private double targetAngle = 0;

    private double rotationPower = 0;

    private int selectedCluster = -1;

    // Distance to the selected HIVE, in meters.
    private double selectedClusterDistance = Double.POSITIVE_INFINITY;

    // ==========================================
    // 5. CLUSTER DATA
    // ==========================================

    private static class ClusterStats {

        // One camera-to-tag distance for each visible tag in this HIVE.
        List<Double> distances = new ArrayList<>();

        double totalAngle = 0;

        int count = 0;

        void add(double distance, double angle) {
            distances.add(distance);
            totalAngle += angle;
            count++;
        }

        // Median is less affected by one inaccurate tag measurement.
        double getMedianDistance() {
            if (distances.isEmpty()) {
                return Double.POSITIVE_INFINITY;
            }

            List<Double> sortedDistances = new ArrayList<>(distances);
            Collections.sort(sortedDistances);

            int middle = sortedDistances.size() / 2;

            if (sortedDistances.size() % 2 == 1) {
                return sortedDistances.get(middle);
            }

            return (sortedDistances.get(middle - 1)
                    + sortedDistances.get(middle)) / 2.0;
        }

        double getCenterAngle() {
            return count == 0 ? 0 : totalAngle / count;
        }
    }

    // ==========================================
    // 6. INITIALIZATION
    // ==========================================

    @Override
    public void runOpMode() {

        drive = new Team4Drive(hardwareMap);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.setPollRateHz(50);

        limelight.pipelineSwitch(APRILTAG_PIPELINE);

        limelight.start();

        telemetry.addLine("BIOBUZZ VISION INITIALIZING");

        telemetry.addLine("Limelight 3A");

        telemetry.update();

        waitForStart();

        // ==========================================
        // 7. MAIN LOOP
        // ==========================================

        try {

            while (opModeIsActive()) {

                // ----------------------------------
                // A. TARGETING BUTTON TOGGLE
                // ----------------------------------

                boolean buttonPressed = gamepad1.a;

                if (buttonPressed && !previousButtonState) {

                    targetingEnabled = !targetingEnabled;

                    // Reset controller when toggling
                    rotationPower = 0;

                    if (targetingEnabled) {
                        targetLossStartTime = System.currentTimeMillis();
                    } else {
                        targetLossStartTime = -1;
                    }
                }

                previousButtonState = buttonPressed;

                // ----------------------------------
                // B. READ LIMELIGHT
                // ----------------------------------

                LLResult result = limelight.getLatestResult();

                targetFound = false;

                selectedCluster = -1;

                selectedClusterDistance = Double.POSITIVE_INFINITY;

                targetAngle = 0;

                rotationPower = 0;

                boolean freshResult =
                        result != null &&
                                result.isValid() &&
                                result.getPipelineIndex() == APRILTAG_PIPELINE &&
                                result.getStaleness() >= 0 &&
                                result.getStaleness() <= MAX_RESULT_AGE_MS;

                if (targetingEnabled && freshResult) {

                    processClusters(result);
                }

                // ----------------------------------
                // C. AUTOMATIC TARGETING SHUTOFF
                // ----------------------------------

                if (targetingEnabled) {

                    if (targetFound) {

                        // Reset loss timer while a HIVE is visible
                        targetLossStartTime = -1;

                        rotationPower = calculateRotation(targetAngle);

                    } else {

                        // Start timer when no HIVE can be seen
                        if (targetLossStartTime == -1) {

                            targetLossStartTime = System.currentTimeMillis();
                        }

                        // Automatically disable targeting after losing the HIVE
                        if (System.currentTimeMillis() - targetLossStartTime
                                >= TARGET_LOSS_TIMEOUT_MS) {

                            targetingEnabled = false;

                            targetLossStartTime = -1;

                            rotationPower = 0;
                        }
                    }
                }

                // ----------------------------------
                // D. FIELD-CENTRIC DRIVE
                // ----------------------------------

                double forward = -gamepad1.left_stick_y;

                double strafe = gamepad1.left_stick_x;

                if (targetingEnabled) {

                    // Vision controls rotation.
                    // Driver still controls translation.

                    drive.driveWithRotation(
                            strafe,
                            forward,
                            rotationPower,
                            DRIVE_CURVE
                    );

                } else {

                    // Original driver-controlled rotation

                    drive.drive(
                            strafe,
                            forward,
                            gamepad1.right_stick_x,
                            DRIVE_CURVE
                    );
                }

                // ----------------------------------
                // E. TELEMETRY
                // ----------------------------------

                telemetry.addData(
                        "Targeting",
                        targetingEnabled ? "ON" : "OFF"
                );

                telemetry.addData(
                        "Limelight",
                        result != null && result.isValid()
                                ? "CONNECTED / VALID RESULT"
                                : "NO VALID RESULT"
                );

                telemetry.addData(
                        "Target Found",
                        targetFound
                );

                if (targetFound) {

                    telemetry.addData(
                            "Selected HIVE",
                            HIVE_NAMES[selectedCluster]
                    );

                    telemetry.addData(
                            "HIVE Distance",
                            "%.3f meters",
                            selectedClusterDistance
                    );

                    telemetry.addData(
                            "Target Angle",
                            "%.2f degrees",
                            targetAngle
                    );

                    telemetry.addData(
                            "Rotation Power",
                            "%.3f",
                            rotationPower
                    );
                }

                telemetry.addData(
                        "Robot Heading",
                        "%.2f",
                        drive.getHeadingDegrees()
                );

                telemetry.addData(
                        "Button",
                        "A = Toggle Targeting"
                );

                telemetry.update();

                idle();
            }

        } finally {

            drive.stop();

            limelight.stop();
        }
    }

    // ==========================================
    // 8. IDENTIFY AND SELECT CLOSEST CLUSTER
    // ==========================================

    private void processClusters(LLResult result) {

        List<LLResultTypes.FiducialResult> tags =
                result.getFiducialResults();

        ClusterStats[] clusters =
                new ClusterStats[HIVE_CLUSTER_TAG_IDS.length];

        for (int i = 0; i < clusters.length; i++) {
            clusters[i] = new ClusterStats();
        }

        // Group detected AprilTags by their HIVE cluster.
        // Use each tag's 3D camera-space pose to calculate its distance.
        for (LLResultTypes.FiducialResult tag : tags) {

            int tagID = tag.getFiducialId();

            int clusterIndex = findClusterIndex(tagID);

            if (clusterIndex == -1) {
                continue;
            }

            Pose3D tagPose = tag.getTargetPoseCameraSpace();

            if (tagPose == null) {
                continue;
            }

            Position position =
                    tagPose.getPosition().toUnit(DistanceUnit.METER);

            double x = position.x;
            double y = position.y;
            double z = position.z;

            double distance = Math.sqrt(
                    x * x + y * y + z * z
            );

            double angle = tag.getTargetXDegrees();

            if (!Double.isFinite(distance) ||
                    distance <= 0 ||
                    !Double.isFinite(angle)) {
                continue;
            }

            clusters[clusterIndex].add(distance, angle);
        }

        // Select the visible HIVE with the smallest median tag distance.
        double closestDistance = Double.POSITIVE_INFINITY;

        for (int i = 0; i < clusters.length; i++) {

            if (clusters[i].count == 0) {
                continue;
            }

            double hiveDistance =
                    clusters[i].getMedianDistance();

            if (hiveDistance < closestDistance) {
                closestDistance = hiveDistance;
                selectedCluster = i;
            }
        }

        // Aim toward the center bearing of the selected HIVE.
        if (selectedCluster != -1) {

            targetAngle =
                    clusters[selectedCluster].getCenterAngle();

            selectedClusterDistance = closestDistance;

            targetFound = true;
        }
    }

    // ==========================================
    // 9. TAG ID -> HIVE CLUSTER
    // ==========================================

    private int findClusterIndex(int tagID) {

        for (int i = 0; i < HIVE_CLUSTER_TAG_IDS.length; i++) {

            for (int id : HIVE_CLUSTER_TAG_IDS[i]) {

                if (id == tagID) {
                    return i;
                }
            }
        }

        return -1;
    }

    // ==========================================
    // 10. ROTATION CONTROLLER
    // ==========================================

    private double calculateRotation(double angle) {

        // Stop rotating when aligned

        if (Math.abs(angle) < ANGLE_TOLERANCE) {

            return 0;
        }

        // Proportional controller

        double output = angle * TURN_KP;

        // Limit maximum rotation

        output = Math.max(
                -MAX_TURN_POWER,
                Math.min(MAX_TURN_POWER, output)
        );

        // Minimum power to overcome drivetrain friction

        if (Math.abs(output) < MIN_TURN_POWER) {

            output = Math.copySign(
                    MIN_TURN_POWER,
                    output
            );
        }

        return output;
    }
}