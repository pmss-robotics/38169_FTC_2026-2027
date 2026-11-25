
package org.firstinspires.ftc.teamcode.subsystems;

// FTC OpMode
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

// Motor
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

// Camera
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

// Vision
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

// Camera positioning
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Dashboard
import com.acmerobotics.dashboard.FtcDashboard;

import java.util.List;

@TeleOp(name = "Vision Test")
public class VisionTest extends LinearOpMode {

    // ==========================================
    // 1. VISION VARIABLES
    // ==========================================

    private VisionPortal portal;
    private AprilTagProcessor aprilTag;

    // ==========================================
    // 2. MOTOR VARIABLES
    // ==========================================

    private DcMotorEx aimMotor;

    // Change this to true AFTER testing vision
    private static final boolean ENABLE_MOTOR = false;

    // Motor calibration (PLACEHOLDERS)
    private static final double TICKS_PER_DEGREE = 10.0;

    // Maximum allowed shooter rotation ***** IF THIS IS 60 DEGREES BOTH WAYS CHANGE TO 60 ******
    private static final double MAX_ANGLE = 30.0;

    // ==========================================
    // 3. CAMERA POSITION
    // ==========================================

    // Camera position relative to robot center
    // X = right, Y = forward, Z = up
    // MEASUREMENT IN INCHES
    private static final double CAMERA_X = 0;
    private static final double CAMERA_Y = 4;
    private static final double CAMERA_Z = 10;

    // Camera rotation relative to robot
    private static final double CAMERA_YAW = 0;
    private static final double CAMERA_PITCH = -90;
    private static final double CAMERA_ROLL = 0;

    // ==========================================
    // 4. HIVE OFFSETS
    // ==========================================

    // Position of hive relative to AprilTag
    // These are temporary values to tune at the field.

    private static final double HIVE_OFFSET_X = 0;
    private static final double HIVE_OFFSET_Y = 12;

    // -1 means accept any AprilTag
    // Otherwise enter the desired tag ID.

    private static final int TARGET_TAG_ID = -1;

    @Override
    public void runOpMode() {

        // ==========================================
        // 5. INITIALIZE CAMERA
        // ==========================================

        Position cameraPosition = new Position(
                DistanceUnit.INCH,
                CAMERA_X,
                CAMERA_Y,
                CAMERA_Z,
                0
        );

        YawPitchRollAngles cameraOrientation =
                new YawPitchRollAngles(
                        AngleUnit.DEGREES,
                        CAMERA_YAW,
                        CAMERA_PITCH,
                        CAMERA_ROLL,
                        0
                );

        // Initialize AprilTag processor

        aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(
                        AprilTagGameDatabase.getBioBuzzTagLibrary()
                )
                .setCameraPose(
                        cameraPosition,
                        cameraOrientation
                )
                .setOutputUnits(
                        DistanceUnit.INCH,
                        AngleUnit.DEGREES
                )
                .build();

        // Initialize VisionPortal

        portal = new VisionPortal.Builder()
                .setCamera(
                        hardwareMap.get(
                                WebcamName.class,
                                "Webcam 1"
                        )
                )
                .addProcessor(aprilTag)
                .build();

        // Dashboard camera stream

        FtcDashboard.getInstance()
                .startCameraStream(portal, 30);

        // ==========================================
        // 6. INITIALIZE AIM MOTOR
        // ==========================================

        if (ENABLE_MOTOR) {

            aimMotor = hardwareMap.get(
                    DcMotorEx.class,
                    "aimMotor"
            );

            aimMotor.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );

            aimMotor.setMode(
                    DcMotor.RunMode.STOP_AND_RESET_ENCODER
            );

            aimMotor.setTargetPosition(0);

            aimMotor.setMode(
                    DcMotor.RunMode.RUN_TO_POSITION
            );

            aimMotor.setPower(0.25);
        }

        // ==========================================
        // 7. WAIT FOR CAMERA
        // ==========================================

        telemetry.addLine("Initializing Vision System");
        telemetry.update();

        while (!isStopRequested() &&
                portal.getCameraState() !=
                        VisionPortal.CameraState.STREAMING) {

            sleep(20);
        }

        telemetry.addLine("Vision System Ready");
        telemetry.addData("Motor Enabled", ENABLE_MOTOR);
        telemetry.update();

        waitForStart();

        // ==========================================
        // 8. MAIN LOOP
        // ==========================================

        while (opModeIsActive()) {

            List<AprilTagDetection> detections =
                    aprilTag.getDetections();

            telemetry.addData(
                    "Camera",
                    portal.getCameraState()
            );

            telemetry.addData(
                    "Detections",
                    detections.size()
            );

            // Find the closest valid target tag


            AprilTagDetection targetTag = null;
            AprilTagSingleDetection targetSingleTag = null;
            AprilTagClusterDetection targetCluster = null;

            for (AprilTagDetection detection : detections) {

                if (detection.ftcPose == null) {
                    continue;
                }

                if (detection instanceof AprilTagSingleDetection) {

                    AprilTagSingleDetection single =
                            (AprilTagSingleDetection) detection;

                    if (TARGET_TAG_ID != -1 &&
                            single.id != TARGET_TAG_ID) {
                        continue;
                    }

                    if (targetTag == null ||
                            detection.ftcPose.range <
                                    targetTag.ftcPose.range) {

                        targetTag = detection;
                        targetSingleTag = single;
                        targetCluster = null;
                    }
                }

                else if (detection instanceof AprilTagClusterDetection) {

                    AprilTagClusterDetection cluster =
                            (AprilTagClusterDetection) detection;

                    // Cluster detections don't have individual IDs.
                    // Only accept them when TARGET_TAG_ID is -1.

                    if (TARGET_TAG_ID != -1) {
                        continue;
                    }

                    if (targetTag == null ||
                            detection.ftcPose.range <
                                    targetTag.ftcPose.range) {

                        targetTag = detection;
                        targetSingleTag = null;
                        targetCluster = cluster;
                    }
                }
            }


            // ==========================================
            // 9. PROCESS APRILTAG
            // ==========================================

            if (targetTag != null) {

                double tagX = targetTag.ftcPose.x;
                double tagY = targetTag.ftcPose.y;
                double tagYaw = targetTag.ftcPose.yaw;

                // Convert degrees to radians

                double cameraYawRad =
                        Math.toRadians(CAMERA_YAW);

                double tagYawRobot =
                        CAMERA_YAW + tagYaw;

                double tagYawRobotRad =
                        Math.toRadians(tagYawRobot);

                // ==========================================
                // 10. CAMERA POSITION -> ROBOT POSITION
                // ==========================================

                // Rotate tag position into robot coordinates
                // and account for camera mounting position.

                double robotTagX =
                        CAMERA_X
                                + tagX * Math.cos(cameraYawRad)
                                - tagY * Math.sin(cameraYawRad);

                double robotTagY =
                        CAMERA_Y
                                + tagX * Math.sin(cameraYawRad)
                                + tagY * Math.cos(cameraYawRad);

                // ==========================================
                // 11. CALCULATE HIVE POSITION
                // ==========================================

                // Rotate hive offset using tag orientation.

                double offsetX =
                        HIVE_OFFSET_X * Math.cos(tagYawRobotRad)
                                - HIVE_OFFSET_Y * Math.sin(tagYawRobotRad);

                double offsetY =
                        HIVE_OFFSET_X * Math.sin(tagYawRobotRad)
                                + HIVE_OFFSET_Y * Math.cos(tagYawRobotRad);

                // Hive position relative to robot

                double hiveX = robotTagX + offsetX;
                double hiveY = robotTagY + offsetY;

                // ==========================================
                // 12. CALCULATE SHOOTER ANGLE
                // ==========================================

                double targetAngle = Math.toDegrees(
                        Math.atan2(hiveX, hiveY)
                );

                // Limit rotation

                double limitedAngle = Range.clip(
                        targetAngle,
                        -MAX_ANGLE,
                        MAX_ANGLE
                );

                // ==========================================
                // 13. CONTROL SHOOTER MOTOR
                // ==========================================

                int targetTicks = (int) (
                        limitedAngle * TICKS_PER_DEGREE
                );

                if (ENABLE_MOTOR) {
                    aimMotor.setPower(0.25);
                    aimMotor.setTargetPosition(targetTicks);

                }

                // ==========================================
                // 14. TELEMETRY
                // ==========================================

                telemetry.addLine("--- APRILTAG ---");

                if (targetSingleTag != null) {

                    telemetry.addData("Tag ID", targetSingleTag.id);

                } else if (targetCluster != null) {

                    telemetry.addData(
                            "Tag Cluster",
                            targetCluster.metadata.name
                    );
                }

                telemetry.addData(
                        "Tag X",
                        "%.2f", tagX
                );

                telemetry.addData(
                        "Tag Y",
                        "%.2f", tagY
                );

                telemetry.addData(
                        "Tag Yaw",
                        "%.2f", tagYaw
                );

                telemetry.addLine("--- HIVE POSITION ---");

                telemetry.addData(
                        "Hive X",
                        "%.2f", hiveX
                );

                telemetry.addData(
                        "Hive Y",
                        "%.2f", hiveY
                );

                telemetry.addData(
                        "Target Angle",
                        "%.2f degrees", targetAngle
                );

                telemetry.addLine("--- SHOOTER ---");

                telemetry.addData(
                        "Motor Enabled",
                        ENABLE_MOTOR
                );

                telemetry.addData(
                        "Target Ticks",
                        targetTicks
                );

                if (ENABLE_MOTOR) {
                    telemetry.addData(
                            "Current Ticks",
                            aimMotor.getCurrentPosition()
                    );
                }

            } else {

                telemetry.addLine("No valid target AprilTag");
                telemetry.addLine("Shooter holding last position");

            }

            telemetry.update();

            sleep(20);
        }

        // ==========================================
        // 15. CLEANUP
        // ==========================================

        if (ENABLE_MOTOR) {
            aimMotor.setPower(0);
        }

        portal.close();
    }
}
