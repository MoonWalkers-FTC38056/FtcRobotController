package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.BiobuzzAuto.Alliance;
import org.firstinspires.ftc.teamcode.BiobuzzAuto.StartSide;
import org.firstinspires.vision.VisionPortal;
import org.firstinspires.vision.apriltag.AprilTagDetection;
import org.firstinspires.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Config
public class BiobuzzVision {

    // --- CONFIGURABLE FIELD APRILTAG IDs ---
    public static int RED_GARDEN_TAG_ID = 20;
    public static int RED_FLOWER_TAG_ID = 24;
    public static int BLUE_GARDEN_TAG_ID = 21;
    public static int BLUE_FLOWER_TAG_ID = 23;

    public static double CAMERA_YAW_OFFSET_DEG = 0.0;
    public static boolean ABORT_ON_OPPONENT_TAG = true;

    public enum TagCheckResult {
        MATCHED_EXPECTED,
        MATCHED_ALLIANCE_ONLY,
        WRONG_ALLIANCE_TAG,
        NO_TAG_VISIBLE,
        CAMERA_OFFLINE
    }

    private AprilTagProcessor aprilTagProcessor;
    private VisionPortal visionPortal;
    private boolean cameraAvailable = false;

    public BiobuzzVision(HardwareMap hardwareMap, String webcamName) {
        try {
            WebcamName webcam = hardwareMap.get(WebcamName.class, webcamName);

            aprilTagProcessor = new AprilTagProcessor.Builder()
                    .setDrawTagID(true)
                    .setDrawAxes(true)
                    .build();
            aprilTagProcessor.setDecimation(2);

            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .addProcessor(aprilTagProcessor)
                    .build();

            cameraAvailable = true;
        } catch (Exception e) {
            // Camera unplugged or not in Robot Configuration -> fall back cleanly to
            // IMU-only mode
            aprilTagProcessor = null;
            visionPortal = null;
            cameraAvailable = false;
        }
    }

    public boolean isCameraAvailable() {
        return cameraAvailable;
    }

    public int getExpectedTagId(Alliance alliance, StartSide side) {
        if (alliance == Alliance.RED) {
            return (side == StartSide.GARDEN_SIDE) ? RED_GARDEN_TAG_ID : RED_FLOWER_TAG_ID;
        } else {
            return (side == StartSide.GARDEN_SIDE) ? BLUE_GARDEN_TAG_ID : BLUE_FLOWER_TAG_ID;
        }
    }

    public TagCheckResult verifyAllianceAndSide(Alliance alliance, StartSide side) {
        if (!cameraAvailable || aprilTagProcessor == null) {
            return TagCheckResult.CAMERA_OFFLINE;
        }

        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        if (detections == null || detections.isEmpty()) {
            return TagCheckResult.NO_TAG_VISIBLE;
        }

        int expectedId = getExpectedTagId(alliance, side);
        int otherSameAllianceId = (alliance == Alliance.RED)
                ? ((side == StartSide.GARDEN_SIDE) ? RED_FLOWER_TAG_ID : RED_GARDEN_TAG_ID)
                : ((side == StartSide.GARDEN_SIDE) ? BLUE_FLOWER_TAG_ID : BLUE_GARDEN_TAG_ID);

        int oppGardenId = (alliance == Alliance.RED) ? BLUE_GARDEN_TAG_ID : RED_GARDEN_TAG_ID;
        int oppFlowerId = (alliance == Alliance.RED) ? BLUE_FLOWER_TAG_ID : RED_FLOWER_TAG_ID;

        boolean sawSameAlliance = false;

        for (AprilTagDetection det : detections) {
            if (det.id == expectedId) {
                return TagCheckResult.MATCHED_EXPECTED;
            }
            if (det.id == otherSameAllianceId) {
                sawSameAlliance = true;
            }
            if (det.id == oppGardenId || det.id == oppFlowerId) {
                return TagCheckResult.WRONG_ALLIANCE_TAG;
            }
        }

        return sawSameAlliance ? TagCheckResult.MATCHED_ALLIANCE_ONLY : TagCheckResult.NO_TAG_VISIBLE;
    }

    public boolean isExpectedTagVisible(Alliance alliance, StartSide side) {
        if (!cameraAvailable || aprilTagProcessor == null) {
            return false;
        }
        int expectedId = getExpectedTagId(alliance, side);
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        if (detections == null)
            return false;
        for (AprilTagDetection det : detections) {
            if (det.id == expectedId && det.ftcPose != null) {
                return true;
            }
        }
        return false;
    }

    public double getCorrectedTagBearingDeg(Alliance alliance, StartSide side) {
        if (!cameraAvailable || aprilTagProcessor == null) {
            return 0.0;
        }
        int expectedId = getExpectedTagId(alliance, side);
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        if (detections == null)
            return 0.0;
        for (AprilTagDetection det : detections) {
            if (det.id == expectedId && det.ftcPose != null) {
                return det.ftcPose.bearing + CAMERA_YAW_OFFSET_DEG;
            }
        }
        return 0.0;
    }

    public String getDetectedIdsSummary() {
        if (!cameraAvailable || aprilTagProcessor == null) {
            return "CAMERA OFFLINE (IMU MODE)";
        }
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        if (detections == null || detections.isEmpty()) {
            return "NONE";
        }
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < detections.size(); i++) {
            if (i > 0)
                sb.append(", ");
            sb.append("#").append(detections.get(i).id);
        }
        return sb.toString();
    }

    public void close() {
        if (visionPortal != null) {
            try {
                visionPortal.close();
            } catch (Exception ignored) {
            }
        }
    }
}
