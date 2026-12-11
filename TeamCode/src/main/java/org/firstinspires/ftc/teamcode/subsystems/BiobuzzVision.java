package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.BiobuzzAuto.Alliance;
import org.firstinspires.ftc.teamcode.BiobuzzAuto.StartSide;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Locale;

@Config
public class BiobuzzVision {

    // --- CONFIGURABLE FIELD APRILTAG IDs (Member tags inside each cluster) ---
    public static int RED_GARDEN_TAG_ID = 20;
    public static int RED_FLOWER_TAG_ID = 24;
    public static int BLUE_GARDEN_TAG_ID = 21;
    public static int BLUE_FLOWER_TAG_ID = 23;

    // Optional Cluster Name keywords (matches cluster.name if defined in your
    // AprilTagLibrary)
    public static String RED_GARDEN_CLUSTER_KEY = "RED_GARDEN";
    public static String RED_FLOWER_CLUSTER_KEY = "RED_FLOWER";
    public static String BLUE_GARDEN_CLUSTER_KEY = "BLUE_GARDEN";
    public static String BLUE_FLOWER_CLUSTER_KEY = "BLUE_FLOWER";

    public static double CAMERA_YAW_OFFSET_DEG = 0.0;
    public static boolean ABORT_ON_OPPONENT_TAG = true;

    public enum TagCheckResult {
        MATCHED_EXPECTED, // Sees exact Cluster (or Tag) for selected Alliance + Side
        MATCHED_ALLIANCE_ONLY, // Sees correct Alliance cluster/tag (safe to shoot)
        WRONG_ALLIANCE_TAG, // Sees opponent's cluster/tag! Do NOT shoot!
        NO_TAG_VISIBLE, // No cluster/tag currently in camera frame
        CAMERA_OFFLINE // Webcam unplugged or not configured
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

    private String getExpectedClusterKey(Alliance alliance, StartSide side) {
        if (alliance == Alliance.RED) {
            return (side == StartSide.GARDEN_SIDE) ? RED_GARDEN_CLUSTER_KEY : RED_FLOWER_CLUSTER_KEY;
        } else {
            return (side == StartSide.GARDEN_SIDE) ? BLUE_GARDEN_CLUSTER_KEY : BLUE_FLOWER_CLUSTER_KEY;
        }
    }

    private boolean clusterMatchesId(AprilTagClusterDetection cluster, int targetId) {
        if (cluster.detections == null)
            return false;
        for (AprilTagSingleDetection member : cluster.detections) {
            if (member.id == targetId)
                return true;
        }
        return false;
    }

    private boolean clusterMatchesKey(AprilTagClusterDetection cluster, String key) {
        if (cluster.name == null || key == null || key.isEmpty())
            return false;
        return cluster.name.toUpperCase(Locale.US).contains(key.toUpperCase(Locale.US));
    }

    /**
     * Checks visible AprilTagClusters first (and falls back to
     * AprilTagSingleDetections)
     * to verify Alliance and StartSide before shooting.
     */
    public TagCheckResult verifyAllianceAndSide(Alliance alliance, StartSide side) {
        if (!cameraAvailable || aprilTagProcessor == null) {
            return TagCheckResult.CAMERA_OFFLINE;
        }

        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        if (detections == null || detections.isEmpty()) {
            return TagCheckResult.NO_TAG_VISIBLE;
        }

        int expectedId = getExpectedTagId(alliance, side);
        String expectedKey = getExpectedClusterKey(alliance, side);

        int otherSameAllianceId = (alliance == Alliance.RED)
                ? ((side == StartSide.GARDEN_SIDE) ? RED_FLOWER_TAG_ID : RED_GARDEN_TAG_ID)
                : ((side == StartSide.GARDEN_SIDE) ? BLUE_FLOWER_TAG_ID : BLUE_GARDEN_TAG_ID);
        String otherSameAllianceKey = (alliance == Alliance.RED)
                ? ((side == StartSide.GARDEN_SIDE) ? RED_FLOWER_CLUSTER_KEY : RED_GARDEN_CLUSTER_KEY)
                : ((side == StartSide.GARDEN_SIDE) ? BLUE_FLOWER_CLUSTER_KEY : BLUE_GARDEN_CLUSTER_KEY);

        int oppGardenId = (alliance == Alliance.RED) ? BLUE_GARDEN_TAG_ID : RED_GARDEN_TAG_ID;
        int oppFlowerId = (alliance == Alliance.RED) ? BLUE_FLOWER_TAG_ID : RED_FLOWER_TAG_ID;
        String oppAllianceWord = (alliance == Alliance.RED) ? "BLUE" : "RED";

        boolean sawSameAlliance = false;

        // 1. Prioritize fused multi-tag AprilTagClusterDetection
        for (AprilTagDetection det : detections) {
            if (det instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) det;
                if (clusterMatchesKey(cluster, expectedKey) || clusterMatchesId(cluster, expectedId)) {
                    return TagCheckResult.MATCHED_EXPECTED;
                }
                if (clusterMatchesKey(cluster, otherSameAllianceKey)
                        || clusterMatchesId(cluster, otherSameAllianceId)) {
                    sawSameAlliance = true;
                }
                if (clusterMatchesKey(cluster, oppAllianceWord)
                        || clusterMatchesId(cluster, oppGardenId)
                        || clusterMatchesId(cluster, oppFlowerId)) {
                    return TagCheckResult.WRONG_ALLIANCE_TAG;
                }
            }
        }

        // 2. Fallback to individual AprilTagSingleDetection
        for (AprilTagDetection det : detections) {
            if (det instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) det;
                if (single.id == expectedId) {
                    return TagCheckResult.MATCHED_EXPECTED;
                }
                if (single.id == otherSameAllianceId) {
                    sawSameAlliance = true;
                }
                if (single.id == oppGardenId || single.id == oppFlowerId) {
                    return TagCheckResult.WRONG_ALLIANCE_TAG;
                }
            }
        }

        return sawSameAlliance ? TagCheckResult.MATCHED_ALLIANCE_ONLY : TagCheckResult.NO_TAG_VISIBLE;
    }

    /**
     * Returns true if the expected Cluster (or fallback Single Tag) is visible with
     * valid pose data.
     */
    public boolean isExpectedTagVisible(Alliance alliance, StartSide side) {
        if (!cameraAvailable || aprilTagProcessor == null) {
            return false;
        }
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        if (detections == null)
            return false;

        int expectedId = getExpectedTagId(alliance, side);
        String expectedKey = getExpectedClusterKey(alliance, side);

        for (AprilTagDetection det : detections) {
            if (det instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) det;
                if ((clusterMatchesKey(cluster, expectedKey) || clusterMatchesId(cluster, expectedId))
                        && cluster.ftcPose != null) {
                    return true;
                }
            }
        }

        for (AprilTagDetection det : detections) {
            if (det instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) det;
                if (single.id == expectedId && single.ftcPose != null) {
                    return true;
                }
            }
        }
        return false;
    }

    /**
     * Returns the fused cluster bearing (preferred) or single-tag bearing in
     * degrees (left = +)
     * plus CAMERA_YAW_OFFSET_DEG.
     */
    public double getCorrectedTagBearingDeg(Alliance alliance, StartSide side) {
        if (!cameraAvailable || aprilTagProcessor == null) {
            return 0.0;
        }
        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();
        if (detections == null)
            return 0.0;

        int expectedId = getExpectedTagId(alliance, side);
        String expectedKey = getExpectedClusterKey(alliance, side);

        // 1. Use fused multi-tag cluster pose if available
        for (AprilTagDetection det : detections) {
            if (det instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) det;
                AprilTagPoseFtc pose = cluster.ftcPose;
                if ((clusterMatchesKey(cluster, expectedKey) || clusterMatchesId(cluster, expectedId))
                        && pose != null) {
                    return pose.bearing + CAMERA_YAW_OFFSET_DEG;
                }
            }
        }

        // 2. Fallback to single tag pose
        for (AprilTagDetection det : detections) {
            if (det instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) det;
                AprilTagPoseFtc pose = single.ftcPose;
                if (single.id == expectedId && pose != null) {
                    return pose.bearing + CAMERA_YAW_OFFSET_DEG;
                }
            }
        }
        return 0.0;
    }

    /**
     * Summarizes visible clusters and individual tags for Driver Station telemetry.
     */
    public String getDetectedIdsSummary() {
        if (!cameraAvailable || aprilTagProcessor == null) {
            return "CAMERA OFFLINE (IMU MODE)";
        }
        List detections = aprilTagProcessor.getDetections();
        if (detections == null || detections.isEmpty()) {
            return "NONE";
        }
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < detections.size(); i++) {
            if (i > 0)
                sb.append(", ");
            AprilTagDetection det = detections.get(i);
            if (det instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) det;
                String label = (cluster.name != null && !cluster.name.isEmpty()) ? cluster.name : "Cluster";
                int count = (cluster.detections != null) ? cluster.detections.size() : 0;
                sb.append("[").append(label).append(" (").append(count).append(" tags)]");
            } else if (det instanceof AprilTagSingleDetection) {
                sb.append("#").append(((AprilTagSingleDetection) det).id);
            }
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