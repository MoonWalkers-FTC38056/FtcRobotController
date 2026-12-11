package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.fsm.FsmEngine;
import org.firstinspires.ftc.teamcode.subsystems.BiobuzzHardware;
import org.firstinspires.ftc.teamcode.subsystems.BiobuzzVision;
import org.firstinspires.ftc.teamcode.subsystems.BiobuzzVision.TagCheckResult;

@Config
@Autonomous(name = "BIOBUZZ All-Sides FSM Auto", group = "Autonomous")
public class BiobuzzAuto extends LinearOpMode {

        public enum Alliance {
                RED, BLUE
        }

        public enum StartSide {
                GARDEN_SIDE, FLOWER_SIDE
        }

        public static Alliance selectedAlliance = Alliance.RED;
        public static StartSide selectedSide = StartSide.GARDEN_SIDE;
        public static String WEBCAM_NAME = "Webcam 1";

        // Speed, Pre-Spin & Match Safety Clock Constants
        public static double DRIVE_SPEED = 0.65;
        public static double COLLECT_SPEED = 0.45;
        public static double TURN_SPEED = 0.60;
        public static double DRIVE_PRESPIN_RATIO = 0.85;
        public static double FORCE_PARK_TIME_SEC = 25.5;

        // --- GARDEN SIDE GEOMETRY (Red Relative IMU: 0 deg = straight off wall) ---
        public static double GARDEN_OUT_IN = 25.0;
        public static double GARDEN_SHOOT_DEG = -25.0;
        public static double GARDEN_COLLECT_APP_DEG = 126.9;
        public static double GARDEN_COLLECT_APP_IN = 30.0;
        public static double GARDEN_COLLECT_SWEEP_DEG = 90.0;
        public static double GARDEN_COLLECT_SWEEP_IN = 14.1;
        public static double GARDEN_RETURN_DEG = -62.2;
        public static double GARDEN_RETURN_IN = 42.9;
        public static double GARDEN_PARK_DEG = 62.2;
        public static double GARDEN_PARK_IN = 42.9;

        // --- FLOWER SIDE GEOMETRY (Red Relative IMU: 0 deg = straight off wall) ---
        public static double FLOWER_OUT_IN = 15.0;
        public static double FLOWER_LANE_TURN_DEG = -90.0;
        public static double FLOWER_LANE_OVER_IN = 18.0;
        public static double FLOWER_LANE_DOWN_IN = 66.0;
        public static double FLOWER_SHOOT_DEG = 90.0;
        public static double FLOWER_COLLECT_APP_DEG = 180.0;
        public static double FLOWER_COLLECT_APP_IN = 54.0;
        public static double FLOWER_COLLECT_SWEEP_DEG = -130.6;
        public static double FLOWER_COLLECT_SWEEP_IN = 18.4;
        public static double FLOWER_RETURN_DEG = 12.0;
        public static double FLOWER_RETURN_IN = 67.5;
        public static double FLOWER_PARK_DEG = -106.7;
        public static double FLOWER_PARK_IN = 20.9;

        public enum AutoState {
                // Initial Move & Aim
                DRIVE_OUT_1,
                TURN_TO_LANE,
                DRIVE_LANE_OVER,
                TURN_DOWN_LANE,
                DRIVE_LANE_DOWN,
                AIM_FIRST_SHOT,
                RECOVER_DRIVE,

                // Preload AprilTag Check & Shot
                SPINUP_AND_VERIFY,
                FIRE_PRELOADS,

                // Collect Cycle
                TURN_TO_COLLECT_APP,
                DRIVE_TO_COLLECT_APP,
                TURN_TO_COLLECT_SWEEP,
                DRIVE_COLLECT_SWEEP,

                // Second Shot
                TURN_TO_SHOOT_POS,
                RETURN_TO_SHOOT_POS,
                AIM_SECOND_SHOT,
                SPINUP_AND_VERIFY_SECOND,
                FIRE_SECOND_VOLLEY,

                // Recovery & Park
                RECOVER_TO_PARK,
                TURN_TO_PARK,
                DRIVE_TO_PARK,
                SAFE_IDLE
        }

        private BiobuzzHardware robot;
        private BiobuzzVision vision;
        private double lockedRecoveryHeading = 0.0;
        private boolean parkBailoutTriggered = false;
        private TagCheckResult lastTagStatus = TagCheckResult.NO_TAG_VISIBLE;
        private final ElapsedTime autoTimer = new ElapsedTime();

        private double allianceHeading(double redRelativeDeg) {
                return robot.normalizeAngle((selectedAlliance == Alliance.RED) ? redRelativeDeg : -redRelativeDeg);
        }

        private boolean isParkingOrDone(AutoState state) {
                return state == AutoState.RECOVER_TO_PARK
                                || state == AutoState.TURN_TO_PARK
                                || state == AutoState.DRIVE_TO_PARK
                                || state == AutoState.SAFE_IDLE;
        }

        private void updateParallelSubsystems(AutoState state, double targetFlywheelTps) {
                if (state == AutoState.SAFE_IDLE) {
                        robot.setIntake(0.0);
                        robot.setFlywheelVelocity(0.0);
                        return;
                }

                // 1. INTAKE: Always running EXCEPT while actively shooting
                boolean isShooting = (state == AutoState.FIRE_PRELOADS || state == AutoState.FIRE_SECOND_VOLLEY);
                robot.setIntake(isShooting ? 0.0 : 1.0);

                // 2. LAUNCHER: Pre-spin during approach drives; 100% target TPS when
                // aiming/verifying/firing
                switch (state) {
                        case AIM_FIRST_SHOT:
                        case SPINUP_AND_VERIFY:
                        case FIRE_PRELOADS:
                        case AIM_SECOND_SHOT:
                        case SPINUP_AND_VERIFY_SECOND:
                        case FIRE_SECOND_VOLLEY:
                                robot.setFlywheelVelocity(targetFlywheelTps);
                                break;

                        case DRIVE_OUT_1:
                        case TURN_TO_LANE:
                        case DRIVE_LANE_OVER:
                        case TURN_DOWN_LANE:
                        case DRIVE_LANE_DOWN:
                        case RECOVER_DRIVE:
                        case TURN_TO_SHOOT_POS:
                        case RETURN_TO_SHOOT_POS:
                                robot.setFlywheelVelocity(targetFlywheelTps * DRIVE_PRESPIN_RATIO);
                                break;

                        default:
                                robot.setFlywheelVelocity(0.0);
                                break;
                }
        }

        @Override
        public void runOpMode() {
                robot = new BiobuzzHardware(hardwareMap, true);
                vision = new BiobuzzVision(hardwareMap, WEBCAM_NAME);

                boolean lastX = false, lastB = false, lastA = false, lastY = false;

                while (!isStarted() && !isStopRequested()) {
                        if (gamepad1.x && !lastX)
                                selectedAlliance = Alliance.RED;
                        if (gamepad1.b && !lastB)
                                selectedAlliance = Alliance.BLUE;
                        lastX = gamepad1.x;
                        lastB = gamepad1.b;

                        if (gamepad1.a && !lastA)
                                selectedSide = StartSide.GARDEN_SIDE;
                        if (gamepad1.y && !lastY)
                                selectedSide = StartSide.FLOWER_SIDE;
                        lastA = gamepad1.a;
                        lastY = gamepad1.y;

                        TagCheckResult preMatchCheck = vision.verifyAllianceAndSide(selectedAlliance, selectedSide);
                        int expectedTag = vision.getExpectedTagId(selectedAlliance, selectedSide);

                        telemetry.addLine("=== BIOBUZZ AUTO CONFIGURATION + APRILTAG CHECK ===");
                        telemetry.addData("Alliance [X=Red | B=Blue]", selectedAlliance);
                        telemetry.addData("Start Side [A=Garden | Y=Flower]", selectedSide);
                        telemetry.addData("Expected Tag ID", "#%d | Visible: [%s]", expectedTag,
                                        vision.getDetectedIdsSummary());
                        telemetry.addData("Vision Verification", preMatchCheck);
                        telemetry.addData("Battery | IMU", "%.2f V | %.1f deg", robot.getBatteryVoltage(),
                                        robot.getHeading());
                        telemetry.addLine("----------------------------------");
                        telemetry.addLine("Place robot back against perimeter wall on selected side.");
                        telemetry.update();
                }

                if (isStopRequested()) {
                        vision.close();
                        return;
                }

                robot.imu.resetYaw();
                autoTimer.reset();

                final boolean isGarden = (selectedSide == StartSide.GARDEN_SIDE);
                final double targetFlywheelTps = isGarden
                                ? BiobuzzHardware.GARDEN_SHOT_TPS
                                : BiobuzzHardware.FLOWER_SHOT_TPS;

                final double shootHeading = allianceHeading(isGarden ? GARDEN_SHOOT_DEG : FLOWER_SHOOT_DEG);
                final double collectAppHeading = allianceHeading(
                                isGarden ? GARDEN_COLLECT_APP_DEG : FLOWER_COLLECT_APP_DEG);
                final double collectSweepHeading = allianceHeading(
                                isGarden ? GARDEN_COLLECT_SWEEP_DEG : FLOWER_COLLECT_SWEEP_DEG);
                final double returnHeading = allianceHeading(isGarden ? GARDEN_RETURN_DEG : FLOWER_RETURN_DEG);
                final double parkHeading = allianceHeading(isGarden ? GARDEN_PARK_DEG : FLOWER_PARK_DEG);

                FsmEngine<AutoState> fsm = new FsmEngine<>(
                                AutoState.DRIVE_OUT_1,
                                AutoState.SAFE_IDLE,
                                robot::stopMotors);

                // --- STEP 1: DRIVE TO FIRST SHOOTING SPOT ---
                fsm.register(AutoState.DRIVE_OUT_1)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.driveStraight(isGarden ? GARDEN_OUT_IN : FLOWER_OUT_IN, DRIVE_SPEED,
                                                0.0),
                                                isGarden ? AutoState.AIM_FIRST_SHOT : AutoState.TURN_TO_LANE)
                                .withTimeout(3.5, AutoState.RECOVER_DRIVE, AutoState.AIM_FIRST_SHOT);

                fsm.register(AutoState.TURN_TO_LANE)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.turnToAngle(allianceHeading(FLOWER_LANE_TURN_DEG), TURN_SPEED),
                                                AutoState.DRIVE_LANE_OVER)
                                .withTimeout(2.5, AutoState.RECOVER_DRIVE, AutoState.DRIVE_LANE_OVER);

                fsm.register(AutoState.DRIVE_LANE_OVER)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.driveStraight(FLOWER_LANE_OVER_IN, DRIVE_SPEED,
                                                allianceHeading(FLOWER_LANE_TURN_DEG)),
                                                AutoState.TURN_DOWN_LANE)
                                .withTimeout(2.5, AutoState.RECOVER_DRIVE, AutoState.TURN_DOWN_LANE);

                fsm.register(AutoState.TURN_DOWN_LANE)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.turnToAngle(0.0, TURN_SPEED), AutoState.DRIVE_LANE_DOWN)
                                .withTimeout(2.5, AutoState.RECOVER_DRIVE, AutoState.DRIVE_LANE_DOWN);
                fsm.register(AutoState.DRIVE_LANE_DOWN)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.driveStraight(FLOWER_LANE_DOWN_IN, DRIVE_SPEED, 0.0),
                                                AutoState.AIM_FIRST_SHOT)
                                .withTimeout(4.5, AutoState.RECOVER_DRIVE, AutoState.AIM_FIRST_SHOT);
                fsm.register(AutoState.AIM_FIRST_SHOT)
                                .onEnter(robot::resetDriveState)
                                .until(() -> robot.turnToAngle(shootHeading, TURN_SPEED), AutoState.SPINUP_AND_VERIFY)
                                .withTimeout(2.5, null, AutoState.SPINUP_AND_VERIFY);
                fsm.register(AutoState.RECOVER_DRIVE)
                                .onEnter(() -> {
                                        robot.resetDriveState();
                                        lockedRecoveryHeading = robot.getHeading();
                                })
                                .until(() -> robot.driveStraight(-6.0, 0.45, lockedRecoveryHeading),
                                                AutoState.AIM_FIRST_SHOT)
                                .withTimeout(1.5, null, AutoState.AIM_FIRST_SHOT);
                // --- STEP 2: VERIFY APRILTAG SIDE/ALLIANCE + FLYWHEEL SPEED BEFORE FIRING ---
                fsm.register(AutoState.SPINUP_AND_VERIFY)
                                .onEnter(robot::stopMotors)
                                .onUpdate(() -> {
                                        lastTagStatus = vision.verifyAllianceAndSide(selectedAlliance, selectedSide);
                                })
                                // Abort shot and park immediately if camera detects opponent alliance tag
                                .withFaultCheck(() -> BiobuzzVision.ABORT_ON_OPPONENT_TAG
                                                && lastTagStatus == TagCheckResult.WRONG_ALLIANCE_TAG)
                                // Fire as soon as flywheel is at speed AND (tag matches expected/alliance OR
                                // 0.8s has passed)
                                .until(() -> {
                                        boolean flywheelReady = robot.isFlywheelAtTarget(targetFlywheelTps);
                                        boolean tagConfirmed = (lastTagStatus == TagCheckResult.MATCHED_EXPECTED
                                                        || lastTagStatus == TagCheckResult.MATCHED_ALLIANCE_ONLY);
                                        boolean visionGraceExpired = !vision.isCameraAvailable()
                                                        || fsm.getStateSeconds() >= 0.80;
                                        return flywheelReady && (tagConfirmed || visionGraceExpired);
                                }, AutoState.FIRE_PRELOADS)
                                .withTimeout(1.5, AutoState.TURN_TO_PARK, AutoState.FIRE_PRELOADS);
                fsm.register(AutoState.FIRE_PRELOADS)
                                .onUpdate(() -> robot.setWindmill(1.0))
                                .onExit(() -> robot.setWindmill(0.0))
                                .until(() -> fsm.getStateSeconds() >= 1.5, AutoState.TURN_TO_COLLECT_APP);
                // --- STEP 3: COLLECT SECOND VOLLEY ---
                fsm.register(AutoState.TURN_TO_COLLECT_APP)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.turnToAngle(collectAppHeading, TURN_SPEED),
                                                AutoState.DRIVE_TO_COLLECT_APP)
                                .withTimeout(2.5, AutoState.RECOVER_TO_PARK, AutoState.TURN_TO_PARK);
                fsm.register(AutoState.DRIVE_TO_COLLECT_APP)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.driveStraight(
                                                isGarden ? GARDEN_COLLECT_APP_IN : FLOWER_COLLECT_APP_IN,
                                                DRIVE_SPEED, collectAppHeading), AutoState.TURN_TO_COLLECT_SWEEP)
                                .withTimeout(4.0, AutoState.RECOVER_TO_PARK, AutoState.TURN_TO_PARK);
                fsm.register(AutoState.TURN_TO_COLLECT_SWEEP)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.turnToAngle(collectSweepHeading, TURN_SPEED),
                                                AutoState.DRIVE_COLLECT_SWEEP)
                                .withTimeout(2.0, AutoState.RECOVER_TO_PARK, AutoState.TURN_TO_PARK);
                fsm.register(AutoState.DRIVE_COLLECT_SWEEP)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.driveStraight(
                                                isGarden ? GARDEN_COLLECT_SWEEP_IN : FLOWER_COLLECT_SWEEP_IN,
                                                COLLECT_SPEED, collectSweepHeading), AutoState.TURN_TO_SHOOT_POS)
                                .withTimeout(3.0, AutoState.RECOVER_TO_PARK, AutoState.TURN_TO_PARK);
                // --- STEP 4: RETURN, VERIFY & FIRE SECOND VOLLEY ---
                fsm.register(AutoState.TURN_TO_SHOOT_POS)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.turnToAngle(returnHeading, TURN_SPEED),
                                                AutoState.RETURN_TO_SHOOT_POS)
                                .withTimeout(2.5, AutoState.RECOVER_TO_PARK, AutoState.TURN_TO_PARK);
                fsm.register(AutoState.RETURN_TO_SHOOT_POS)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.driveStraight(isGarden ? GARDEN_RETURN_IN : FLOWER_RETURN_IN,
                                                DRIVE_SPEED, returnHeading), AutoState.AIM_SECOND_SHOT)
                                .withTimeout(4.5, AutoState.RECOVER_TO_PARK, AutoState.TURN_TO_PARK);
                fsm.register(AutoState.AIM_SECOND_SHOT)
                                .onEnter(robot::resetDriveState)
                                .until(() -> robot.turnToAngle(shootHeading, TURN_SPEED),
                                                AutoState.SPINUP_AND_VERIFY_SECOND)
                                .withTimeout(2.5, null, AutoState.SPINUP_AND_VERIFY_SECOND);
                fsm.register(AutoState.SPINUP_AND_VERIFY_SECOND)
                                .onEnter(robot::stopMotors)
                                .onUpdate(() -> {
                                        lastTagStatus = vision.verifyAllianceAndSide(selectedAlliance, selectedSide);
                                })
                                .withFaultCheck(() -> BiobuzzVision.ABORT_ON_OPPONENT_TAG
                                                && lastTagStatus == TagCheckResult.WRONG_ALLIANCE_TAG)
                                .until(() -> {
                                        boolean flywheelReady = robot.isFlywheelAtTarget(targetFlywheelTps);
                                        boolean tagConfirmed = (lastTagStatus == TagCheckResult.MATCHED_EXPECTED
                                                        || lastTagStatus == TagCheckResult.MATCHED_ALLIANCE_ONLY);
                                        boolean visionGraceExpired = fsm.getStateSeconds() >= 0.80;
                                        return flywheelReady && (tagConfirmed || visionGraceExpired);
                                }, AutoState.FIRE_SECOND_VOLLEY)
                                .withTimeout(1.5, AutoState.TURN_TO_PARK, AutoState.FIRE_SECOND_VOLLEY);
                fsm.register(AutoState.FIRE_SECOND_VOLLEY)
                                .onEnter(robot::stopMotors)
                                .onUpdate(() -> robot.setWindmill(1.0))
                                .onExit(() -> robot.setWindmill(0.0))
                                .until(() -> fsm.getStateSeconds() >= 1.5, AutoState.TURN_TO_PARK);
                // --- STEP 5: STALL UNHOOK & PARK ---
                fsm.register(AutoState.RECOVER_TO_PARK)
                                .onEnter(() -> {
                                        robot.resetDriveState();
                                        lockedRecoveryHeading = robot.getHeading();
                                })
                                .until(() -> robot.driveStraight(-6.0, 0.50, lockedRecoveryHeading),
                                                AutoState.TURN_TO_PARK)
                                .withTimeout(1.5, null, AutoState.TURN_TO_PARK);
                fsm.register(AutoState.TURN_TO_PARK)
                                .onEnter(robot::resetDriveState)
                                .until(() -> robot.turnToAngle(parkHeading, TURN_SPEED), AutoState.DRIVE_TO_PARK)
                                .withTimeout(2.0, null, AutoState.DRIVE_TO_PARK);
                fsm.register(AutoState.DRIVE_TO_PARK)
                                .onEnter(robot::resetDriveState)
                                .withFaultCheck(() -> robot.isDriveStalled(fsm.getStateSeconds()))
                                .until(() -> robot.driveStraight(isGarden ? GARDEN_PARK_IN : FLOWER_PARK_IN,
                                                DRIVE_SPEED, parkHeading), AutoState.SAFE_IDLE)
                                .withTimeout(3.0, null, AutoState.SAFE_IDLE);
                fsm.register(AutoState.SAFE_IDLE)
                                .onUpdate(robot::stopAllMechanisms);
                fsm.start();
                FtcDashboard dashboard = FtcDashboard.getInstance();
                while (opModeIsActive() && fsm.update()) {
                        AutoState currentState = fsm.getCurrentState();
                        // Global 30-second match clock guard: abort remaining cycle & park at 25.5s
                        if (!parkBailoutTriggered && autoTimer.seconds() >= FORCE_PARK_TIME_SEC
                                        && !isParkingOrDone(currentState)) {
                                parkBailoutTriggered = true;
                                fsm.forceState(AutoState.TURN_TO_PARK);
                                currentState = fsm.getCurrentState();
                        }
                        updateParallelSubsystems(currentState, targetFlywheelTps);
                        TelemetryPacket packet = new TelemetryPacket();
                        packet.put("Alliance", selectedAlliance.name());
                        packet.put("Side", selectedSide.name());
                        packet.put("State", currentState.name());
                        packet.put("TagStatus", lastTagStatus.name());
                        packet.put("VisibleTags", vision.getDetectedIdsSummary());
                        packet.put("MatchTime", String.format("%.1f", autoTimer.seconds()));
                        packet.put("HeadingDeg", String.format("%.1f", robot.getHeading()));
                        packet.put("FlywheelTPS", String.format("%.0f", robot.getFlywheelVelocity()));
                        dashboard.sendTelemetryPacket(packet);
                        telemetry.addData("Config", "%s | %s", selectedAlliance, selectedSide);
                        telemetry.addData("Tag Check", "%s [%s]", lastTagStatus, vision.getDetectedIdsSummary());
                        telemetry.addData("Match Clock", "%.1f / 30.0 s %s",
                                        autoTimer.seconds(), parkBailoutTriggered ? "[PARK BAILOUT]" : "");
                        telemetry.addData("State", currentState);
                        telemetry.addData("Heading", "%.1f deg", robot.getHeading());
                        telemetry.addData("Flywheel TPS", "%.0f / %.0f", robot.getFlywheelVelocity(),
                                        targetFlywheelTps);
                        telemetry.update();
                }
                robot.stopAllMechanisms();
                vision.close();
        }
}