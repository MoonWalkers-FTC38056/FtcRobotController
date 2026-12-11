/*
• Press A: Runs robot.driveStraight(TEST_DRIVE_INCHES, TEST_DRIVE_SPEED, 0.0) (default 24.0 in = 1 FTC tile) and reports exact completion time, left/right encoder inches, and heading drift.
• Press B: Runs robot.turnToAngle(TEST_TURN_ANGLE_DEG, TEST_TURN_SPEED) (default +90.0 deg CCW) and reports exact settle time and final IMU angle error.
• Press X: Runs robot.turnToAngle(0.0, TEST_TURN_SPEED) to snap back to 0.0° for repeated turn testing without picking up the robot.
• Press Y: Pushes updated FTC Dashboard FLYWHEEL_P / I / D / F values directly to the motor controller (robot.configureFlywheelPid()) without needing to restart the OpMode, then spins up to GARDEN_SHOT_TPS while held.
• Press D-Pad Down: Cancels any active move, zeros the IMU yaw (0.0°), and resets both drive encoders.
 */
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.BiobuzzHardware;

@Config
@TeleOp(name = "BIOBUZZ Drive & PIDF Calibration", group = "Diagnostic")
public class BiobuzzCalibrationOpMode extends LinearOpMode {

    // Dashboard-tunable test parameters
    public static double TEST_DRIVE_INCHES = 24.0;
    public static double TEST_DRIVE_SPEED = 0.65;
    public static double TEST_TURN_ANGLE_DEG = 90.0;
    public static double TEST_TURN_SPEED = 0.60;

    private enum CalibMode {
        IDLE,
        TESTING_DRIVE,
        TESTING_TURN_TARGET,
        TESTING_TURN_ZERO
    }

    private BiobuzzHardware robot;
    private CalibMode mode = CalibMode.IDLE;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private double lastStepDuration = 0.0;

    private boolean lastA = false, lastB = false, lastX = false, lastY = false, lastDpadDown = false;

    @Override
    public void runOpMode() {
        robot = new BiobuzzHardware(hardwareMap, true);
        robot.resetDriveEncoders();

        telemetry.addLine("=== BIOBUZZ CLOSED-LOOP CALIBRATION ===");
        telemetry.addLine("A = Drive 24 in | B = Turn +90 deg | X = Return 0 deg");
        telemetry.addLine("Hold Y = Apply Dashboard PIDF & Test Flywheel | D-Pad Down = Zero");
        telemetry.update();

        waitForStart();
        robot.imu.resetYaw();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        while (opModeIsActive()) {
            // Edge-triggered button reads
            boolean aPressed = gamepad1.a && !lastA;
            boolean bPressed = gamepad1.b && !lastB;
            boolean xPressed = gamepad1.x && !lastX;
            boolean yPressed = gamepad1.y && !lastY;
            boolean dpadDownPressed = gamepad1.dpad_down && !lastDpadDown;

            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastX = gamepad1.x;
            lastY = gamepad1.y;
            lastDpadDown = gamepad1.dpad_down;

            // Cancel & Zero Sensors
            if (dpadDownPressed) {
                mode = CalibMode.IDLE;
                robot.resetDriveState();
                robot.resetDriveEncoders();
                robot.imu.resetYaw();
                lastStepDuration = 0.0;
            }

            // Start Closed-Loop Tests
            if (aPressed) {
                robot.resetDriveState();
                robot.imu.resetYaw();
                stepTimer.reset();
                mode = CalibMode.TESTING_DRIVE;
            } else if (bPressed) {
                robot.resetDriveState();
                stepTimer.reset();
                mode = CalibMode.TESTING_TURN_TARGET;
            } else if (xPressed) {
                robot.resetDriveState();
                stepTimer.reset();
                mode = CalibMode.TESTING_TURN_ZERO;
            }

            // Re-apply FTC Dashboard Flywheel PIDF constants on Y press, run while held
            if (yPressed) {
                robot.configureFlywheelPid();
            }
            if (gamepad1.y) {
                robot.setFlywheelVelocity(BiobuzzHardware.GARDEN_SHOT_TPS);
            } else {
                robot.setFlywheelVelocity(0.0);
            }

            // Execute Active Closed-Loop Test
            switch (mode) {
                case TESTING_DRIVE:
                    if (robot.driveStraight(TEST_DRIVE_INCHES, TEST_DRIVE_SPEED, 0.0)) {
                        lastStepDuration = stepTimer.seconds();
                        mode = CalibMode.IDLE;
                    }
                    break;

                case TESTING_TURN_TARGET:
                    if (robot.turnToAngle(TEST_TURN_ANGLE_DEG, TEST_TURN_SPEED)) {
                        lastStepDuration = stepTimer.seconds();
                        mode = CalibMode.IDLE;
                    }
                    break;

                case TESTING_TURN_ZERO:
                    if (robot.turnToAngle(0.0, TEST_TURN_SPEED)) {
                        lastStepDuration = stepTimer.seconds();
                        mode = CalibMode.IDLE;
                    }
                    break;

                case IDLE:
                default:
                    robot.stopMotors();
                    break;
            }

            // Dashboard Graphing (Great for tuning TURN_KP / TURN_KD & FLYWHEEL_P / F)
            double headingDeg = robot.getHeading();
            double leftIn = robot.getLeftDriveInches();
            double rightIn = robot.getRightDriveInches();
            double flywheelTps = robot.getFlywheelVelocity();

            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Calib_Mode", mode.name());
            packet.put("IMU_Heading_Deg", headingDeg);
            packet.put("Left_Inches", leftIn);
            packet.put("Right_Inches", rightIn);
            packet.put("Flywheel_TPS", flywheelTps);
            packet.put("Flywheel_Target", gamepad1.y ? BiobuzzHardware.GARDEN_SHOT_TPS : 0.0);
            dashboard.sendTelemetryPacket(packet);

            // Driver Station Telemetry
            telemetry.addData("Mode", "%s (Last Time: %.2f s)", mode, lastStepDuration);
            telemetry.addData("IMU Heading", "%.2f deg", headingDeg);
            telemetry.addData("Encoders (L | R)", "%.2f in | %.2f in", leftIn, rightIn);
            telemetry.addData("Flywheel [Hold Y]", "%.0f / %.0f TPS",
                    flywheelTps, gamepad1.y ? BiobuzzHardware.GARDEN_SHOT_TPS : 0.0);
            telemetry.addLine("----------------------------------");
            telemetry.addLine("[A] Drive 24\"  [B] Turn +90°  [X] Turn 0°");
            telemetry.addLine("[Y] Push PIDF & Spin Flywheel  [D-Pad Down] Zero");
            telemetry.update();
        }

        robot.stopAllMechanisms();
    }
}
