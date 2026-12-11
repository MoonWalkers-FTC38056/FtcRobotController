
/*

Quick Pit Test Controls (Gamepad 1)

• Hold X / B: Spins Left / Right drive side at 35% power and displays encoder ticks + inches.
• Hold A: Runs main intake motor and both front corner gecko servos at 80% power.
• Hold Y: Runs the windmill feeder servo at 80% power.
• Hold Right Trigger: Spins the flywheel to 2350 TPS (or 2475 TPS if Left Bumper is also held).
• Press D-Pad Down: Resets both drive encoders and zeros the IMU heading (0.00 deg).
*/

package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.BiobuzzHardware;

@Config
@TeleOp(name = "BIOBUZZ Pit Diagnostic", group = "Diagnostic")
public class BiobuzzDiagnosticOpMode extends LinearOpMode {

    private BiobuzzHardware robot;
    private boolean lastDpadDown = false;
    private boolean lastY = false;

    @Override
    public void runOpMode() {
        robot = new BiobuzzHardware(hardwareMap, true);
        robot.resetDriveEncoders();

        telemetry.addLine("=== BIOBUZZ PIT DIAGNOSTIC READY ===");
        telemetry.addLine("Press START to test motors, servos, encoders, and IMU.");
        telemetry.update();

        waitForStart();
        robot.imu.resetYaw();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        while (opModeIsActive()) {
            // Reset encoders & IMU yaw on D-Pad Down
            if (gamepad1.dpad_down && !lastDpadDown) {
                robot.resetDriveEncoders();
                robot.imu.resetYaw();
            }
            lastDpadDown = gamepad1.dpad_down;

            // 1. Drive Motors Test (Hold X = Left Drive, Hold B = Right Drive)
            double leftTestPower = gamepad1.x ? 0.35 : 0.0;
            double rightTestPower = gamepad1.b ? 0.35 : 0.0;
            robot.leftDrive.setPower(leftTestPower);
            robot.rightDrive.setPower(rightTestPower);

            // 2. Intake & Gecko Servos Test (Hold A)
            robot.setIntake(gamepad1.a ? 0.80 : 0.0);

            // 3. Windmill Test (Hold Y)
            robot.setWindmill(gamepad1.y ? 0.80 : 0.0);

            // 4. Flywheel PIDF Test (Hold RT; hold LB simultaneously for Flower Shot 2475 TPS)
            double testTargetTps = gamepad1.left_bumper
                    ? BiobuzzHardware.FLOWER_SHOT_TPS
                    : BiobuzzHardware.GARDEN_SHOT_TPS;

            if (gamepad1.right_trigger > 0.25) {
                robot.setFlywheelVelocity(testTargetTps);
            } else {
                robot.setFlywheelVelocity(0.0);
            }

            // Read Sensor & Voltage Values
            double leftInches = robot.getLeftDriveInches();
            double rightInches = robot.getRightDriveInches();
            double headingDeg = robot.getHeading();
            double currentTps = robot.getFlywheelVelocity();
            double tpsError = testTargetTps - currentTps;
            double batteryVolts = robot.getBatteryVoltage();

            // Send to FTC Dashboard for live graphing
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("Battery_Voltage", batteryVolts);
            packet.put("Flywheel_Target_TPS", (gamepad1.right_trigger > 0.25) ? testTargetTps : 0.0);
            packet.put("Flywheel_Actual_TPS", currentTps);
            packet.put("Flywheel_Error_TPS", tpsError);
            packet.put("IMU_Heading_Deg", headingDeg);
            packet.put("Left_Inches", leftInches);
            packet.put("Right_Inches", rightInches);
            dashboard.sendTelemetryPacket(packet);

            // Driver Station Telemetry
            telemetry.addLine("=== BIOBUZZ PIT DIAGNOSTIC ===");
            telemetry.addData("Battery Voltage", "%.2f V", batteryVolts);
            telemetry.addData("IMU Heading (CCW=+)", "%.2f deg  [D-Pad Down = Zero]", headingDeg);
            telemetry.addData("Left Enc [Hold X]", "%d ticks (%.2f in)", robot.leftDrive.getCurrentPosition(), leftInches);
            telemetry.addData("Right Enc [Hold B]", "%d ticks (%.2f in)", robot.rightDrive.getCurrentPosition(), rightInches);
            telemetry.addLine("----------------------------------");
            telemetry.addData("Intake + Geckos [Hold A]", gamepad1.a ? "RUNNING (80%)" : "OFF");
            telemetry.addData("Windmill [Hold Y]", gamepad1.y ? "RUNNING (80%)" : "OFF");
            telemetry.addData("Flywheel [Hold RT | +LB=Far]", "%.0f / %.0f TPS (Err: %+.0f)",
                    currentTps, testTargetTps, tpsError);
            telemetry.update();
        }

        robot.stopAllMechanisms();
    }
}
