/*
 * =========================================================================
 * FILE: BiobuzzTeleOp.java
 * PACKAGE: org.firstinspires.ftc.teamcode
 *
 * ARCHITECTURE OVERVIEW:
 * Main TeleOp OpMode for the BIOBUZZ robot. Runs on a single main loop that
 * coordinates four subsystems simultaneously without blocking:
 *   1. Arcade Drivetrain  : Cubed-curve joystick scaling with slow/turbo modifiers.
 *   2. Auto-Intake System : Runs continuously unless paused, firing, or unjamming.
 *   3. Shooter FSM        : Managed via FsmEngine (IDLE -> SPINNING_UP -> FIRING / UNJAMMING).
 *   4. Telemetry & Haptics: Sends live data to Driver Station & FTC Dashboard, plus
 *                           triggers controller rumble alerts for target RPM & endgame.
 *
 * =========================================================================
 * BIOBUZZ TELEOP CONTROL MAP (Gamepad 1 Driver + Gamepad 2 Operator)
 * Note: All Operator controls also work on Gamepad 1 as a single-driver fallback.
 * =========================================================================
 *
 * --- DRIVER CONTROLS (gamepad1) ---
 * Left Stick           : control direction (cubed curve for fine control)
 * Right Trigger        : Throttle / speed scale
 * Left Bumper (Hold)   : Slow / Precision Aim Mode (scales drive speed to 45%)
 * Left joystick button (Hold)  : Turbo / Defense Mode (overrides cubed curve for full linear torque)
 *
 * --- OPERATOR CONTROLS (gamepad2) ---
 * Auto-Intake          : Intake & corner gecko servos run continuously EXCEPT when firing or unjamming
 * Left Trigger (Hold)  : Pause Intake (temporarily stops intake if you want to avoid picking up a piece)
 * Right Trigger (Hold) : Auto-Fire Sequence (pauses intake -> spins flywheel -> rumbles at target TPS -> feeds)
 * B Button (Hold)      : Reverse / Unjam (reverses intake, corner servos, flywheel, and windmill)
 * Y Button (Toggle)    : Pre-Spin Flywheel (idles flywheel at 85% target TPS for faster cycle shots)
 * A Button             : Garden Shot Preset (sets flywheel target to 2350 TPS)
 * X Button             : Flower Shot Preset (sets flywheel target to 2475 TPS)
 * D-Pad Up / Down      : Live Flywheel Tuning (adjusts target flywheel speed by +/- 100 TPS)
 *
 * --- HAPTIC ALERTS ---
 * Ready to Fire        : 200ms pulse rumble on both controllers when flywheel reaches target TPS
 * Endgame Warning      : Double-blip rumble on both controllers at 100s (20s remaining in TeleOp)
 * =========================================================================
 */

package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.fsm.FsmEngine;
import org.firstinspires.ftc.teamcode.subsystems.BiobuzzHardware;

/**
 * Two-driver TeleOp OpMode utilizing {@link FsmEngine} to automate flywheel spin-up
 * and feeding sequences while maintaining simultaneous drivetrain and intake control.
 */
@Config
@TeleOp(name = "BIOBUZZ Two-Driver TeleOp", group = "TeleOp")
public class BiobuzzTeleOp extends LinearOpMode {

    /** Speed multiplier applied when Driver 1 holds the Left Bumper for precision alignment. */
    public static double SLOW_MODE_MULTIPLIER = 0.45;

    /**
     * Discrete operating states for the shooter and feeder mechanisms.
     */
    public enum ShooterState {
        IDLE,
        SPINNING_UP,
        FIRING,
        UNJAMMING
    }

    private BiobuzzHardware robot;
    private double targetFlywheelTps = BiobuzzHardware.GARDEN_SHOT_TPS;

    private boolean preSpinEnabled = false;
    private boolean lastYPressed = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean readyRumbleTriggered = false;
    private boolean endgameRumbleTriggered = false;

    private final ElapsedTime matchTimer = new ElapsedTime();

    /**
     * Main OpMode entry point. Initializes robot hardware, configures the shooter FSM,
     * waits for match start, and runs the primary TeleOp control loop until stopped.
     */
    @Override
    public void runOpMode() {
        robot = new BiobuzzHardware(hardwareMap, true);

        // Configure the non-blocking Shooter Finite State Machine
        FsmEngine<ShooterState> shooterFsm = new FsmEngine<>(
                ShooterState.IDLE,
                null,
                () -> {
                    robot.setFlywheelVelocity(0.0);
                    robot.setWindmill(0.0);
                }
        );

        // State 1: IDLE - Wait for fire trigger (via fault interrupt) or unjam button
        shooterFsm.register(ShooterState.IDLE)
                .onUpdate(() -> {
                    robot.setWindmill(0.0);
                    robot.setFlywheelVelocity(preSpinEnabled ? targetFlywheelTps * 0.85 : 0.0);
                    readyRumbleTriggered = false;
                })
                .until(this::isUnjamPressed, ShooterState.UNJAMMING)
                .withFaultCheck(this::isFireTriggerHeld)
                .withTimeout(Double.POSITIVE_INFINITY, ShooterState.SPINNING_UP, ShooterState.SPINNING_UP);

        // State 2: SPINNING_UP - Accelerate flywheel; proceed to FIRING at target speed or after 1.2s timeout
        shooterFsm.register(ShooterState.SPINNING_UP)
                .onUpdate(() -> {
                    robot.setWindmill(0.0);
                    robot.setFlywheelVelocity(targetFlywheelTps);
                })
                .withFaultCheck(() -> !isFireTriggerHeld())
                .withTimeout(1.2, ShooterState.IDLE, ShooterState.FIRING)
                .until(() -> robot.isFlywheelAtTarget(targetFlywheelTps), ShooterState.FIRING);

        // State 3: FIRING - Run windmill feeder and alert drivers with haptic rumble once
        shooterFsm.register(ShooterState.FIRING)
                .onUpdate(() -> {
                    robot.setFlywheelVelocity(targetFlywheelTps);
                    robot.setWindmill(1.0);

                    if (!readyRumbleTriggered) {
                        gamepad1.rumble(200);
                        gamepad2.rumble(200);
                        readyRumbleTriggered = true;
                    }
                })
                .onExit(() -> robot.setWindmill(0.0))
                .until(() -> !isFireTriggerHeld(), ShooterState.IDLE);

        // State 4: UNJAMMING - Reverse flywheel and windmill until B button is released
        shooterFsm.register(ShooterState.UNJAMMING)
                .onUpdate(() -> {
                    robot.setFlywheelVelocity(-800.0);
                    robot.setWindmill(-1.0);
                })
                .onExit(() -> {
                    robot.setFlywheelVelocity(0.0);
                    robot.setWindmill(0.0);
                })
                .until(() -> !isUnjamPressed(), ShooterState.IDLE);

        // Initialization loop: display control bindings until the driver presses START
        while (!isStarted() && !isStopRequested()) {
            telemetry.addLine("=== BIOBUZZ TELEOP READY (AUTO-INTAKE ENABLED) ===");
            telemetry.addLine("DRIVER [GP1]: L-Stick=Drive | R-Stick=Turn | LB=Slow | RB=Turbo");
            telemetry.addLine("OP [GP2/GP1]: RT=Fire | LT=Pause Intake | B=Unjam | Y=Pre-Spin");
            telemetry.addLine("PRESETS:      A=Garden (2350) | X=Flower (2475) | D-Pad U/D=+/-100");
            telemetry.update();
        }

        if (isStopRequested()) return;

        matchTimer.reset();
        shooterFsm.start();
        FtcDashboard dashboard = FtcDashboard.getInstance();

        // Main TeleOp execution loop (~50 Hz)
        while (opModeIsActive()) {
            // A. Driver 1: Tank Arcade Drive (cubed curve for fine control; linear when RB held)
            double rawForward = -gamepad1.left_stick_y;
            double rawTurn = gamepad1.left_stick_x;

            double forward = gamepad1.left_stick_button ? rawForward : Math.pow(rawForward, 3);
            double turn = gamepad1.left_stick_button ? rawTurn : Math.pow(rawTurn, 3);

            double speedScale = gamepad1.right_trigger;
            speedScale = gamepad1.left_bumper ? speedScale *= SLOW_MODE_MULTIPLIER : speedScale;
            robot.setArcadeDrive(forward, turn, speedScale);

            // B. Operator: Always-On Intake (pauses automatically during firing, unjamming, or LT hold)
            boolean pauseIntakeHeld = (gamepad2.left_trigger > 0.25) || (gamepad1.left_trigger > 0.25);
            String intakeStatus;
            if (isUnjamPressed()) {
                robot.setIntake(-1.0);
                intakeStatus = "REVERSE";
            } else if (isFireTriggerHeld() || pauseIntakeHeld) {
                robot.setIntake(0.0);
                intakeStatus = "PAUSED";
            } else {
                robot.setIntake(1.0);
                intakeStatus = "ON (AUTO)";
            }

            // C. Operator: Flywheel Presets, Pre-Spin & Live Tuning
            boolean yPressed = gamepad2.y;
            if (yPressed && !lastYPressed) {
                preSpinEnabled = !preSpinEnabled;
            }
            lastYPressed = yPressed;

            if (gamepad2.a) {
                targetFlywheelTps = BiobuzzHardware.GARDEN_SHOT_TPS;
            } else if (gamepad2.x || gamepad1.x) {
                targetFlywheelTps = BiobuzzHardware.FLOWER_SHOT_TPS;
            }

            boolean dpadUp = gamepad2.dpad_up;
            if (dpadUp && !lastDpadUp) {
                targetFlywheelTps += 100.0;
            }
            lastDpadUp = dpadUp;

            boolean dpadDown = gamepad2.dpad_down;
            if (dpadDown && !lastDpadDown) {
                targetFlywheelTps = Math.max(500.0, targetFlywheelTps - 100.0);
            }
            lastDpadDown = dpadDown;

            // D. Endgame Alert Rumble (at 100 seconds into 2:00 TeleOp)
            if (!endgameRumbleTriggered && matchTimer.seconds() >= 100.0) {
                gamepad1.rumbleBlips(2);
                gamepad2.rumbleBlips(2);
                endgameRumbleTriggered = true;
            }

            // E. Step Shooter State Machine
            shooterFsm.update();

            // F. Telemetry with Live Button Hints
            boolean atSpeed = robot.isFlywheelAtTarget(targetFlywheelTps);
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("ShooterState", shooterFsm.getCurrentState().name());
            packet.put("FlywheelTPS", String.format("%.0f / %.0f", robot.getFlywheelVelocity(), targetFlywheelTps));
            packet.put("AtTargetSpeed", atSpeed);
            dashboard.sendTelemetryPacket(packet);

            String presetLabel = targetFlywheelTps == BiobuzzHardware.GARDEN_SHOT_TPS ? "GARDEN" :
                    (targetFlywheelTps == BiobuzzHardware.FLOWER_SHOT_TPS ? "FLOWER" : "CUSTOM");
            String driveModeLabel = gamepad1.left_bumper ? "SLOW (45%)" :
                    (gamepad1.left_stick_button ? "TURBO" : "NORMAL");

            telemetry.addData("Shooter [RT=Fire | B=Unjam]", "%s", shooterFsm.getCurrentState());
            telemetry.addData("Flywheel [D-Pad U/D +/-100]", "%.0f / %.0f [%s]",
                    robot.getFlywheelVelocity(), targetFlywheelTps, atSpeed ? "READY" : "SPINNING");
            telemetry.addData("Preset [A=Garden | X=Flower]", "%s", presetLabel);
            telemetry.addData("Pre-Spin [Y] | Intake [LT=Pause]", "%s | %s", preSpinEnabled ? "ON" : "OFF", intakeStatus);
            telemetry.addData("Drive [LB=Slow | RB=Turbo]", "%s", driveModeLabel);
            telemetry.update();
        }
        robot.stopAllMechanisms();
    }

    /**
     * Checks whether the operator is actively holding the right trigger to initiate/continue firing.
     *
     * @return {@code true} if {@code gamepad2.right_trigger} exceeds the 0.25 deadzone.
     */
    private boolean isFireTriggerHeld() {
        return gamepad2.right_trigger > 0.25;
    }

    private boolean isUnjamPressed() {
        return gamepad2.b;
    }
}
