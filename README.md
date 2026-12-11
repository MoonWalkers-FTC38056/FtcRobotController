# BIOBUZZ FTC Robot Code (Pure FTC SDK + Local IMU Edition)

Complete Autonomous, Two-Driver TeleOp, Pit Diagnostic, and Closed-Loop Calibration suite built on the **stock FTC SDK** using **local Control Hub IMU yaw** and **drive motor encoders**—with zero Road Runner dependencies.

---

## 1. Project File Structure

```text
FtcRobotController/
├── build.dependencies.gradle                     # Gradle dependencies (FTC SDK + FTC Dashboard)
└── TeamCode/
    └── src/main/java/org/firstinspires/ftc/teamcode/
        ├── BiobuzzAuto.java                      # All-sides parallel FSM Autonomous (Red/Blue, Garden/Flower)
        ├── BiobuzzTeleOp.java                    # Two-driver TeleOp with auto-intake & non-blocking shooter FSM
        ├── BiobuzzDiagnosticOpMode.java          # Pit hardware & sensor verification checklist OpMode
        ├── BiobuzzCalibrationOpMode.java         # Isolated 24" drive, 90° turn, and live PIDF tuning OpMode
        ├── fsm/
        │   └── FsmEngine.java                    # Generic, non-blocking Finite State Machine engine
        └── subsystems/
            └── BiobuzzHardware.java              # Hardware map, IMU helpers, voltage comp & PIDF constants
            └── BiobuzzVision.java                # VisionPortal + AprilTag alliance/side check & bearing auto-aim
```

---

## 2. File Descriptions

* **`subsystems/BiobuzzHardware.java`**
  * Initializes all motors, continuous rotation servos, Control Hub IMU, and battery `VoltageSensor`.
  * Provides non-blocking closed-loop helpers: `driveStraight(inches, maxSpeed, targetHeading)` and `turnToAngle(targetAngle, maxSpeed)` with battery voltage compensation (`12.5V` nominal) and anti-stall boost.
  * Exposes all flywheel PIDF (`FLYWHEEL_P/I/D/F`) and drivetrain PD (`DRIVE_KP`, `TURN_KP`, `TURN_KD`, `BASE_MIN_TURN_POWER`) constants via `@Config` for live FTC Dashboard tuning.
* **` subsystems/BiobuzzVision.java`**
	* Uses the native FTC SDK VisionPortal and AprilTagProcessor with a USB webcam ("Webcam 1").
	* Verifies whether visible AprilTags match the selected Alliance (RED/BLUE) and Start Side (GARDEN_SIDE/FLOWER_SIDE), flags opponent tags (WRONG_ALLIANCE_TAG), and computes live horizontal bearing (ftcPose.bearing + CAMERA_YAW_OFFSET_DEG) for precision auto-aiming.
* **`fsm/FsmEngine.java`**
  * Lightweight, non-blocking state machine supporting `.onEnter()`, `.onUpdate()`, `.onExit()`, `.until()`, `.withFaultCheck()`, and `.withTimeout(seconds, recoveryState, fallbackState)`.
* **`BiobuzzAuto.java` (`BIOBUZZ All-Sides FSM Auto`)**
  * Supports all 4 field starting corners via pre-match Gamepad 1 selection (`X/B` for Red/Blue, `A/Y` for Garden/Flower).
  * Runs parallel subsystems: intake runs continuously (pausing only while shooting) and flywheel pre-spins at `85%` during approach drives before verifying `100%` target TPS prior to both volleys.
* **`BiobuzzTeleOp.java` (`BIOBUZZ Two-Driver TeleOp`)**
  * Cubed-curve tank arcade drive with Slow (`45%`) and Turbo (`100%` linear) modes.
  * Always-on auto-intake (pauses during firing, unjamming, or Left Trigger hold) and non-blocking shooter state machine with haptic rumble alerts.
  * All Operator controls mirror onto Gamepad 1 as a single-driver fallback.
* **`BiobuzzDiagnosticOpMode.java` (`BIOBUZZ Pit Diagnostic`)**
  * Isolates left/right drive motors, encoders, intake + corner gecko servos, windmill, flywheel velocity, IMU yaw, and battery voltage for rapid pit inspection.
* **`BiobuzzCalibrationOpMode.java` (`BIOBUZZ Drive & PIDF Calibration`)**
  * Runs isolated `24.0 in` straight-line and `90.0°` IMU turn tests and pushes updated FTC Dashboard flywheel PIDF coefficients live on `Y` press.

---

## 3. Architecture Choice: Why `LinearOpMode` Instead of `OpMode`

Even though `BiobuzzAuto` drives a non-blocking state machine (`FsmEngine`), it extends **`LinearOpMode`** rather than iterative **`OpMode`** for four practical match advantages:

1. **Self-Contained Pre-Match Selector Loop:**
   * Running `while (!isStarted() && !isStopRequested())` inside `runOpMode()` keeps Gamepad 1 button polling (`X/B/A/Y`), debounce flags, and Driver Station configuration telemetry in one local scope. Once `START` is pressed, target RPMs and mirrored field headings lock in as local `final` variables without cluttering the class with shared state fields across `init_loop()` and `start()`.
2. **Exact `START` Transition & IMU Zeroing:**
   * The exact millisecond `START` is pressed, execution exits the pre-match loop and immediately runs `robot.imu.resetYaw()` and `fsm.start()` on the next lines—guaranteeing `0.0°` yaw is captured right before motion begins.
3. **Deterministic Post-Match Teardown:**
   * When Autonomous completes (`SAFE_IDLE`) or the 30-second timer expires (`opModeIsActive()` becomes `false`), execution exits the loop cleanly and runs `robot.stopAllMechanisms()` at the end of `runOpMode()` with no risk of an extra `loop()` tick firing during shutdown.
4. **Top-to-Bottom Readability:**
   * Initialization, pre-match selection, state registration, main execution loop, and hardware cleanup read sequentially from top to bottom inside a single method.

---

## 4. Autonomous State Machine Flow (`BiobuzzAuto.java`)

### State Transition Diagram

```mermaid
graph TD
    START["Press START, Zero IMU and Start 30s Clock"] --> DRIVE_OUT_1["DRIVE_OUT_1 - Drive off starting wall"]

    DRIVE_OUT_1 -->|Garden Side| AIM_FIRST_SHOT["AIM_FIRST_SHOT - Turn to shot heading"]
    DRIVE_OUT_1 -->|Flower Side| TURN_TO_LANE["TURN_TO_LANE - Turn toward Hive lane"]
    DRIVE_OUT_1 -.->|Stall or Timeout| RECOVER_DRIVE["RECOVER_DRIVE - Back up 6 in along locked heading"]
    RECOVER_DRIVE --> AIM_FIRST_SHOT

    TURN_TO_LANE --> DRIVE_LANE_OVER["DRIVE_LANE_OVER - Drive 18 in laterally"]
    DRIVE_LANE_OVER --> TURN_DOWN_LANE["TURN_DOWN_LANE - Turn back to 0 deg"]
    TURN_DOWN_LANE --> DRIVE_LANE_DOWN["DRIVE_LANE_DOWN - Drive 66 in down lane"]
    DRIVE_LANE_DOWN --> AIM_FIRST_SHOT

    AIM_FIRST_SHOT --> SPINUP_1["SPINUP_AND_VERIFY - Confirm 100% Flywheel TPS"]
    SPINUP_1 --> FIRE_1["FIRE_PRELOADS - Windmill ON 1.5s / Intake OFF"]

    FIRE_1 --> TURN_APP["TURN_TO_COLLECT_APP"]
    TURN_APP --> DRIVE_APP["DRIVE_TO_COLLECT_APP - Approach game pieces"]
    DRIVE_APP --> TURN_SWEEP["TURN_TO_COLLECT_SWEEP"]
    TURN_SWEEP --> DRIVE_SWEEP["DRIVE_COLLECT_SWEEP - Slow intake sweep"]

    DRIVE_SWEEP --> TURN_RET["TURN_TO_SHOOT_POS"]
    TURN_RET --> DRIVE_RET["RETURN_TO_SHOOT_POS - Return to scoring zone"]
    DRIVE_RET --> AIM_2["AIM_SECOND_SHOT"]
    AIM_2 --> SPINUP_2["SPINUP_AND_VERIFY_SECOND - Confirm 100% Flywheel TPS"]
    SPINUP_2 --> FIRE_2["FIRE_SECOND_VOLLEY - Windmill ON 1.5s / Intake OFF"]

    DRIVE_APP -.->|Stall or Timeout| RECOVER_PARK["RECOVER_TO_PARK - Back up 6 in to unhook"]
    DRIVE_SWEEP -.->|Stall or Timeout| RECOVER_PARK
    DRIVE_RET -.->|Stall or Timeout| RECOVER_PARK
    RECOVER_PARK --> TURN_PARK

    FIRE_2 --> TURN_PARK["TURN_TO_PARK - Also forced at 25.5s match clock"]
    TURN_PARK --> DRIVE_PARK["DRIVE_TO_PARK"]
    DRIVE_PARK --> SAFE_IDLE["SAFE_IDLE - Stop All Mechanisms"]
```


### Parallel Subsystem Behavior During Auto
* **Intake & Corner Gecko Servos:** Run continuously (`100%` power) across **all driving, turning, and collecting states**, pausing (`0%`) **only** during `FIRE_PRELOADS`, `FIRE_SECOND_VOLLEY`, and `SAFE_IDLE` so incoming game pieces cannot jam the windmill while shooting.
* **Flywheel Shooter:**
  * **Pre-Spin (`85%` target TPS):** Active during all approach/return drives (`DRIVE_OUT_1`, Hive lane states, `RETURN_TO_SHOOT_POS`).
  * **Full Target Speed (`100%` target TPS):** Active during aiming, spinup verification, and firing states.
  * **Off (`0%`):** Turned off during collection and parking states to conserve battery.
* **Stall Detection & 30-Second Park Guarantee:**
  * **Physical Stall Check (`isDriveStalled`):** After a `0.5s` startup grace period, if drive motors are commanded (`> 15%` power) but encoders move `< 0.5 in` and IMU turns `< 3.0°` over `0.6s`, the FSM triggers immediate recovery instead of waiting for the full state timeout.
  * **Early-Match Recovery (`RECOVER_DRIVE`):** If obstructed before firing preloads, the robot backs up `6.0 in` along its locked heading and still aims and scores its preloads.
  * **Mid-Cycle Recovery (`RECOVER_TO_PARK`):** If obstructed during the 2nd-volley collection or return cycle, the robot backs up `6.0 in` to free itself and routes straight to `TURN_TO_PARK` → `DRIVE_TO_PARK`.
  * **Global Match-Clock Bailout (`FORCE_PARK_TIME_SEC = 25.5s`):** If the match clock reaches `25.5s` and the robot has not started parking yet, `fsm.forceState(AutoState.TURN_TO_PARK)` aborts any unfinished cycle so the robot finishes parking before `30.0s`.

### Side-by-Side Path Parameters (Red Relative IMU; Mirrored Automatically for Blue)

| Phase | Garden Side (`2350 TPS`) | Flower Side (`2475 TPS`) |
| :--- | :--- | :--- |
| **1. Initial Positioning** | Drive straight `25.0 in` (`0°`), then aim `-25.0°` | Drive `15.0 in`, turn `-90°`, drive `18.0 in`, turn `0°`, drive `66.0 in`, aim `+90.0°` |
| **2. Preload Volley** | Verify `2350 TPS` → Feed `1.5s` | Verify `2475 TPS` → Feed `1.5s` |
| **3. Collect Cycle** | Turn `126.9°`, drive `30.0 in` → Turn `90.0°`, sweep `14.1 in` | Turn `180.0°`, drive `54.0 in` → Turn `-130.6°`, sweep `18.4 in` |
| **4. Return & 2nd Volley** | Turn `-62.2°`, drive `42.9 in` → Aim `-25.0°`, verify & fire `1.5s` | Turn `12.0°`, drive `67.5 in` → Aim `+90.0°`, verify & fire `1.5s` |
| **5. Park** | Turn `62.2°`, drive `42.9 in` → `SAFE_IDLE` | Turn `-106.7°`, drive `20.9 in` → `SAFE_IDLE` |

---

## 5. Robot Configuration (`HardwareMap` Names)

Ensure your Robot Controller configuration matches these exact device names:

| Device Type | Config Name | Port / Notes |
| :--- | :--- | :--- |
| `DcMotor` | `left_drive` | Left drivetrain motor(s) (`FORWARD`) |
| `DcMotor` | `right_drive` | Right drivetrain motor(s) (`REVERSE`) |
| `DcMotor` | `intake` | Main intake roller (`FORWARD`, `BRAKE`) |
| `DcMotorEx` | `launcher` | Flywheel shooter motor (`REVERSE`, `RUN_USING_ENCODER`, `FLOAT`) |
| `CRServo` | `left_intake_servo` | Front-left corner gecko wheel (`FORWARD`) |
| `CRServo` | `right_intake_servo` | Front-right corner gecko wheel (`REVERSE`) |
| `CRServo` | `windmill` | Game piece feeder servo |
| `IMU` | `imu` | Control Hub internal IMU (`Logo: RIGHT`, `USB: UP`) |
| WebcamName | Webcam 1 | USB webcam plugged into Control Hub USB port |

#### Webcam Setup & Calibration

1. Plug your USB webcam into the REV Control Hub, open Configure Robot → Scan on the Driver Station, verify the device name is Webcam 1, and click Save.
2. Mount the webcam facing forward in the same direction as your launcher.
3. Update RED_GARDEN_TAG_ID, RED_FLOWER_TAG_ID, BLUE_GARDEN_TAG_ID, and BLUE_FLOWER_TAG_ID in BiobuzzVision.java to match your field's AprilTag IDs.
4. If the camera is mounted slightly off-center from your shooter barrel, adjust CAMERA_YAW_OFFSET_DEG via FTC Dashboard until shots center dead-on the tag.

---

## 6. Match & Pit Quick-Reference Sheet

### Pre-Match Autonomous Setup (`BIOBUZZ All-Sides FSM Auto`)
1. Place robot with its rear bumper flat against the perimeter wall on your assigned corner.
2. Press **`INIT`** on the Driver Station (do not bump the robot after `INIT`).
3. Select configuration on **Gamepad 1** before pressing **`START`**:
   * **`X`** = **RED Alliance** | **`B`** = **BLUE Alliance**
   * **`A`** = **GARDEN Side** (`2350 TPS`) | **`Y`** = **FLOWER Side** (`2475 TPS` + Hive safety lane)

### TeleOp Controls (`BIOBUZZ Two-Driver TeleOp`)

#### Driver (`Gamepad 1`)

| Input | Action | Behavior |
| :--- | :--- | :--- |
| **Left Stick `Y`** | Throttle | Forward / Reverse (cubed curve for fine control) |
| **Right Stick `X`** | Turn | Left / Right (cubed curve for controlled aiming) |
| **Left Bumper (Hold)** | Slow Mode | Scales drive speed to **45%** for precision aiming |
| **Right Bumper (Hold)** | Turbo Mode | Overrides cubed curve for **100% linear torque** |

#### Operator (`Gamepad 2` & `Gamepad 1` Fallback)

| Input | Action | Behavior |
| :--- | :--- | :--- |
| Automatic (Default) | Auto-Intake | Runs intake & gecko servos continuously except while firing/unjamming |
| Right Trigger (Hold) | Auto-Fire | Pauses intake → spins flywheel → rumbles at target speed → feeds windmill |
| Left Trigger (Hold) | Pause Intake | Temporarily stops intake & gecko servos |
| B Button (Hold) | Reverse / Unjam | Reverses intake, gecko servos, flywheel (-800 TPS), and windmill |
| Y Button (Toggle) | Pre-Spin | Idles flywheel at 85% target TPS between cycles |
| A / X Buttons | Shot Presets | A = Garden (2350 TPS) | X = Flower (2475 TPS) |
| D-Pad Up / Down | Speed Trim | Adjusts target flywheel velocity by ±100 TPS per click |

### Haptic Rumble Alerts

* Single 200ms Pulse (Both Controllers): Flywheel reached target TPS (±120 TPS) and windmill is feeding.
* Double Blip (Both Controllers at 1:40): Endgame alert (20 seconds remaining in TeleOp).

## 7. Pit Diagnostic & Calibration Controls (Gamepad 1)


#### BIOBUZZ Pit Diagnostic

* Hold X / B: Test Left / Right drive side (35% power) and verify positive encoder inches.
* Hold A: Test main intake + left & right corner gecko servos (80% power).
* Hold Y: Test windmill feeder (80% power).
* Hold Right Trigger: Spin flywheel to 2350 TPS (hold Left Bumper simultaneously for 2475 TPS).
* Press D-Pad Down: Reset drive encoders and zero IMU yaw (0.00 deg).

#### BIOBUZZ Drive & PIDF Calibration

* Press A: Run closed-loop 24.0 in straight drive test.
* Press B: Run closed-loop +90.0° IMU turn test.
* Press X: Return to 0.0° IMU heading.
* Press & Hold Y: Push updated FTC Dashboard FLYWHEEL_P/I/D/F values live and spin flywheel.
* Press D-Pad Down: Cancel active move and zero encoders/IMU.

## 8. Tuning Reference (BiobuzzHardware.java)

* Encoder Distance Scale (TICKS_PER_INCH):
$$
\text{New TICKS\_PER\_INCH} = \text{Current TICKS\_PER\_INCH} \times \frac{24.0}{\text{Actual Measured Inches}}
$$

* Flywheel Velocity PIDF:
	* FLYWHEEL_F = 11.8 (feedforward base; adjust so P=0 holds ~2320–2350 TPS).
	* FLYWHEEL_P = 12.0 (increase by +2.0 if RPM sags during shots; decrease if oscillating).
	* FLYWHEEL_I = 0.0, FLYWHEEL_D = 0.0.
* IMU Turn PD & Anti-Stall:
	* BASE_MIN_TURN_POWER = 0.24 (voltage-normalized to 12.5V; increase +0.02 if turns stop short; decrease -0.02 if jittering).
	* TURN_KP = 0.012, TURN_KD = 0.0015 (increase TURN_KD by +0.0005 if turns overshoot/wag).
	* DRIVE_KP = 0.02 (heading hold gain during straight drives).