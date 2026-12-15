package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
// Add import at top of BiobuzzHardware.java:
import com.qualcomm.robotcore.hardware.VoltageSensor;

@Config
public class BiobuzzHardware {

    // Global FTC Dashboard Tunable Constants (Shared across Auto & TeleOp)
    public static double FLYWHEEL_P = 12.0;
    public static double FLYWHEEL_I = 0.0;
    public static double FLYWHEEL_D = 0.0;
    public static double FLYWHEEL_F = 11.8;

    public static double GARDEN_SHOT_TPS = 2350.0;
    public static double FLOWER_SHOT_TPS = 2475.0;
    public static double FLYWHEEL_TOLERANCE_TPS = 120.0;

    // Hardware Devices
    public final DcMotor intake;
    public final DcMotorEx launcher;
    public final CRServo leftIntakeServo;
    public final CRServo rightIntakeServo;
    public final CRServo windmill;
    public final IMU imu;

    public DcMotor leftDrive;
    public DcMotor rightDrive;

    // --- ROBOT CONSTANTS ---
    public static final double MOTOR_TICKS_PER_REV = 537.7;
    public static final double EXTERNAL_GEAR_RATIO = 1.0;
    public static final double WHEEL_DIAMETER_IN = 3.7795; // 96mm
    public static final double TICKS_PER_INCH = (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / (WHEEL_DIAMETER_IN * Math.PI);

    // --- TUNING CONSTANTS ---
    public static final double DRIVE_KP = 0.02;
    public static final double TURN_KP = 0.012;
    public static final double TURN_KD = 0.0015;
    public static final double BASE_MIN_TURN_POWER = 0.24;
    public static final double HEADING_TOLERANCE = 1.5;
    public static final double SETTLE_TIME_SEC = 0.25;

    // Add field inside BiobuzzHardware:
    public final VoltageSensor batteryVoltageSensor;
    public static double NOMINAL_VOLTAGE = 12.5;

    // State tracking for non-blocking driveStraight & turnToAngle
    private boolean stateInitialized = false;
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime turnTimer = new ElapsedTime();
    private double lastError = 0.0;
    private double lastTime = 0.0;
    private double stallBoost = 0.0;

    // --- STALL MONITOR FIELDS ---
    private final ElapsedTime stallWindowTimer = new ElapsedTime();
    private double lastStallCheckLeftIn = 0.0;
    private double lastStallCheckRightIn = 0.0;
    private double lastStallCheckHeading = 0.0;

    public BiobuzzHardware(HardwareMap hardwareMap, boolean initDriveMotors) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        windmill = hardwareMap.get(CRServo.class, "windmill");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        leftIntakeServo.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);

        configureFlywheelPid();

        if (initDriveMotors) {
            leftDrive = hardwareMap.get(DcMotor.class, "left_drive");
            rightDrive = hardwareMap.get(DcMotor.class, "right_drive");

            leftDrive.setDirection(DcMotor.Direction.FORWARD);
            rightDrive.setDirection(DcMotor.Direction.REVERSE);

            leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters params = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(params);
        imu.resetYaw();
    }

    public void resetDriveState() {
        stateInitialized = false;
        stopMotors();
        resetStallMonitor();
    }

    public void resetDriveEncoders() {
        if (leftDrive == null || rightDrive == null) return;
        leftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public double getLeftDriveInches() {
        return (leftDrive != null) ? leftDrive.getCurrentPosition() / TICKS_PER_INCH : 0.0;
    }

    public double getRightDriveInches() {
        return (rightDrive != null) ? rightDrive.getCurrentPosition() / TICKS_PER_INCH : 0.0;
    }

    public void resetStallMonitor() {
        stallWindowTimer.reset();
        lastStallCheckLeftIn = getLeftDriveInches();
        lastStallCheckRightIn = getRightDriveInches();
        lastStallCheckHeading = getHeading();
    }

    /**
 * Returns true if the drivetrain is commanded to move but encoders & IMU show < 0.5 in / 3 deg
 * change over 0.60 seconds (after an initial 0.50s grace period).
 */
    public boolean isDriveStalled(double stateSeconds) {
        if (leftDrive == null || rightDrive == null)
            return false;
        if (stateSeconds < 0.50) {
            resetStallMonitor();
            return false;
        }
        if (stallWindowTimer.seconds() >= 0.60) {
            double curLeft = getLeftDriveInches();
            double curRight = getRightDriveInches();
            double curHeading = getHeading();

            double dLeft = Math.abs(curLeft - lastStallCheckLeftIn);
            double dRight = Math.abs(curRight - lastStallCheckRightIn);
            double dYaw = Math.abs(normalizeAngle(curHeading - lastStallCheckHeading));

            boolean motorsCommanded = Math.abs(leftDrive.getPower()) > 0.15 || Math.abs(rightDrive.getPower()) > 0.15;

            lastStallCheckLeftIn = curLeft;
            lastStallCheckRightIn = curRight;
            lastStallCheckHeading = curHeading;
            stallWindowTimer.reset();

            return motorsCommanded && (dLeft < 0.50) && (dRight < 0.50) && (dYaw < 3.0);
        }
        return false;
    }

    public void configureFlywheelPid() {
        launcher.setDirection(DcMotor.Direction.REVERSE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F)
        );
    }

    public void setIntake(double power) {
        intake.setPower(power);
        leftIntakeServo.setPower(power);
        rightIntakeServo.setPower(power);
    }

    public void setFlywheelVelocity(double ticksPerSecond) {
        launcher.setVelocity(ticksPerSecond);
    }

    public double getFlywheelVelocity() {
        return Math.abs(launcher.getVelocity());
    }

    public boolean isFlywheelAtTarget(double targetTps) {
        return Math.abs(getFlywheelVelocity() - targetTps) <= FLYWHEEL_TOLERANCE_TPS;
    }

    public void setWindmill(double power) {
        windmill.setPower(power);
    }

    public void setArcadeDrive(double forward, double turn, double speedScale) {
        if (leftDrive == null || rightDrive == null)
            return;

        double leftPower = (forward + turn) * speedScale;
        double rightPower = (forward - turn) * speedScale;
        double maxMag = Math.max(1.0, Math.max(Math.abs(leftPower), Math.abs(rightPower)));

        leftDrive.setPower(leftPower / maxMag);
        rightDrive.setPower(rightPower / maxMag);
    }

    // Add helper method:
    public double getBatteryVoltage() {
        double v = batteryVoltageSensor.getVoltage();
        return (v > 5.0) ? v : NOMINAL_VOLTAGE; // Guard against invalid 0V reads
    }

    public boolean driveStraight(double inches, double maxSpeed, double targetHeading) {
        if (leftDrive == null || rightDrive == null) return true;
        int targetTicks = (int) Math.round(inches * TICKS_PER_INCH);

        if (!stateInitialized) {
            leftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            stateInitialized = true;
        }

        double avgTicks = (Math.abs(leftDrive.getCurrentPosition()) + Math.abs(rightDrive.getCurrentPosition())) / 2.0;

        if (avgTicks >= Math.abs(targetTicks)) {
            stopMotors();
            return true;
        }

        double error = normalizeAngle(targetHeading - getHeading());
        double turnCorrection = error * DRIVE_KP;

        double direction = Math.signum(inches);
        double leftPower = Range.clip((maxSpeed * direction) - turnCorrection, -1.0, 1.0);
        double rightPower = Range.clip((maxSpeed * direction) + turnCorrection, -1.0, 1.0);

        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);

        return false;
    }

    public boolean turnToAngle(double targetAngle, double maxSpeed) {
        if (leftDrive == null || rightDrive == null) return true;

        if (!stateInitialized) {
            leftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            settleTimer.reset();
            turnTimer.reset();
            lastError = normalizeAngle(targetAngle - getHeading());
            lastTime = turnTimer.seconds();
            stallBoost = 0;
            stateInitialized = true;
        }

        double currentTime = turnTimer.seconds();
        double dt = currentTime - lastTime;
        double error = normalizeAngle(targetAngle - getHeading());

        if (Math.abs(error) <= HEADING_TOLERANCE) {
            stopMotors();
            stallBoost = 0;
            return settleTimer.seconds() >= SETTLE_TIME_SEC;
        } else {
            settleTimer.reset();
        }

        double derivative = (dt > 0) ? (error - lastError) / dt : 0;
        double turnPower = (error * TURN_KP) + (derivative * TURN_KD);

        if (Math.abs(error) > HEADING_TOLERANCE && Math.abs(derivative) < 1.5) {
            stallBoost += 0.002;
        } else {
            stallBoost = 0;
        }
        
        double voltageScale = NOMINAL_VOLTAGE / getBatteryVoltage();
        double scaledMinPower = BASE_MIN_TURN_POWER * voltageScale;
        double effectiveMinPower = Range.clip(scaledMinPower + stallBoost, scaledMinPower, 0.42);

        if (Math.abs(turnPower) < effectiveMinPower) {
            turnPower = Math.copySign(effectiveMinPower, turnPower);
        }

        turnPower = Range.clip(turnPower, -maxSpeed, maxSpeed);

        leftDrive.setPower(-turnPower);
        rightDrive.setPower(turnPower);

        lastError = error;
        lastTime = currentTime;
        return false;
    }

    public double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle <= -180) angle += 360;
        return angle;
    }

    public void stopMotors() {
        if (leftDrive != null) leftDrive.setPower(0.0);
        if (rightDrive != null) rightDrive.setPower(0.0);
    }

    public void stopAllMechanisms() {
        stopMotors();
        setIntake(0.0);
        setFlywheelVelocity(0.0);
        setWindmill(0.0);
    }
}
