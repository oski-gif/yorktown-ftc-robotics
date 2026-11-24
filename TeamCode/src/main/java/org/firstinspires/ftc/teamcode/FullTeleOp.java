package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/**
 * FullTeleOp - FTC SDK 12
 *
 * Manual: left stick = forward/strafe, right stick X = turn; LB = 50% precision.
 * L2 = intake; R2 = analog shooter until Square has been used, then 3700-RPM on/off.
 * Triangle = servo0 (~50 degrees). Circle = reversed servo10 (~90 degrees).
 * Hold Square = AprilTag HIVE alignment (releasing restores manual/hold).
 * At neutral sticks, Pinpoint position hold engages after the robot settles.
 *
 * ODOMETRY WIRING WORKAROUND: The physical forward pod is connected to the
 * Pinpoint Y input, and the lateral pod is connected to Pinpoint X.
 * This OpMode reconstructs odometry from raw encoder ticks and IMU heading,
 * swaps those two channels in software, and compensates for pod locations.
 * Position hold is enabled, but uses conservative power and fault limits.
 */
@TeleOp(name = "Full TeleOp", group = "One")
public class FullTeleOp extends LinearOpMode {

    // ============================================================
    // HARDWARE NAMES - MUST MATCH DRIVER STATION CONFIGURATION
    // ============================================================
    private static final String FL_NAME = "motor0";
    private static final String BL_NAME = "motor1";
    private static final String FR_NAME = "motor2";
    private static final String BR_NAME = "motor3";
    private static final String INTAKE_NAME = "motor10";
    private static final String SHOOTER_NAME = "motor11";
    private static final String SERVO0_NAME = "servo0";
    private static final String SERVO10_NAME = "servo10";
    private static final String ODOMETRY_NAME = "odometry";
    private static final String CAMERA_NAME = "Webcam 1";

    // ============================================================
    // NORMAL DRIVE AND MECHANISMS
    // ============================================================
    private static final double NORMAL_SPEED = 0.80;
    private static final double PRECISION_SPEED = 0.50;
    private static final double STRAFE_CORRECTION = 1.10;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_DEADZONE = 0.05;
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double APRILTAG_SHOOTER_RPM = 3700.0;
    private static final double SERVO0_REST = 0.0;
    private static final double SERVO0_PRESSED = 50.0 / 180.0;
    private static final double SERVO10_REST = 0.0;
    private static final double SERVO10_PRESSED = 90.0 / 180.0;

    // ============================================================
    // SOFTWARE-REWIRED PINPOINT LOCALIZER - ADJUST HERE
    // ============================================================
    // X connector actually receives your LEFT/RIGHT pod.
    // Y connector actually receives your FORWARD/BACK pod.
    // We read the RAW encoder ticks and assign them to the correct axes.
    // This cannot be fixed by EncoderDirection alone.
    //
    // Measured pod locations relative to robot center:
    //   FORWARD pod: 156 mm behind, 95 mm RIGHT  (y = -0.095 m)
    //   STRAFE pod:  156 mm behind, 90 mm LEFT   (x = -0.156 m)
    // Only the lateral position of the forward pod and the fore-aft
    // position of the strafe pod matter for rotation compensation.
    private static final double FORWARD_POD_RIGHT_M = 0.095;
    private static final double FORWARD_POD_BEHIND_M = 0.156;
    private static final double STRAFE_POD_LEFT_M = 0.090;
    private static final double STRAFE_POD_BEHIND_M = 0.156;

    // Assumes your existing goBILDA 4-Bar pods (19.89436789 ticks/mm).
    // If your actual pod model is SWINGARM, this number MUST be changed.
    private static final double POD_TICKS_PER_METER = 19894.36789;

    // Based on your observed directions:
    //  Pinpoint Y increases when robot drives forward -> +1 for forward.
    //  Pinpoint X increases when robot drives right -> -1 for left.
    // These apply to RAW counters (no firmware direction transformation).
    private static final double RAW_FORWARD_SIGN = 1.0;
    private static final double RAW_LEFT_SIGN = -1.0;

    private static final boolean ENABLE_POSITION_HOLD = true;

    // Do not start hold until the driver has deliberately moved at least
    // once after START. This lets the driver first inspect telemetry.
    private static final boolean HOLD_REQUIRE_MANUAL_DRIVE_FIRST = true;

    // Reject physically implausible one-update jumps or stale updates.
    private static final double ODO_MAX_FRAME_TRAVEL_M = 0.10;
    private static final double ODO_MAX_FRAME_TURN_DEG = 20.0;
    private static final double ODO_MAX_FRAME_SECONDS = 0.25;
    private static final double ODO_VELOCITY_ALPHA = 0.22;

    // ============================================================
    // STABLE POSITION HOLD - ADJUST THESE FOR FUTURE TUNING
    // ============================================================
    // These are intentionally LOW for initial testing. Not 80% power.
    private static final double HOLD_TRANSLATION_KP = 0.65;  // power per meter
    private static final double HOLD_TRANSLATION_KD = 0.20;  // power per (meter/second)
    private static final double HOLD_HEADING_KP = 0.006;     // power per degree
    private static final double HOLD_HEADING_KD = 0.003;     // power per (degree/second)
    private static final double HOLD_MAX_TRANSLATION = 0.09;
    private static final double HOLD_MAX_TURN = 0.06;
    private static final double HOLD_MAX_WHEEL_POWER = 0.12;
    private static final double HOLD_SLEW_PER_LOOP = 0.009;

    private static final double HOLD_POSITION_TOLERANCE_M = 0.025;
    private static final double HOLD_HEADING_TOLERANCE_DEG = 2.5;
    private static final double HOLD_SETTLE_SECONDS = 0.35;
    private static final double HOLD_CAPTURE_MAX_SPEED_MPS = 0.045;
    private static final double HOLD_CAPTURE_MAX_TURN_DPS = 5.0;

    // Fail closed rather than repeatedly chasing a bad reading.
    private static final double HOLD_MAX_DISPLACEMENT_M = 0.15;
    private static final double HOLD_MAX_HEADING_ERROR_DEG = 15.0;
    private static final double HOLD_MAX_CORRECTION_SECONDS = 2.5;
    private static final double HOLD_GROWTH_CHECK_SECONDS = 0.40;
    private static final double HOLD_UNEXPECTED_GROWTH_M = 0.030;

    // ============================================================
    // APRILTAG SHOOTING POSITION - CHANGE THESE AFTER TESTING
    // ============================================================
    // The camera's measured, known-good target pose:
    private static final double TAG_TARGET_X_M = 0.188;
    private static final double TAG_TARGET_Y_M = 1.604;
    private static final double TAG_TARGET_RANGE_M = 1.612;
    // Replace 0 with the measured yaw at the known-good shooting position.
    private static final double TAG_TARGET_YAW_DEG = 0.0;
    private static final double TAG_TARGET_BEARING_DEG =
            -Math.toDegrees(Math.atan2(TAG_TARGET_X_M, TAG_TARGET_Y_M));

    // Vision gains/speed limits: separate from shooting-position settings.
    private static final double TAG_RANGE_KP = 0.80;
    private static final double TAG_BEARING_KP = 0.012;
    private static final double TAG_YAW_KP = 0.015;
    private static final double TAG_MAX_DRIVE = 0.22;
    private static final double TAG_MAX_STRAFE = 0.20;
    private static final double TAG_MAX_TURN = 0.16;
    private static final double TAG_MAX_WHEEL_POWER = 0.28;
    private static final double TAG_RANGE_TOLERANCE_M = 0.025;
    private static final double TAG_BEARING_TOLERANCE_DEG = 1.5;
    private static final double TAG_YAW_TOLERANCE_DEG = 2.0;
    private static final int TAG_FRAMES_TO_LOCK = 3;
    private static final double TAG_FILTER_ALPHA = 0.30;
    private static final double TAG_DROPOUT_GRACE_SEC = 0.25;
    private static final double TAG_FULL_REACQUIRE_SEC = 0.80;
    private static final double TAG_INITIAL_FRAME_GAP_SEC = 0.20;
    private static final double TAG_MIN_RANGE_M = 0.40;
    private static final double TAG_MAX_RANGE_M = 3.00;
    private static final double TAG_MAX_RANGE_JUMP_M = 0.35;
    private static final double TAG_MAX_BEARING_JUMP_DEG = 12.0;
    private static final double TAG_MAX_YAW_JUMP_DEG = 15.0;

    // ============================================================
    // HARDWARE AND STATE
    // ============================================================
    private DcMotor frontLeft, backLeft, frontRight, backRight, intake;
    private DcMotorEx shooter;
    private Servo servo0, servo10;
    private GoBildaPinpointDriver pinpoint;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private final ElapsedTime runtime = new ElapsedTime();

    private boolean aprilTagShotMode = false;
    private boolean squareWasHeld = false;

    // Corrected world pose (field X forward, Y left, heading CCW).
    private double correctedX = 0.0;
    private double correctedY = 0.0;
    private double correctedHeadingRad = 0.0;
    private double correctedVelX = 0.0;
    private double correctedVelY = 0.0;
    private double correctedTurnDps = 0.0;
    private boolean correctedOdoInitialized = false;
    private boolean correctedOdoReady = false;
    private int previousPinpointX, previousPinpointY;
    private double previousHeadingRad, previousOdoTime;
    private String odoMessage = "Not initialized";
    private boolean manualDriveSeen = false;

    // Position-hold state (target is captured only after settling).
    private boolean holdTargetValid = false;
    private boolean holdFaultLatched = false;
    private double holdX, holdY, holdHeadingDeg;
    private double settleStart = -1.0;
    private double correctionStart = -1.0;
    private double correctionStartError = 0.0;
    private double lastHoldFL, lastHoldBL, lastHoldFR, lastHoldBR;

    // Vision state.
    private boolean tagLocked = false;
    private boolean tagFilterInitialized = false;
    private int tagConsecutiveFrames = 0;
    private String candidateClusterName = null;
    private String lockedClusterName = null;
    private double lastTagSeenTime = -100.0;
    private double tagX, tagY, tagRange, tagBearing, tagYaw;

    @Override
    public void runOpMode() {
        frontLeft = initDriveMotor(FL_NAME, DcMotorSimple.Direction.REVERSE);
        backLeft = initDriveMotor(BL_NAME, DcMotorSimple.Direction.REVERSE);
        frontRight = initDriveMotor(FR_NAME, DcMotorSimple.Direction.FORWARD);
        backRight = initDriveMotor(BR_NAME, DcMotorSimple.Direction.FORWARD);

        intake = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // no encoder cable
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        servo0 = hardwareMap.get(Servo.class, SERVO0_NAME);
        servo0.setPosition(SERVO0_REST);

        servo10 = hardwareMap.get(Servo.class, SERVO10_NAME);
        servo10.setDirection(Servo.Direction.REVERSE); // opposite direction, as requested
        servo10.setPosition(SERVO10_REST);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, ODOMETRY_NAME);
        configurePinpoint();
        initAprilTag();

        telemetry.addLine("FULL TELEOP READY");
        telemetry.addLine("Left stick drive/strafe; right stick turn; LB precision");
        telemetry.addLine("L2 intake; R2 shooter; Triangle servo0; Circle servo10");
        telemetry.addLine("Hold Square = HIVE align; afterwards R2 = 3700 RPM");
        telemetry.addLine("Pinpoint pods physically SWAPPED on X/Y sockets");
        telemetry.addLine("Software odometry swaps raw X and Y counts");
        telemetry.addData("Physical offsets (mm)", "forward pod right %.0f / lateral pod back %.0f",
                FORWARD_POD_RIGHT_M * 1000.0, STRAFE_POD_BEHIND_M * 1000.0);
        telemetry.addData("Position Hold", ENABLE_POSITION_HOLD ? "ENABLED - LOW POWER" : "DISABLED");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            if (visionPortal != null) visionPortal.close();
            return;
        }
        runtime.reset();

        try {
            while (opModeIsActive()) {
                // Use Pinpoint only as an encoder/IMU sensor source.
                // Its internally fused X/Y are wrong for swapped pod wiring.
                pinpoint.update();
                updateCorrectedOdometry();
                updateDriveControl();
                updateIntake();
                updateShooter();
                updateServo0();
                updateServo10();

                telemetry.addLine("--- SOFTWARE-CORRECTED ODOMETRY ---");
                telemetry.addData("Pinpoint status", "%s", pinpoint.getDeviceStatus());
                telemetry.addData("Localizer", "%s", odoMessage);
                telemetry.addData("X Forward", "%.3f m", correctedX);
                telemetry.addData("Y Left", "%.3f m", correctedY);
                telemetry.addData("Heading CCW", "%.1f deg", Math.toDegrees(correctedHeadingRad));
                telemetry.addData("Velocity", "X %.3f / Y %.3f m/s", correctedVelX, correctedVelY);
                telemetry.addData("Raw X (lateral)", "%d", pinpoint.getEncoderX());
                telemetry.addData("Raw Y (forward)", "%d", pinpoint.getEncoderY());
                telemetry.update();
                sleep(20);
            }
        } finally {
            stopAllMotors();
            servo0.setPosition(SERVO0_REST);
            servo10.setPosition(SERVO10_REST);
            if (visionPortal != null) visionPortal.close();
        }
    }

    // ============================================================
    // CUSTOM TWO-POD ODOMETRY (NO WIRING CHANGE NEEDED)
    // ============================================================
    private void updateCorrectedOdometry() {
        correctedOdoReady = false;
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            correctedOdoInitialized = false;
            odoMessage = "NOT READY - hold disabled";
            return;
        }

        double now = runtime.seconds();
        double heading = pinpoint.getPosition().getHeading(AngleUnit.RADIANS);
        int encoderX = pinpoint.getEncoderX(); // actually physical lateral wheel
        int encoderY = pinpoint.getEncoderY(); // actually physical forward wheel

        if (!Double.isFinite(heading)) {
            correctedOdoInitialized = false;
            odoMessage = "BAD HEADING - hold disabled";
            return;
        }

        if (!correctedOdoInitialized) {
            previousPinpointX = encoderX;
            previousPinpointY = encoderY;
            previousHeadingRad = heading;
            previousOdoTime = now;
            correctedHeadingRad = heading;
            correctedVelX = correctedVelY = correctedTurnDps = 0.0;
            correctedOdoInitialized = true;
            correctedOdoReady = true;
            odoMessage = "READY (raw channels swapped in code)";
            return;
        }

        double dt = now - previousOdoTime;
        if (dt < 0.005) { // Wait for a meaningful time interval.
            correctedOdoReady = true;
            odoMessage = "READY";
            return;
        }

        if (dt > ODO_MAX_FRAME_SECONDS) {
            // Never accumulate a large, stale motion jump.
            correctedOdoInitialized = false;
            odoMessage = "STALE SAMPLE - hold stopped";
            return;
        }

        double headingStep = normalizeRadians(heading - previousHeadingRad);
        double wheelForward = RAW_FORWARD_SIGN
                * (encoderY - previousPinpointY) / POD_TICKS_PER_METER;
        double wheelLeft = RAW_LEFT_SIGN
                * (encoderX - previousPinpointX) / POD_TICKS_PER_METER;

        // Compensate wheel readings for robot rotation around its center.
        // Forward pod is at y = -0.095 m (right of center).
        // Lateral pod is at x = -0.156 m (behind center).
        double centerForward = wheelForward - FORWARD_POD_RIGHT_M * headingStep;
        double centerLeft = wheelLeft + STRAFE_POD_BEHIND_M * headingStep;

        if (!Double.isFinite(centerForward) || !Double.isFinite(centerLeft) ||
                Math.hypot(centerForward, centerLeft) > ODO_MAX_FRAME_TRAVEL_M ||
                Math.abs(Math.toDegrees(headingStep)) > ODO_MAX_FRAME_TURN_DEG) {
            correctedOdoInitialized = false;
            odoMessage = "IMPLAUSIBLE SENSOR JUMP - hold stopped";
            return;
        }

        // Midpoint heading reduces error during simultaneous turns/translations.
        double mid = previousHeadingRad + 0.5 * headingStep;
        double dx = centerForward * Math.cos(mid) - centerLeft * Math.sin(mid);
        double dy = centerForward * Math.sin(mid) + centerLeft * Math.cos(mid);
        correctedX += dx;
        correctedY += dy;
        correctedHeadingRad = heading;

        double alpha = ODO_VELOCITY_ALPHA;
        correctedVelX += alpha * (dx / dt - correctedVelX);
        correctedVelY += alpha * (dy / dt - correctedVelY);
        correctedTurnDps += alpha * (Math.toDegrees(headingStep) / dt - correctedTurnDps);

        previousPinpointX = encoderX;
        previousPinpointY = encoderY;
        previousHeadingRad = heading;
        previousOdoTime = now;
        correctedOdoReady = true;
        odoMessage = "READY - axes corrected";
    }

    // ============================================================
    // DRIVE PRIORITY: SQUARE > MANUAL > POSITION HOLD
    // ============================================================
    private void updateDriveControl() {
        boolean squareHeld = gamepad1.x;
        boolean sticksMoving =
                Math.abs(gamepad1.left_stick_x) > STICK_DEADZONE ||
                        Math.abs(gamepad1.left_stick_y) > STICK_DEADZONE ||
                        Math.abs(gamepad1.right_stick_x) > STICK_DEADZONE;

        if (squareHeld) {
            aprilTagShotMode = true;
            resetPositionHold();
            runAprilTagAlignment();
            squareWasHeld = true;
            return;
        }
        if (squareWasHeld) {
            resetAprilTagTracking();
            resetPositionHold();
        }
        squareWasHeld = false;

        if (sticksMoving) {
            manualDriveSeen = true;
            resetPositionHold(); // immediately give control to the driver
            runManualDrive();
        } else if (ENABLE_POSITION_HOLD &&
                (!HOLD_REQUIRE_MANUAL_DRIVE_FIRST || manualDriveSeen)) {
            runOdometryHold();
        } else {
            stopDrive();
            telemetry.addData("Drive", "IDLE - use sticks once to arm hold");
        }
    }

    private void runManualDrive() {
        double drive = -gamepad1.left_stick_y;
        double right = gamepad1.left_stick_x * STRAFE_CORRECTION;
        double turnRight = gamepad1.right_stick_x;

        double mag = Math.hypot(right, drive);
        if (mag > 0) {
            double scale = applyDeadzone(mag, STICK_DEADZONE) / mag;
            drive *= scale;
            right *= scale;
        }
        turnRight = applyDeadzone(turnRight, STICK_DEADZONE);
        double speed = gamepad1.left_bumper ? PRECISION_SPEED : NORMAL_SPEED;
        setMecanum(drive, right, turnRight, speed);
        telemetry.addData("Drive", gamepad1.left_bumper ? "MANUAL PRECISION" : "MANUAL NORMAL");
    }

    // ============================================================
    // POSITION HOLD - LOW POWER, DAMPED, WITH STOP CONDITIONS
    // ============================================================
    private void runOdometryHold() {
        if (!correctedOdoReady) {
            stopDrive();
            holdFaultLatched = true;
            telemetry.addData("Hold", "SAFETY STOP: corrected odometry not ready");
            return;
        }

        double now = runtime.seconds();
        double x = correctedX;
        double y = correctedY;
        double hdg = Math.toDegrees(correctedHeadingRad);
        double vx = correctedVelX;
        double vy = correctedVelY;
        double vHeading = correctedTurnDps;

        if (!Double.isFinite(x) || !Double.isFinite(y) ||
                !Double.isFinite(hdg) || !Double.isFinite(vx) ||
                !Double.isFinite(vy) || !Double.isFinite(vHeading)) {
            stopDrive();
            holdFaultLatched = true;
            telemetry.addData("Hold", "FAULT: Invalid sensor data");
            return;
        }

        if (holdFaultLatched) {
            stopDrive();
            telemetry.addData("Hold", "STOPPED: move stick to reset");
            return;
        }

        // Do not capture a hold target while the robot is still coasting.
        if (!holdTargetValid) {
            double speed = Math.hypot(vx, vy);
            if (speed > HOLD_CAPTURE_MAX_SPEED_MPS ||
                    Math.abs(vHeading) > HOLD_CAPTURE_MAX_TURN_DPS) {
                settleStart = -1.0;
                stopDrive();
                telemetry.addData("Hold", "WAITING TO SETTLE");
                return;
            }
            if (settleStart < 0.0) settleStart = now;
            if (now - settleStart < HOLD_SETTLE_SECONDS) {
                stopDrive();
                telemetry.addData("Hold", "SETTLING");
                return;
            }
            holdX = x;
            holdY = y;
            holdHeadingDeg = hdg;
            holdTargetValid = true;
            correctionStart = -1.0;
            stopDrive();
            telemetry.addData("Hold", "TARGET CAPTURED");
            return;
        }

        double errorX = holdX - x; // field frame, +X forward
        double errorY = holdY - y; // field frame, +Y left
        double headingError = normalizeDegrees(holdHeadingDeg - hdg);
        double distanceError = Math.hypot(errorX, errorY);

        if (distanceError > HOLD_MAX_DISPLACEMENT_M ||
                Math.abs(headingError) > HOLD_MAX_HEADING_ERROR_DEG) {
            holdFaultLatched = true;
            stopDrive();
            telemetry.addData("Hold", "SAFETY STOP: displacement too large");
            return;
        }

        boolean positionGood = distanceError <= HOLD_POSITION_TOLERANCE_M;
        boolean headingGood = Math.abs(headingError) <= HOLD_HEADING_TOLERANCE_DEG;
        if (positionGood && headingGood) {
            correctionStart = -1.0;
            stopDrive();
            telemetry.addData("Hold", "IN TOLERANCE");
            return;
        }

        // Detect persistent failure or positive-feedback motion and stop.
        if (correctionStart < 0.0) {
            correctionStart = now;
            correctionStartError = distanceError;
        } else {
            double correctionElapsed = now - correctionStart;
            if (correctionElapsed > HOLD_MAX_CORRECTION_SECONDS ||
                    (correctionElapsed > HOLD_GROWTH_CHECK_SECONDS &&
                            distanceError > correctionStartError + HOLD_UNEXPECTED_GROWTH_M)) {
                holdFaultLatched = true;
                stopDrive();
                telemetry.addData("Hold", "SAFETY STOP: correction not converging");
                return;
            }
        }

        // Rotate the FIELD-frame translation error and velocity into ROBOT axes.
        double rad = Math.toRadians(hdg);
        double cos = Math.cos(rad);
        double sin = Math.sin(rad);
        double forwardError = errorX * cos + errorY * sin;
        double rightError = errorX * sin - errorY * cos;
        double forwardVelocity = vx * cos + vy * sin;
        double rightVelocity = vx * sin - vy * cos;

        // Damped proportional control. Signs must match the tested manual drive.
        double drive = Range.clip(
                HOLD_TRANSLATION_KP * forwardError - HOLD_TRANSLATION_KD * forwardVelocity,
                -HOLD_MAX_TRANSLATION, HOLD_MAX_TRANSLATION);
        double strafeRight = Range.clip(
                HOLD_TRANSLATION_KP * rightError - HOLD_TRANSLATION_KD * rightVelocity,
                -HOLD_MAX_TRANSLATION, HOLD_MAX_TRANSLATION);
        // Pinpoint heading is CCW positive; drive mixer turnRight is CW positive.
        double turnRight = Range.clip(
                -HOLD_HEADING_KP * headingError + HOLD_HEADING_KD * vHeading,
                -HOLD_MAX_TURN, HOLD_MAX_TURN);

        // Suppress unnecessary axis correction close to the target.
        if (positionGood) {
            drive = 0.0;
            strafeRight = 0.0;
        }
        if (headingGood) turnRight = 0.0;

        setHoldMecanum(drive, strafeRight, turnRight);
        telemetry.addData("Hold", "CORRECTING (limited to 12%%)");
        telemetry.addData("Hold distance error", "%.3f m", distanceError);
        telemetry.addData("Hold heading error", "%.1f deg", headingError);
        telemetry.addData("Hold commands", "F %.3f R %.3f T %.3f",
                drive, strafeRight, turnRight);
    }

    private void resetPositionHold() {
        holdTargetValid = false;
        holdFaultLatched = false;
        settleStart = -1.0;
        correctionStart = -1.0;
        resetHoldSlew();
    }

    private void resetHoldSlew() {
        lastHoldFL = lastHoldBL = lastHoldFR = lastHoldBR = 0.0;
    }

    private void setHoldMecanum(double drive, double right, double turnRight) {
        // Existing working mecanum mixer. Normalize to absolute wheel cap.
        double fl = drive + right + turnRight;
        double bl = drive - right + turnRight;
        double fr = drive - right - turnRight;
        double br = drive + right - turnRight;
        double max = Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                Math.max(Math.abs(fr), Math.abs(br)));
        if (max > HOLD_MAX_WHEEL_POWER) {
            double factor = HOLD_MAX_WHEEL_POWER / max;
            fl *= factor; bl *= factor; fr *= factor; br *= factor;
        }
        // Limit changes each loop, rather than snapping to the correction power.
        lastHoldFL = slew(lastHoldFL, fl, HOLD_SLEW_PER_LOOP);
        lastHoldBL = slew(lastHoldBL, bl, HOLD_SLEW_PER_LOOP);
        lastHoldFR = slew(lastHoldFR, fr, HOLD_SLEW_PER_LOOP);
        lastHoldBR = slew(lastHoldBR, br, HOLD_SLEW_PER_LOOP);
        frontLeft.setPower(lastHoldFL);
        backLeft.setPower(lastHoldBL);
        frontRight.setPower(lastHoldFR);
        backRight.setPower(lastHoldBR);
    }

    private static double slew(double previous, double desired, double maximumStep) {
        return previous + Range.clip(desired - previous, -maximumStep, maximumStep);
    }

    // ============================================================
    // APRILTAG ALIGNMENT - PREVIOUS BEHAVIOR PRESERVED
    // ============================================================
    private void runAprilTagAlignment() {
        double now = runtime.seconds();
        AprilTagClusterDetection detection = findTargetCluster();
        boolean freshDetection = false;

        if (detection != null) {
            double newX = detection.ftcPose.x;
            double newY = detection.ftcPose.y;
            double newRange = detection.ftcPose.range;
            double newBearing = detection.ftcPose.bearing;
            double newYaw = detection.ftcPose.yaw;
            String name = detection.metadata.shortName;

            if (!tagLocked) {
                if (candidateClusterName == null || !candidateClusterName.equals(name)) {
                    candidateClusterName = name;
                    tagConsecutiveFrames = 1;
                    tagFilterInitialized = false;
                } else {
                    tagConsecutiveFrames++;
                }
            }

            boolean plausible = true;
            if (tagLocked && tagFilterInitialized) {
                if (Math.abs(newRange - tagRange) > TAG_MAX_RANGE_JUMP_M ||
                        Math.abs(normalizeDegrees(newBearing - tagBearing)) > TAG_MAX_BEARING_JUMP_DEG ||
                        Math.abs(normalizeDegrees(newYaw - tagYaw)) > TAG_MAX_YAW_JUMP_DEG) {
                    plausible = false;
                }
            }
            if (plausible) {
                freshDetection = true;
                lastTagSeenTime = now;
                if (!tagFilterInitialized) {
                    tagX = newX; tagY = newY; tagRange = newRange;
                    tagBearing = newBearing; tagYaw = newYaw;
                    tagFilterInitialized = true;
                } else {
                    tagX = blend(tagX, newX, TAG_FILTER_ALPHA);
                    tagY = blend(tagY, newY, TAG_FILTER_ALPHA);
                    tagRange = blend(tagRange, newRange, TAG_FILTER_ALPHA);
                    tagBearing = blendAngle(tagBearing, newBearing, TAG_FILTER_ALPHA);
                    tagYaw = blendAngle(tagYaw, newYaw, TAG_FILTER_ALPHA);
                }
                if (!tagLocked && tagConsecutiveFrames >= TAG_FRAMES_TO_LOCK) {
                    tagLocked = true;
                    lockedClusterName = name;
                }
            }
        }

        if (!tagLocked && !freshDetection &&
                now - lastTagSeenTime > TAG_INITIAL_FRAME_GAP_SEC) {
            candidateClusterName = null;
            tagConsecutiveFrames = 0;
            tagFilterInitialized = false;
        }
        double age = now - lastTagSeenTime;
        if (tagLocked && age > TAG_FULL_REACQUIRE_SEC) {
            resetAprilTagTracking();
            stopDrive();
            telemetry.addData("AprilTag", "LOST - REACQUIRING");
            return;
        }
        if (!tagLocked || !tagFilterInitialized) {
            stopDrive();
            telemetry.addData("AprilTag", "ACQUIRING %d/%d",
                    tagConsecutiveFrames, TAG_FRAMES_TO_LOCK);
            return;
        }
        if (age > TAG_DROPOUT_GRACE_SEC) {
            stopDrive();
            telemetry.addData("AprilTag", "WAITING FOR TARGET");
            return;
        }

        double rangeError = tagRange - TAG_TARGET_RANGE_M;
        double bearingError = normalizeDegrees(tagBearing - TAG_TARGET_BEARING_DEG);
        double yawError = normalizeDegrees(tagYaw - TAG_TARGET_YAW_DEG);
        if (Math.abs(rangeError) < TAG_RANGE_TOLERANCE_M) rangeError = 0.0;
        if (Math.abs(bearingError) < TAG_BEARING_TOLERANCE_DEG) bearingError = 0.0;
        if (Math.abs(yawError) < TAG_YAW_TOLERANCE_DEG) yawError = 0.0;

        double drive = Range.clip(rangeError * TAG_RANGE_KP, -TAG_MAX_DRIVE, TAG_MAX_DRIVE);
        double turnRight = Range.clip(-bearingError * TAG_BEARING_KP,
                -TAG_MAX_TURN, TAG_MAX_TURN);
        double strafeRight = Range.clip(yawError * TAG_YAW_KP,
                -TAG_MAX_STRAFE, TAG_MAX_STRAFE);
        if (!freshDetection) {
            drive *= 0.35;
            turnRight *= 0.35;
            strafeRight *= 0.35;
        }
        setMecanum(drive, strafeRight, turnRight, TAG_MAX_WHEEL_POWER);
        telemetry.addData("AprilTag", "TRACKING %s", lockedClusterName);
        telemetry.addData("Tag X/Y", "%.3f / %.3f m", tagX, tagY);
        telemetry.addData("Tag Range", "%.3f (target %.3f)", tagRange, TAG_TARGET_RANGE_M);
        telemetry.addData("Tag Bearing", "%.2f (target %.2f)", tagBearing, TAG_TARGET_BEARING_DEG);
        telemetry.addData("Tag Yaw", "%.2f (target %.2f)", tagYaw, TAG_TARGET_YAW_DEG);
    }

    private AprilTagClusterDetection findTargetCluster() {
        List<AprilTagDetection> detections = aprilTag.getDetections();
        AprilTagClusterDetection best = null;
        double bestRange = Double.MAX_VALUE;
        for (AprilTagDetection d : detections) {
            if (!(d instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            if (c.metadata == null || c.ftcPose == null) continue;
            double range = c.ftcPose.range;
            if (!Double.isFinite(range) || range < TAG_MIN_RANGE_M ||
                    range > TAG_MAX_RANGE_M || Math.abs(c.ftcPose.roll) >= 90.0) continue;
            if (tagLocked && lockedClusterName != null &&
                    !lockedClusterName.equals(c.metadata.shortName)) continue;
            if (range < bestRange) {
                bestRange = range;
                best = c;
            }
        }
        return best;
    }

    private void resetAprilTagTracking() {
        tagLocked = false;
        tagFilterInitialized = false;
        tagConsecutiveFrames = 0;
        candidateClusterName = null;
        lockedClusterName = null;
        lastTagSeenTime = -100.0;
    }

    // ============================================================
    // MECHANISMS
    // ============================================================
    private void updateIntake() {
        double power = gamepad1.left_trigger > TRIGGER_DEADZONE ? 1.0 : 0.0;
        intake.setPower(power);
        telemetry.addData("Intake", "%.0f%%", power * 100.0);
    }

    private void updateShooter() {
        double trigger = gamepad1.right_trigger;
        double rpm;
        if (aprilTagShotMode) {
            rpm = trigger > TRIGGER_DEADZONE ? APRILTAG_SHOOTER_RPM : 0.0;
        } else {
            double adjusted = trigger < TRIGGER_DEADZONE ? 0.0 :
                    (trigger - TRIGGER_DEADZONE) / (1.0 - TRIGGER_DEADZONE);
            rpm = adjusted * SHOOTER_MAX_RPM;
        }
        shooter.setVelocity((rpm / 60.0) * SHOOTER_TICKS_PER_REV);
        double actual = Math.abs(shooter.getVelocity()) * 60.0 / SHOOTER_TICKS_PER_REV;
        telemetry.addData("Shooter mode", aprilTagShotMode ? "3700-RPM SHOT MODE" : "ANALOG R2");
        telemetry.addData("Shooter RPM", "target %.0f / actual %.0f", rpm, actual);
    }

    private void updateServo0() {
        servo0.setPosition(gamepad1.y ? SERVO0_PRESSED : SERVO0_REST);
        telemetry.addData("Servo0 (Triangle)", gamepad1.y ? "ACTUATED" : "REST");
    }

    private void updateServo10() {
        servo10.setPosition(gamepad1.b ? SERVO10_PRESSED : SERVO10_REST);
        telemetry.addData("Servo10 (Circle)", gamepad1.b ? "ACTUATED" : "REST");
    }

    // ============================================================
    // INITIALIZATION AND MECANUM UTILITIES
    // ============================================================
    private DcMotor initDriveMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(direction);
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    private void configurePinpoint() {
        // IMPORTANT: the two physical pods are plugged into opposite Pinpoint
        // encoder ports. The Pinpoint's own fused X/Y position cannot apply
        // the correct kinematics in this situation. We therefore read raw
        // encoder ticks and IMU heading, and handle the REAL pod offsets in
        // updateCorrectedOdometry(). Set firmware offsets to zero because we
        // deliberately never use its internally fused X/Y position.
        pinpoint.setOffsets(0.0, 0.0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        // Raw getEncoderX()/getEncoderY() counts are NOT altered by these
        // firmware encoder-direction flags; we handle signs ourselves.
        pinpoint.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        // Keep robot still while IMU resets.
        pinpoint.resetPosAndIMU();
        sleep(300);
    }

    private void initAprilTag() {
        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                .build();
        aprilTag.setDecimation(2);
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CAMERA_NAME))
                .setCameraResolution(new Size(640, 480))
                .addProcessor(aprilTag)
                .build();
    }

    /** Inputs are robot-forward, robot-right, clockwise-right. */
    private void setMecanum(double drive, double right, double turnRight, double maximum) {
        double fl = drive + right + turnRight;
        double bl = drive - right + turnRight;
        double fr = drive - right - turnRight;
        double br = drive + right - turnRight;
        double max = Math.max(Math.max(Math.abs(fl), Math.abs(bl)),
                Math.max(Math.abs(fr), Math.abs(br)));
        if (max > maximum) {
            double scale = maximum / max;
            fl *= scale; bl *= scale; fr *= scale; br *= scale;
        }
        frontLeft.setPower(fl);
        backLeft.setPower(bl);
        frontRight.setPower(fr);
        backRight.setPower(br);
    }

    private void stopDrive() {
        frontLeft.setPower(0.0);
        backLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backRight.setPower(0.0);
        resetHoldSlew();
    }

    private void stopAllMotors() {
        stopDrive();
        intake.setPower(0.0);
        shooter.setVelocity(0.0);
        shooter.setPower(0.0);
    }

    private static double applyDeadzone(double value, double deadzone) {
        if (Math.abs(value) < deadzone) return 0.0;
        return Math.signum(value) * (Math.abs(value) - deadzone) / (1.0 - deadzone);
    }

    private static double normalizeDegrees(double degrees) {
        while (degrees > 180.0) degrees -= 360.0;
        while (degrees < -180.0) degrees += 360.0;
        return degrees;
    }

    private static double normalizeRadians(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }

    private static double blend(double oldValue, double newValue, double alpha) {
        return oldValue + alpha * (newValue - oldValue);
    }

    private static double blendAngle(double oldDeg, double newDeg, double alpha) {
        return normalizeDegrees(oldDeg + alpha * normalizeDegrees(newDeg - oldDeg));
    }
}
