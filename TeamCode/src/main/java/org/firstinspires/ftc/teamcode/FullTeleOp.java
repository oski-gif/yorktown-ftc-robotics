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
 * L2 = intake; hold R2 = 3750 RPM shooter (R1 boosts target to 4200 RPM).
 * Triangle = servo0 (~50 degrees). Circle = reversed servo10 (~90 degrees).
 * D-pad Up = servo1 (~10-degree test movement while held).
 * D-pad Left/Right = one-tap, 0.23 m relative lateral movement using odometry.
 * Hold Square = AprilTag HIVE alignment (releasing restores manual/hold).
 * At neutral sticks, Pinpoint position hold engages after the robot settles.
 *
 * ODOMETRY WIRING WORKAROUND: The physical forward pod is connected to the
 * Pinpoint Y input, and the lateral pod is connected to Pinpoint X.
 * This OpMode reconstructs odometry from raw encoder ticks and IMU heading,
 * swaps those two channels in software, and compensates for pod locations.
 * Position hold is enabled, capped at 40% power, with velocity damping,
 * soft re-anchoring after large pushes, and a separate runaway stop.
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
    private static final String SERVO1_NAME = "servo1";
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
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    // Default shooter preset is active immediately; R2 must still be held to spin.
    private static final double SHOOTER_DEFAULT_RPM = 3750.0;
    private static final double SHOOTER_R1_RPM = 4200.0;
    private static final double SERVO0_REST = 0.0;
    private static final double SERVO0_PRESSED = 50.0 / 180.0;

    // SERVO1 TEST SETTINGS - tune direction and travel after the first check.
    // 10/180 is an approximate 10-degree movement for a 180-degree servo.
    private static final double SERVO1_REST = 0.0;
    private static final double SERVO1_PRESSED = SERVO1_REST + 170.0 / 180.0;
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
    // POSITION HOLD - TUNING (SOFT RECOVERY + GENTLE POWER RAMP)
    // ============================================================
    // 40% is a HARD LIMIT on the commanded wheel power, not a minimum.
    // At small errors the proportional/derivative controller uses less.
    private static final double HOLD_TRANSLATION_KP = 2.2;   // power/meter
    private static final double HOLD_TRANSLATION_KD = 0.42;  // power/(meter/sec)
    private static final double HOLD_HEADING_KP = 0.015;     // power/degree
    private static final double HOLD_HEADING_KD = 0.003;     // power/(degree/sec)
    private static final double HOLD_MAX_TRANSLATION = 0.34;
    private static final double HOLD_MAX_TURN = 0.20;
    private static final double HOLD_MAX_WHEEL_POWER = 0.40;
    // Maximum increase/decrease in wheel command each ~20 ms control loop.
    private static final double HOLD_SLEW_PER_LOOP = 0.014;

    // Small changes are treated as noise. A small velocity must also be reached
    // before hold reports that the robot is fully settled.
    private static final double HOLD_POSITION_TOLERANCE_M = 0.035;
    private static final double HOLD_HEADING_TOLERANCE_DEG = 3.0;
    private static final double HOLD_STOP_SPEED_MPS = 0.035;
    private static final double HOLD_STOP_TURN_DPS = 4.0;
    private static final double HOLD_SETTLE_SECONDS = 0.40;
    private static final double HOLD_CAPTURE_MAX_SPEED_MPS = 0.045;
    private static final double HOLD_CAPTURE_MAX_TURN_DPS = 5.0;

    // ============================================================
    // D-PAD ODOMETRY STRAFE - ADJUST DISTANCE HERE
    // ============================================================
    // One NEW D-pad Left/Right press moves 0.23 m to that side relative
    // to the ROBOT'S heading at the moment of the press (not field axes).
    // A held button cannot repeatedly queue movements.
    private static final double DPAD_STRAFE_DISTANCE_M = 0.23;
    // Tighter than ordinary 3.5 cm position hold for repeatable moves.
    private static final double DPAD_STRAFE_TOLERANCE_M = 0.020;
    // End a blocked/unachievable movement rather than driving indefinitely.
    private static final double DPAD_STRAFE_TIMEOUT_SEC = 3.0;

    // Large manual pushes are NOT treated as permanent faults. Rather than
    // chasing the old position across the field, stop and re-anchor after
    // the robot becomes stationary. (The new goal is the stopped position.)
    private static final double HOLD_MAX_RECOVERY_DISTANCE_M = 0.35;
    private static final double HOLD_MAX_RECOVERY_HEADING_DEG = 35.0;

    // A sudden unexplained growth in error causes a SOFT pause and re-anchor.
    // Only repeated divergence events cause a protective lockout, reset by
    // touching either drive stick. This avoids lockouts from ordinary pushes.
    private static final double HOLD_DIVERGENCE_START_M = 0.10;
    private static final double HOLD_DIVERGENCE_WINDOW_SECONDS = 1.25;
    private static final double HOLD_DIVERGENCE_GROWTH_M = 0.10;
    private static final double HOLD_DIVERGENCE_HISTORY_SECONDS = 8.0;
    private static final int HOLD_DIVERGENCE_EVENTS_TO_LOCK = 3;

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
    private Servo servo0, servo1, servo10;
    private GoBildaPinpointDriver pinpoint;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    private final ElapsedTime runtime = new ElapsedTime();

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

    // Edge detection for D-pad lateral commands (one move per press).
    private boolean dpadLeftWasHeld = false;
    private boolean dpadRightWasHeld = false;
    private boolean dpadStrafeActive = false;
    private double dpadStrafeStartTime = -1.0;
    private String dpadStrafeLabel = "";

    // Position-hold state (target is captured only after settling).
    private boolean holdTargetValid = false;
    private boolean holdFaultLatched = false;
    private double holdX, holdY, holdHeadingDeg;
    private double settleStart = -1.0;
    private double divergenceCheckStart = -1.0;
    private double divergenceCheckError = 0.0;
    private int divergenceEvents = 0;
    private double divergenceHistoryStart = -1.0;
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

        servo1 = hardwareMap.get(Servo.class, SERVO1_NAME);
        servo1.setDirection(Servo.Direction.REVERSE); // initial test direction
        servo1.setPosition(SERVO1_REST);

        servo10 = hardwareMap.get(Servo.class, SERVO10_NAME);
        servo10.setDirection(Servo.Direction.REVERSE); // opposite direction, as requested
        servo10.setPosition(SERVO10_REST);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, ODOMETRY_NAME);
        configurePinpoint();
        initAprilTag();

        telemetry.addLine("FULL TELEOP READY");
        telemetry.addLine("Left stick drive/strafe; right stick turn; L1 precision 50%");
        telemetry.addLine("L2 intake; R2 shooter: 3750 RPM; R1 boost: 4200 RPM");
        telemetry.addLine("Triangle servo0; Circle servo10; D-pad Up servo1 ~10 deg");
        telemetry.addLine("D-pad Left/Right = strafe 0.23 m (one move per press)");
        telemetry.addLine("Hold Square = HIVE align");
        telemetry.addLine("Pinpoint pods physically SWAPPED on X/Y sockets");
        telemetry.addLine("Software odometry swaps raw X and Y counts");
        telemetry.addData("Physical offsets (mm)", "forward pod right %.0f / lateral pod back %.0f",
                FORWARD_POD_RIGHT_M * 1000.0, STRAFE_POD_BEHIND_M * 1000.0);
        telemetry.addData("Position Hold", ENABLE_POSITION_HOLD ? "ENABLED - MAX 40%" : "DISABLED");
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
                updateServo1();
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
            servo1.setPosition(SERVO1_REST);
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
    // DRIVE PRIORITY: SQUARE > MANUAL > D-PAD MOVE > POSITION HOLD
    // ============================================================
    private void updateDriveControl() {
        boolean squareHeld = gamepad1.x;
        boolean sticksMoving =
                Math.abs(gamepad1.left_stick_x) > STICK_DEADZONE ||
                        Math.abs(gamepad1.left_stick_y) > STICK_DEADZONE ||
                        Math.abs(gamepad1.right_stick_x) > STICK_DEADZONE;

        // Trigger on the rising edge ONLY. Holding a D-pad direction cannot
        // continuously add more 23 cm segments.
        boolean leftPressed = gamepad1.dpad_left && !dpadLeftWasHeld;
        boolean rightPressed = gamepad1.dpad_right && !dpadRightWasHeld;
        dpadLeftWasHeld = gamepad1.dpad_left;
        dpadRightWasHeld = gamepad1.dpad_right;

        if (squareHeld) {
            resetPositionHold(); // also cancels an ongoing D-pad move
            runAprilTagAlignment();
            squareWasHeld = true;
            return;
        }
        if (squareWasHeld) {
            resetAprilTagTracking();
            resetPositionHold();
        }
        squareWasHeld = false;

        // Any real joystick command interrupts an in-progress 23 cm move.
        if (sticksMoving) {
            manualDriveSeen = true;
            divergenceEvents = 0;
            divergenceHistoryStart = -1.0;
            resetPositionHold();
            runManualDrive();
            return;
        }

        // Accept exactly one direction per loop. The target is always
        // 23 cm from the robot's CURRENT pose when the button is pressed.
        if (leftPressed != rightPressed) {
            if (ENABLE_POSITION_HOLD && correctedOdoReady) {
                startDpadStrafe(leftPressed ? +1.0 : -1.0);
            } else {
                stopDrive();
                telemetry.addData("D-pad strafe", "IGNORED: odometry not ready");
                return;
            }
        }

        if (ENABLE_POSITION_HOLD &&
                (!HOLD_REQUIRE_MANUAL_DRIVE_FIRST || manualDriveSeen)) {
            runOdometryHold();
        } else {
            stopDrive();
            telemetry.addData("Drive", "IDLE - use sticks once to arm hold");
        }
    }

    // ============================================================
    // RELATIVE 23 CM D-PAD LATERAL MOVEMENT
    // ============================================================
    private void startDpadStrafe(double leftSign) {
        // leftSign = +1 for LEFT; -1 for RIGHT.
        // Our field frame is X forward, Y left, heading positive CCW.
        // A robot-relative left vector is (-sin(heading), cos(heading)).
        if (!Double.isFinite(correctedX) || !Double.isFinite(correctedY) ||
                !Double.isFinite(correctedHeadingRad)) {
            stopDrive();
            telemetry.addData("D-pad strafe", "CANCELLED: invalid odometry");
            return;
        }

        resetPositionHold();  // clear previous hold goal and power ramp
        double lateralDistance = leftSign * DPAD_STRAFE_DISTANCE_M;
        double heading = correctedHeadingRad;

        holdX = correctedX - Math.sin(heading) * lateralDistance;
        holdY = correctedY + Math.cos(heading) * lateralDistance;
        holdHeadingDeg = Math.toDegrees(heading);
        holdTargetValid = true;

        // Permit D-pad shifts before the driver has moved the sticks once.
        manualDriveSeen = true;
        dpadStrafeActive = true;
        dpadStrafeStartTime = runtime.seconds();
        dpadStrafeLabel = leftSign > 0 ? "LEFT" : "RIGHT";
        telemetry.addData("D-pad strafe", "%s %.2f m: RUNNING",
                dpadStrafeLabel, DPAD_STRAFE_DISTANCE_M);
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
    // POSITION HOLD - DAMPED RECOVERY, SOFT RE-ANCHOR, FAULT CHECK
    // ============================================================
    private void runOdometryHold() {
        if (!correctedOdoReady) {
            // Temporary sensor interruption: stop immediately, then capture
            // a fresh target after localization is ready and settled again.
            stopDrive();
            resetPositionHold();
            telemetry.addData("Hold", "PAUSED: odometry not ready");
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
            resetPositionHold();
            telemetry.addData("Hold", "PAUSED: invalid sensor data");
            return;
        }

        if (holdFaultLatched) {
            stopDrive();
            telemetry.addData("Hold", "SAFETY STOP: moving away from target; move stick to reset");
            return;
        }

        // Discrete D-pad moves must not run indefinitely into an obstacle.
        // On timeout, stop and return to the normal settle/re-anchor behavior.
        if (dpadStrafeActive &&
                now - dpadStrafeStartTime > DPAD_STRAFE_TIMEOUT_SEC) {
            stopDrive();
            resetPositionHold();
            telemetry.addData("D-pad strafe", "STOPPED: timeout (%.1f sec)",
                    DPAD_STRAFE_TIMEOUT_SEC);
            return;
        }

        // Wait for the robot to come to rest after the driver releases the
        // sticks, before capturing the stationary position to defend.
        if (!holdTargetValid) {
            double speed = Math.hypot(vx, vy);
            if (speed > HOLD_CAPTURE_MAX_SPEED_MPS ||
                    Math.abs(vHeading) > HOLD_CAPTURE_MAX_TURN_DPS) {
                settleStart = -1.0;
                stopDrive();
                telemetry.addData("Hold", "WAITING FOR ROBOT TO SETTLE");
                return;
            }
            if (settleStart < 0.0) settleStart = now;
            if (now - settleStart < HOLD_SETTLE_SECONDS) {
                stopDrive();
                telemetry.addData("Hold", "SETTLING before capture");
                return;
            }
            holdX = x;
            holdY = y;
            holdHeadingDeg = hdg;
            holdTargetValid = true;
            divergenceCheckStart = -1.0;
            stopDrive();
            telemetry.addData("Hold", "POSITION CAPTURED");
            return;
        }

        double errorX = holdX - x;  // field frame: forward
        double errorY = holdY - y;  // field frame: left
        double headingError = normalizeDegrees(holdHeadingDeg - hdg);
        double distanceError = Math.hypot(errorX, errorY);

        // Someone pushed the robot far away. DO NOT chase the old target and
        // DO NOT permanently lock out position hold. Allow the robot to settle
        // and automatically capture the new location instead.
        if (distanceError > HOLD_MAX_RECOVERY_DISTANCE_M ||
                Math.abs(headingError) > HOLD_MAX_RECOVERY_HEADING_DEG) {
            stopDrive();
            resetPositionHold();
            telemetry.addData("Hold", "LARGE PUSH: stopped; re-anchoring when settled");
            telemetry.addData("Hold displacement", "%.3f m / %.1f deg",
                    distanceError, headingError);
            return;
        }

        double positionTolerance = dpadStrafeActive
                ? DPAD_STRAFE_TOLERANCE_M : HOLD_POSITION_TOLERANCE_M;
        boolean positionGood = distanceError <= positionTolerance;
        boolean headingGood = Math.abs(headingError) <= HOLD_HEADING_TOLERANCE_DEG;
        boolean velocityGood = Math.hypot(vx, vy) <= HOLD_STOP_SPEED_MPS &&
                Math.abs(vHeading) <= HOLD_STOP_TURN_DPS;
        if (positionGood && headingGood && velocityGood) {
            divergenceCheckStart = -1.0;
            if (dpadStrafeActive) {
                String completedDirection = dpadStrafeLabel;
                dpadStrafeActive = false;
                dpadStrafeStartTime = -1.0;
                dpadStrafeLabel = "";
                telemetry.addData("D-pad strafe", "%s: COMPLETE (within %.0f mm)",
                        completedDirection, DPAD_STRAFE_TOLERANCE_M * 1000.0);
            }
            stopDrive();
            telemetry.addData("Hold", "HOLDING - IN TOLERANCE");
            return;
        }

        // Only treat sustained, substantial growth as a sign of bad feedback.
        // No fixed 2.5-second timeout: slow but correct recoveries continue.
        if (distanceError < HOLD_DIVERGENCE_START_M) {
            divergenceCheckStart = -1.0;
        } else if (divergenceCheckStart < 0.0) {
            divergenceCheckStart = now;
            divergenceCheckError = distanceError;
        } else if (now - divergenceCheckStart >= HOLD_DIVERGENCE_WINDOW_SECONDS) {
            if (distanceError > divergenceCheckError + HOLD_DIVERGENCE_GROWTH_M) {
                if (divergenceHistoryStart < 0.0 ||
                        now - divergenceHistoryStart > HOLD_DIVERGENCE_HISTORY_SECONDS) {
                    divergenceHistoryStart = now;
                    divergenceEvents = 0;
                }
                divergenceEvents++;
                stopDrive();
                if (divergenceEvents >= HOLD_DIVERGENCE_EVENTS_TO_LOCK) {
                    holdFaultLatched = true;
                    telemetry.addData("Hold", "SAFETY STOP: repeated divergence; move stick to reset");
                } else {
                    // A single forceful push is NOT a permanent fault.
                    resetPositionHold();
                    telemetry.addData("Hold", "PAUSED after unexpected motion; re-anchoring");
                }
                return;
            }
            // Reassess on a fresh window so a slowly converging correction
            // does not get incorrectly latched as a fault.
            divergenceCheckStart = now;
            divergenceCheckError = distanceError;
        }

        // Convert error and velocity from FIELD to ROBOT axes. These signs
        // must agree with the working manual mecanum drive directions.
        double rad = Math.toRadians(hdg);
        double cos = Math.cos(rad);
        double sin = Math.sin(rad);
        double forwardError = errorX * cos + errorY * sin;
        double rightError = errorX * sin - errorY * cos;
        double forwardVelocity = vx * cos + vy * sin;
        double rightVelocity = vx * sin - vy * cos;

        double drive = Range.clip(
                HOLD_TRANSLATION_KP * forwardError - HOLD_TRANSLATION_KD * forwardVelocity,
                -HOLD_MAX_TRANSLATION, HOLD_MAX_TRANSLATION);
        double strafeRight = Range.clip(
                HOLD_TRANSLATION_KP * rightError - HOLD_TRANSLATION_KD * rightVelocity,
                -HOLD_MAX_TRANSLATION, HOLD_MAX_TRANSLATION);
        // IMU positive heading is CCW; mixer turnRight is clockwise positive.
        double turnRight = Range.clip(
                -HOLD_HEADING_KP * headingError + HOLD_HEADING_KD * vHeading,
                -HOLD_MAX_TURN, HOLD_MAX_TURN);

        // Suppress proportional buzzing inside the tolerance, but still
        // damp remaining motion before declaring the robot settled.
        if (positionGood) {
            drive = Range.clip(-HOLD_TRANSLATION_KD * forwardVelocity,
                    -HOLD_MAX_TRANSLATION, HOLD_MAX_TRANSLATION);
            strafeRight = Range.clip(-HOLD_TRANSLATION_KD * rightVelocity,
                    -HOLD_MAX_TRANSLATION, HOLD_MAX_TRANSLATION);
        }
        if (headingGood) {
            turnRight = Range.clip(HOLD_HEADING_KD * vHeading,
                    -HOLD_MAX_TURN, HOLD_MAX_TURN);
        }

        setHoldMecanum(drive, strafeRight, turnRight);
        if (dpadStrafeActive) {
            telemetry.addData("D-pad strafe", "%s %.2f m (remaining %.3f m)",
                    dpadStrafeLabel, DPAD_STRAFE_DISTANCE_M, distanceError);
        }
        telemetry.addData("Hold", "CORRECTING (wheel limit 40%%)");
        telemetry.addData("Hold error", "%.3f m / %.1f deg", distanceError, headingError);
        telemetry.addData("Hold command", "F %.3f R %.3f T %.3f",
                drive, strafeRight, turnRight);
    }

    private void resetPositionHold() {
        holdTargetValid = false;
        holdFaultLatched = false;
        settleStart = -1.0;
        divergenceCheckStart = -1.0;
        dpadStrafeActive = false;
        dpadStrafeStartTime = -1.0;
        dpadStrafeLabel = "";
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
        // Ramp up gradually; 40% is reached only for sufficiently large errors.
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
        // R1 changes the shooter preset while HELD. Square does not change it.
        double selectedRPM = gamepad1.right_bumper
                ? SHOOTER_R1_RPM : SHOOTER_DEFAULT_RPM;
        // R2 is an ON/OFF enable, not a proportional throttle.
        boolean shooterEnabled = gamepad1.right_trigger > TRIGGER_DEADZONE;
        double commandedRPM = shooterEnabled ? selectedRPM : 0.0;
        shooter.setVelocity(commandedRPM * SHOOTER_TICKS_PER_REV / 60.0);
        double actualRPM = Math.abs(shooter.getVelocity()) * 60.0 / SHOOTER_TICKS_PER_REV;
        telemetry.addData("Shooter preset", "%.0f RPM (%s)", selectedRPM,
                gamepad1.right_bumper ? "R1 BOOST" : "DEFAULT");
        telemetry.addData("Shooter R2", "%.2f (%s)", gamepad1.right_trigger,
                shooterEnabled ? "RUN" : "OFF");
        telemetry.addData("Shooter RPM", "target %.0f / actual %.0f", commandedRPM, actualRPM);
    }

    private void updateServo0() {
        servo0.setPosition(gamepad1.y ? SERVO0_PRESSED : SERVO0_REST);
        telemetry.addData("Servo0 (Triangle)", gamepad1.y ? "ACTUATED" : "REST");
    }

    private void updateServo1() {
        // PS5 D-pad Up: move servo1 ~10 degrees while held, return on release.
        boolean actuated = gamepad1.dpad_up;
        servo1.setPosition(actuated ? SERVO1_PRESSED : SERVO1_REST);
        telemetry.addData("Servo1 (D-pad Up)", actuated ? "TEST +10 DEG" : "REST");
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
