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
 * Manual: left stick = forward/strafe, right stick X = turn.
 * Normal drive = 80%; L1 = hold-to-reverse intake (no precision mode).
 * L2 = intake forward; L1 held = intake REVERSE (overrides L2).
 * R1 and R2 select the two fixed shooter speeds.
 * Both R1 and R2 together = shooter stopped (no ambiguous command).
 * While the shooter is commanded ON, manual turning is 60% as sensitive.
 * Triangle = servo0 (~50 degrees). Circle = reversed servo10 (~90 degrees).
 * D-pad Up deploys servo1 to ~170 degrees REVERSE and keeps it deployed.
 * D-pad Down returns servo1 to its resting position.
 * D-pad LEFT (tap) = strafe 0.23 m RIGHT at 60% using drive encoders.
 * D-pad RIGHT (tap) = strafe 0.23 m LEFT at 60% using drive encoders.
 * Manual sticks or Square cancel the shift immediately; 3 s timeout.
 * These moves do not require Pinpoint hold to be enabled.
 * Create button toggles Pinpoint position hold ON/OFF (default OFF).
 * Hold Square = AprilTag HIVE alignment (releasing restores manual/hold).
 * When hold is enabled and sticks are neutral, Pinpoint holds position.
 *
 * ODOMETRY WIRING WORKAROUND: The physical forward pod is connected to the
 * Pinpoint Y input, and the lateral pod is connected to Pinpoint X.
 * This OpMode reconstructs odometry from raw encoder ticks and IMU heading,
 * swaps those two channels in software, and compensates for pod locations.
 * Position hold is optionally enabled, capped at 40% power, with velocity damping,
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
    // Applied to the rotation stick ONLY while R1 XOR R2 runs the shooter.
    // Translation remains unchanged; precision driving is not used.
    private static final double SHOOTER_TURN_MULTIPLIER = 0.60;
    private static final double INTAKE_FORWARD_POWER = 1.00;
    private static final double INTAKE_REVERSE_POWER = 1.00;
    private static final double STRAFE_CORRECTION = 1.10;
    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_DEADZONE = 0.05;
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    // R1 and R2 are independent shooter options; neither is a throttle.
    private static final double SHOOTER_R1_RPM = 4250.0;
    private static final double SHOOTER_R2_RPM = 3825.0;
    private static final double SERVO0_REST = 0.0;
    private static final double SERVO0_PRESSED = 50.0 / 180.0;

    // SERVO1 ARM - reverse direction is set during initialization.
    // D-pad Up deploys to the tested ~170-degree position; D-pad Down retracts.
    // 170/180 assumes a 180-degree positional servo, as in your working code.
    private static final double SERVO1_REST = 0.0;
    private static final double SERVO1_DEPLOYED = 170.0 / 180.0;
    private static final double SERVO10_REST = 0.0;
    private static final double SERVO10_PRESSED = 90.0 / 180.0;

    // ============================================================
    // ONE-TAP D-PAD STRAFE — DRIVE MOTOR ENCODERS (NO PINPOINT REQUIRED)
    // ============================================================
    // Intentionally reversed button mapping, as requested:
    // LEFT button = move RIGHT, RIGHT button = move LEFT.
    // Uses the same strafe encoder conversion as working DynamicAuto.
    private static final double DPAD_SHIFT_DISTANCE_M = 0.23;
    private static final double DPAD_SHIFT_POWER = 0.60;
    private static final double DPAD_SHIFT_TIMEOUT_SEC = 3.0;
    private static final int DPAD_SHIFT_TOLERANCE_TICKS = 25;
    private static final double DRIVE_TICKS_PER_WHEEL_REV = 537.7;
    private static final double DRIVE_WHEEL_DIAMETER_M = 0.104;
    private static final double DPAD_STRAFE_ENCODER_MULTIPLIER = 1.10;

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

    // Actual hold enable is a runtime toggle, OFF at the start of each TeleOp.
    // It uses the DualSense CREATE button (gamepad1.share).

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

    // TeleOp states: all default OFF / resting for every run.
    private boolean positionHoldEnabled = false;
    private boolean createWasHeld = false;

    // A D-pad press initiates a single nonblocking encoder movement.
    // The mechanisms and telemetry continue updating while it runs.
    private boolean dpadLeftWasHeld = false;
    private boolean dpadRightWasHeld = false;
    private boolean dpadShiftActive = false;
    private double dpadShiftStartTime = 0.0;
    private String dpadShiftDirection = "";
    private final int[] dpadShiftTargets = new int[4];
    private boolean servo1Deployed = false;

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
        servo1.setDirection(Servo.Direction.REVERSE); // confirmed reverse arm direction
        servo1.setPosition(SERVO1_REST);

        servo10 = hardwareMap.get(Servo.class, SERVO10_NAME);
        servo10.setDirection(Servo.Direction.REVERSE); // opposite direction, as requested
        servo10.setPosition(SERVO10_REST);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, ODOMETRY_NAME);
        configurePinpoint();
        initAprilTag();

        telemetry.addLine("FULL TELEOP READY");
        telemetry.addLine("Left stick drive/strafe; right stick turn; normal drive 80%");
        telemetry.addLine("L2 = intake FORWARD; L1 = intake REVERSE (priority)");
        telemetry.addLine("R1 ONLY = 4250 RPM; R2 ONLY = 3825 RPM");
        telemetry.addLine("Shooter running = 60% manual turn sensitivity");
        telemetry.addLine("Both R1 + R2 = shooter OFF");
        telemetry.addLine("Triangle servo0; Circle servo10");
        telemetry.addLine("D-pad Up = deploy servo1; Down = retract servo1");
        telemetry.addLine("Tap D-pad LEFT = 23 cm RIGHT at 60% power");
        telemetry.addLine("Tap D-pad RIGHT = 23 cm LEFT at 60% power");
        telemetry.addLine("Move joystick or hold Square to cancel a shift");
        telemetry.addLine("CREATE button = toggle odometry hold (starts OFF)");
        telemetry.addLine("Hold Square = HIVE align");
        telemetry.addLine("Pinpoint pods physically SWAPPED on X/Y sockets");
        telemetry.addLine("Software odometry swaps raw X and Y counts");
        telemetry.addData("Physical offsets (mm)", "forward pod right %.0f / lateral pod back %.0f",
                FORWARD_POD_RIGHT_M * 1000.0, STRAFE_POD_BEHIND_M * 1000.0);
        telemetry.addData("Position Hold", "OFF (CREATE to enable)");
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

                telemetry.addData("Position Hold", positionHoldEnabled ? "ON (max 40%%)" : "OFF");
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
    // DRIVE PRIORITY: SQUARE > MANUAL > OPTIONAL POSITION HOLD
    // ============================================================
    private void updateDriveControl() {
        // One-shot button edges. Holding a D-pad direction cannot repeat a move.
        boolean leftPressed = gamepad1.dpad_left && !dpadLeftWasHeld;
        boolean rightPressed = gamepad1.dpad_right && !dpadRightWasHeld;
        dpadLeftWasHeld = gamepad1.dpad_left;
        dpadRightWasHeld = gamepad1.dpad_right;

        // Detect ONLY a NEW CREATE button press. Holding cannot toggle repeatedly.
        boolean createHeld = gamepad1.share;
        if (createHeld && !createWasHeld) {
            if (dpadShiftActive) finishDpadShift("CANCELLED: CREATE");
            positionHoldEnabled = !positionHoldEnabled;
            resetPositionHold();
            stopDrive();
        }
        createWasHeld = createHeld;

        boolean squareHeld = gamepad1.x;
        boolean sticksMoving =
                Math.abs(gamepad1.left_stick_x) > STICK_DEADZONE ||
                        Math.abs(gamepad1.left_stick_y) > STICK_DEADZONE ||
                        Math.abs(gamepad1.right_stick_x) > STICK_DEADZONE;

        if (squareHeld) {
            if (dpadShiftActive) finishDpadShift("CANCELLED: SQUARE");
            // Vision alignment is independent from the odometry hold toggle.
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
            // Manual stick input immediately cancels a D-pad move and hold.
            if (dpadShiftActive) finishDpadShift("CANCELLED: MANUAL");
            divergenceEvents = 0;
            divergenceHistoryStart = -1.0;
            resetPositionHold();
            runManualDrive();
            return;
        }

        // Don't let position hold override an active encoder strafe.
        if (dpadShiftActive) {
            updateDpadShift();
            return;
        }

        // Exactly one fresh arrow press starts the requested opposite strafe.
        if (leftPressed != rightPressed) {
            // Left arrow -> RIGHT (+); Right arrow -> LEFT (-).
            startDpadShift(leftPressed ? +1.0 : -1.0);
            return;
        }

        if (positionHoldEnabled) {
            // Capture a new hold position after the shift finishes and settles.
            runOdometryHold();
        } else {
            stopDrive();
            telemetry.addData("Drive", "IDLE - odometry hold OFF");
        }
    }

    // ============================================================
    // D-PAD LATERAL MOVEMENT (MOTOR ENCODERS; DOES NOT BLOCK TELEOP)
    // ============================================================
    private void startDpadShift(double rightSign) {
        resetPositionHold(); // Position hold must not fight this move.
        stopDrive();

        // Convert a robot-relative movement to signed wheel encoder targets.
        double metersRight = rightSign * DPAD_SHIFT_DISTANCE_M;
        int ticks = (int) Math.round(metersRight
                * DPAD_STRAFE_ENCODER_MULTIPLIER
                / (Math.PI * DRIVE_WHEEL_DIAMETER_M)
                * DRIVE_TICKS_PER_WHEEL_REV);

        DcMotor[] motors = {frontLeft, backLeft, frontRight, backRight};
        // Matches the working DynamicAuto: positive strafe = right.
        int[] deltas = {+ticks, -ticks, -ticks, +ticks};
        for (int i = 0; i < motors.length; i++) {
            dpadShiftTargets[i] = motors[i].getCurrentPosition() + deltas[i];
            motors[i].setTargetPosition(dpadShiftTargets[i]);
        }
        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setPower(DPAD_SHIFT_POWER);
        }

        dpadShiftActive = true;
        dpadShiftStartTime = runtime.seconds();
        dpadShiftDirection = rightSign > 0 ? "RIGHT" : "LEFT";
        telemetry.addData("D-pad shift", "MOVING %s %.2f m at %.0f%%",
                dpadShiftDirection, DPAD_SHIFT_DISTANCE_M, DPAD_SHIFT_POWER * 100.0);
    }

    private void updateDpadShift() {
        DcMotor[] motors = {frontLeft, backLeft, frontRight, backRight};
        boolean reached = true;
        for (int i = 0; i < motors.length; i++) {
            if (Math.abs(dpadShiftTargets[i] - motors[i].getCurrentPosition())
                    > DPAD_SHIFT_TOLERANCE_TICKS) {
                reached = false;
            }
        }

        if (reached) {
            finishDpadShift("COMPLETE");
        } else if (runtime.seconds() - dpadShiftStartTime >= DPAD_SHIFT_TIMEOUT_SEC) {
            finishDpadShift("TIMEOUT - STOPPED");
        } else {
            telemetry.addData("D-pad shift", "%s %.2f m: RUNNING (%.1f sec)",
                    dpadShiftDirection, DPAD_SHIFT_DISTANCE_M,
                    runtime.seconds() - dpadShiftStartTime);
        }
    }

    private void finishDpadShift(String reason) {
        if (!dpadShiftActive) return;
        // Stop BEFORE changing motor mode. Manual mecanum needs RUN_USING_ENCODER.
        stopDrive();
        DcMotor[] motors = {frontLeft, backLeft, frontRight, backRight};
        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        dpadShiftActive = false;
        resetPositionHold();
        telemetry.addData("D-pad shift", "%s: %s", dpadShiftDirection, reason);
        dpadShiftDirection = "";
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

        // The shooter is ON only when exactly one of R1/R2 is pressed.
        // Reduce ONLY turning while it is running; don't slow translation.
        boolean r1Held = gamepad1.right_bumper;
        boolean r2Held = gamepad1.right_trigger > TRIGGER_DEADZONE;
        boolean shooterRunning = r1Held != r2Held;
        if (shooterRunning) {
            turnRight *= SHOOTER_TURN_MULTIPLIER;
        }

        setMecanum(drive, right, turnRight, NORMAL_SPEED);
        telemetry.addData("Drive", "MANUAL NORMAL");
        telemetry.addData("Turn sensitivity", shooterRunning ? "60% (SHOOTER ON)" : "100%");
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

        boolean positionGood = distanceError <= HOLD_POSITION_TOLERANCE_M;
        boolean headingGood = Math.abs(headingError) <= HOLD_HEADING_TOLERANCE_DEG;
        boolean velocityGood = Math.hypot(vx, vy) <= HOLD_STOP_SPEED_MPS &&
                Math.abs(vHeading) <= HOLD_STOP_TURN_DPS;
        if (positionGood && headingGood && velocityGood) {
            divergenceCheckStart = -1.0;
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
        // PS5 L1 is hold-to-reverse, for ejecting game pieces or freeing jams.
        // Reverse has priority if L1 and L2 are held simultaneously.
        boolean reverseHeld = gamepad1.left_bumper;
        boolean forwardHeld = gamepad1.left_trigger > TRIGGER_DEADZONE;

        if (reverseHeld) {
            intake.setPower(-INTAKE_REVERSE_POWER);
            telemetry.addData("Intake", "REVERSE %.0f%% (L1)",
                    INTAKE_REVERSE_POWER * 100.0);
        } else if (forwardHeld) {
            intake.setPower(INTAKE_FORWARD_POWER);
            telemetry.addData("Intake", "FORWARD %.0f%% (L2)",
                    INTAKE_FORWARD_POWER * 100.0);
        } else {
            intake.setPower(0.0);
            telemetry.addData("Intake", "OFF");
        }
    }

    private void updateShooter() {
        // Two mutually exclusive fixed-speed modes, never a proportional trigger.
        boolean r1Held = gamepad1.right_bumper;
        boolean r2Held = gamepad1.right_trigger > TRIGGER_DEADZONE;

        double commandedRPM;
        String mode;
        if (r1Held && !r2Held) {
            commandedRPM = SHOOTER_R1_RPM;  // 4250 RPM
            mode = "R1 ONLY";
        } else if (r2Held && !r1Held) {
            commandedRPM = SHOOTER_R2_RPM;  // 3825 RPM
            mode = "R2 ONLY";
        } else {
            // Neither, or both simultaneously: stop the shooter.
            commandedRPM = 0.0;
            mode = r1Held ? "BOTH HELD - OFF" : "OFF";
        }

        shooter.setVelocity(commandedRPM * SHOOTER_TICKS_PER_REV / 60.0);
        double actualRPM = Math.abs(shooter.getVelocity()) * 60.0 / SHOOTER_TICKS_PER_REV;
        telemetry.addData("Shooter mode", mode);
        telemetry.addData("Shooter RPM", "target %.0f / actual %.0f", commandedRPM, actualRPM);
    }

    private void updateServo0() {
        servo0.setPosition(gamepad1.y ? SERVO0_PRESSED : SERVO0_REST);
        telemetry.addData("Servo0 (Triangle)", gamepad1.y ? "ACTUATED" : "REST");
    }

    private void updateServo1() {
        // D-pad Down wins if both directions happen to be pressed.
        // Releasing a D-pad button does NOT change the stored arm position.
        if (gamepad1.dpad_down) {
            servo1Deployed = false;
        } else if (gamepad1.dpad_up) {
            servo1Deployed = true;
        }
        servo1.setPosition(servo1Deployed ? SERVO1_DEPLOYED : SERVO1_REST);
        telemetry.addData("Servo1 arm", servo1Deployed
                ? "DEPLOYED - 170 deg REVERSE" : "REST");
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
        if (dpadShiftActive) {
            finishDpadShift("STOPPED");
        }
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
