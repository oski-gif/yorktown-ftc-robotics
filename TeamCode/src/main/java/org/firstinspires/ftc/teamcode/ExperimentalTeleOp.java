package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Arrays;
import java.util.List;
import java.util.concurrent.TimeUnit;


/**
 * ExperimentalTeleOp - FTC SDK 12 (working FullTeleOp + teammate HiveAlign)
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
 * Hold Square = teammate's HiveAlign (camera + Pinpoint IMU heading).
 * In INIT: press Cross for BLUE, Circle for RED; unselected = ANY alliance.
 * When HIVE is searching/acquiring/waiting, joysticks can steer manually.
 * When HiveAlign is tracking, its commands control the drive (cap 28%).
 * Releasing Square restores normal manual/hold driving.
 * When hold is enabled and sticks are neutral, Pinpoint holds position.
 *
 * ODOMETRY WIRING WORKAROUND: The physical forward pod is connected to the
 * Pinpoint Y input, and the lateral pod is connected to Pinpoint X.
 * This OpMode reconstructs odometry from raw encoder ticks and IMU heading,
 * swaps those two channels in software, and compensates for pod locations.
 * Position hold is optionally enabled, capped at 40% power, with velocity damping,
 * soft re-anchoring after large pushes, and a separate runaway stop.
 */
@TeleOp(name = "Experimental TeleOp", group = "Experimental")
public class ExperimentalTeleOp extends LinearOpMode {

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
    // HARDWARE AND STATE
    // ============================================================
    private DcMotor frontLeft, backLeft, frontRight, backRight, intake;
    private DcMotorEx shooter;
    private Servo servo0, servo1, servo10;
    private GoBildaPinpointDriver pinpoint;
    private HiveAlign hive;  // teammate-owned vision/control logic; never accesses motors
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
        hive = new HiveAlign(hardwareMap, CAMERA_NAME);

        telemetry.addLine("EXPERIMENTAL TELEOP READY");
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
        telemetry.addLine("Hold Square = teammate HiveAlign (uses Pinpoint heading)");
        telemetry.addLine("INIT: Cross = BLUE alliance; Circle = RED alliance");
        telemetry.addLine("Pinpoint pods physically SWAPPED on X/Y sockets");
        telemetry.addLine("Software odometry swaps raw X and Y counts");
        telemetry.addData("Physical offsets (mm)", "forward pod right %.0f / lateral pod back %.0f",
                FORWARD_POD_RIGHT_M * 1000.0, STRAFE_POD_BEHIND_M * 1000.0);
        telemetry.addData("Position Hold", "OFF (CREATE to enable)");
        telemetry.update();

        // Alliance selection and the teammate's stationary HIVE Tuner readings
        // are available right here in INIT. None of the values computed below
        // are sent to motors until AFTER START and only while Square is held.
        // This eliminates the need for a separate HiveTuner.java to calibrate.
        boolean initSquareWasHeld = false;
        while (!isStarted() && !isStopRequested()) {
            hive.updateCameraSettings();
            hive.chooseAllianceFromGamepad(gamepad1);
            boolean initSquareHeld = gamepad1.x;
            if (initSquareHeld && !initSquareWasHeld) hive.reset();
            initSquareWasHeld = initSquareHeld;
            hive.update(); // CAMERA ONLY: safely updates tuner telemetry in INIT.

            telemetry.addLine("EXPERIMENTAL TELEOP - INIT / NO DRIVE MOTION");
            telemetry.addLine("Cross = BLUE | Circle = RED | Square = retarget HIVE");
            telemetry.addLine("After START: hold Square to drive HIVE alignment");
            telemetry.addLine("L1 = reverse intake | L2 = forward intake");
            hive.addSetupTelemetry(telemetry);
            hive.addTelemetry(telemetry);
            if (hive.hasLock()) {
                telemetry.addLine("--- Copy into HIVE TARGET constants if at shooting spot ---");
                telemetry.addData("TARGET_X_M", "%.3f", hive.getFilteredX());
                telemetry.addData("TARGET_Y_M", "%.3f", hive.getFilteredY());
                telemetry.addData("TARGET_YAW_DEG", "%.1f", hive.getFilteredYaw());
                telemetry.addLine("Sign check: pull back -> F+; turn CW -> Turn-; slide left -> R+");
            }
            hive.addVisibleHivesTelemetry(telemetry);
            telemetry.update();
            sleep(20);
        }
        waitForStart();
        if (isStopRequested()) {
            hive.close();
            return;
        }
        runtime.reset();

        try {
            while (opModeIsActive()) {
                // Use Pinpoint only as an encoder/IMU sensor source.
                // Its internally fused X/Y are wrong for swapped pod wiring.
                pinpoint.update();
                updateCorrectedOdometry();
                hive.updateCameraSettings();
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
            if (hive != null) hive.close();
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
            // Vision alignment is independent of the position-hold toggle.
            // HIVE expects IMU heading in degrees CCW; correctedHeadingRad
            // already comes from the Pinpoint IMU, not swapped pod axes.
            resetPositionHold();
            if (correctedOdoReady) {
                hive.update(Math.toDegrees(correctedHeadingRad));
                if (hive.isDriving()) {
                    // Only the experimental HIVE module commands the robot here.
                    // It cannot touch motors and caps wheel output at 28%.
                    setMecanum(hive.getDrive(), hive.getStrafeRight(),
                            hive.getTurnRight(), HiveAlign.MAX_WHEEL_POWER);
                } else if (sticksMoving) {
                    // Teammate's intended SEARCHING/ACQUIRING/WAITING behavior:
                    // driver may steer to bring a HIVE into the camera view.
                    runManualDrive();
                } else {
                    stopDrive();
                }
            } else {
                // No reliable heading: refuse camera-assisted motion.
                hive.reset();
                stopDrive();
                telemetry.addLine("HIVE PAUSED: Pinpoint heading unavailable");
            }
            hive.addTelemetry(telemetry);
            squareWasHeld = true;
            return;
        }
        if (squareWasHeld) {
            hive.reset(); // Fresh HIVE target on next Square press.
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
    // ============================================================
    // TEAMMATE'S HIVE ALIGNMENT SYSTEM (EMBEDDED HELPER)
    // ============================================================
    // This nested class replaces the need for a separate HiveAlign.java.
    // It NEVER sets motor power: ExperimentalTeleOp applies its commands.
    private static final class HiveAlign {

        enum Alliance { RED, BLUE, ANY }

        enum State {
            IDLE, SEARCHING, ACQUIRING, TRACKING, COASTING, WAITING, AT_TARGET
        }

        // Shooting pose: re-record with a stationary calibration test if needed.
        // As in the teammate's original file, TARGET_YAW_DEG is a placeholder.
        static final double TARGET_X_M = 0.188;
        static final double TARGET_Y_M = 1.604;
        static final double TARGET_YAW_DEG = 0.0;
        static final double TARGET_RANGE_M = Math.hypot(TARGET_X_M, TARGET_Y_M);
        static final double TARGET_BEARING_DEG =
                Math.toDegrees(Math.atan2(-TARGET_X_M, TARGET_Y_M));

        private static final double RANGE_KP = 0.80;
        private static final double BEARING_KP = 0.012;
        private static final double YAW_KP = 0.015;
        private static final double MAX_DRIVE = 0.22;
        private static final double MAX_STRAFE = 0.20;
        private static final double MAX_TURN = 0.16;
        static final double MAX_WHEEL_POWER = 0.28;
        private static final double YAW_SIGN = +1.0;

        private static final double RANGE_TOLERANCE_M = 0.025;
        private static final double BEARING_TOLERANCE_DEG = 1.5;
        private static final double YAW_TOLERANCE_DEG = 2.0;
        private static final double PARK_FRACTION = 0.5;
        private static final int FRAMES_TO_SETTLE = 5;
        private static final double RANGE_UNPARK_M = 0.06;
        private static final double BEARING_UNPARK_DEG = 3.5;
        private static final double YAW_UNPARK_DEG = 5.0;
        private static final double MAX_POWER_CHANGE_PER_SEC = 1.5;

        private static final int FRAMES_TO_LOCK = 3;
        private static final double FILTER_ALPHA = 0.40;
        private static final double MAX_RANGE_JUMP_M = 0.35;
        private static final double MAX_BEARING_JUMP_DEG = 12.0;
        private static final int JUMPS_BEFORE_RESEED = 3;
        private static final int YAW_MEDIAN_FRAMES = 5;
        private static final double FUSED_YAW_ALPHA = 0.15;
        private static final double YAW_FILTER_ALPHA = 0.25;
        private static final double YAW_GATE_DEG = 8.0;
        private static final int YAW_GATED_BEFORE_RESEED = 4;

        private static final double COAST_AFTER_SEC = 0.10;
        private static final double COAST_POWER_SCALE = 0.35;
        private static final double STOP_AFTER_SEC = 0.25;
        private static final double LOST_AFTER_SEC = 0.80;
        private static final double ACQUIRE_GAP_SEC = 0.25;
        private static final double MIN_RANGE_M = 0.40;
        private static final double MAX_RANGE_M = 3.00;

        private static final int CAMERA_WIDTH = 640;
        private static final int CAMERA_HEIGHT = 480;
        private static final float DECIMATION = 2.0f;
        private static final boolean USE_MANUAL_EXPOSURE = true;
        private static final long EXPOSURE_MS = 6;
        private static final int CAMERA_GAIN = 250;

        private final AprilTagProcessor aprilTag;
        private final VisionPortal visionPortal;
        private final ElapsedTime clock = new ElapsedTime();

        private Alliance alliance = Alliance.ANY;
        private int cameraStep = 0;
        private double cameraStepTime = 0.0;
        private String cameraStatus = "Starting camera";
        private State state = State.IDLE;
        private long lastFrameNanos = 0L;
        private String candidateName = null;
        private int candidateFrames = 0;
        private boolean locked = false;
        private String lockedName = null;
        private boolean filterReady = false;
        private int jumpCount = 0;
        private int settledFrames = 0;
        private boolean parked = false;
        private double lastSeenTime = -100.0;
        private double lastUpdateTime = -1.0;
        private int lastPercentFound = 0;

        // Timestamped Pinpoint headings correct for latency of camera frames.
        private static final int HEADING_HISTORY = 40;
        private final long[] headingTimes = new long[HEADING_HISTORY];
        private final double[] headingValues = new double[HEADING_HISTORY];
        private int headingNext = 0;
        private int headingCount = 0;
        private boolean usingHeading = false;
        private double headingNowDeg = 0.0;

        private double bearingSum = 0.0;
        private double yawSum = 0.0;
        private final double[] yawHistory = new double[YAW_MEDIAN_FRAMES];
        private int yawCount = 0;
        private int yawNext = 0;
        private int yawGatedCount = 0;
        private double lastRawYaw = 0.0;
        private double filteredX = 0.0;
        private double filteredY = 0.0;
        private double filteredRange = 0.0;
        private double filteredBearing = 0.0;
        private double filteredYaw = 0.0;
        private double rangeError = 0.0;
        private double bearingError = 0.0;
        private double yawError = 0.0;
        private double drive = 0.0;
        private double strafeRight = 0.0;
        private double turnRight = 0.0;

        HiveAlign(HardwareMap hardwareMap, String cameraName) {
            // Default SDK tag library provides this season's HIVE clusters.
            aprilTag = new AprilTagProcessor.Builder()
                    .setOutputUnits(DistanceUnit.METER, AngleUnit.DEGREES)
                    .build();
            aprilTag.setDecimation(DECIMATION);
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, cameraName))
                    .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                    .addProcessor(aprilTag)
                    .build();
        }

        void updateCameraSettings() {
            if (cameraStep >= 2) return;
            if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                cameraStatus = "Waiting for camera (" + visionPortal.getCameraState() + ")";
                return;
            }
            if (!USE_MANUAL_EXPOSURE) {
                cameraStatus = "Streaming, auto exposure";
                cameraStep = 2;
                return;
            }
            try {
                ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
                if (cameraStep == 0) {
                    if (exposure == null ||
                            !exposure.isModeSupported(ExposureControl.Mode.Manual)) {
                        cameraStatus = "Streaming, camera has no manual exposure";
                        cameraStep = 2;
                        return;
                    }
                    exposure.setMode(ExposureControl.Mode.Manual);
                    cameraStepTime = clock.seconds();
                    cameraStep = 1;
                    cameraStatus = "Setting exposure";
                    return;
                }
                if (clock.seconds() - cameraStepTime < 0.05) return;
                long minMs = exposure.getMinExposure(TimeUnit.MILLISECONDS);
                long maxMs = exposure.getMaxExposure(TimeUnit.MILLISECONDS);
                long exposureMs = Math.max(minMs, Math.min(maxMs, EXPOSURE_MS));
                exposure.setExposure(exposureMs, TimeUnit.MILLISECONDS);
                GainControl gain = visionPortal.getCameraControl(GainControl.class);
                if (gain != null) {
                    int gainValue = Range.clip(CAMERA_GAIN, gain.getMinGain(), gain.getMaxGain());
                    gain.setGain(gainValue);
                    cameraStatus = "Streaming, exposure " + exposureMs + " ms, gain " + gainValue;
                } else {
                    cameraStatus = "Streaming, exposure " + exposureMs + " ms";
                }
            } catch (RuntimeException e) {
                cameraStatus = "Exposure not set (" + e.getMessage() + "), using auto";
            }
            cameraStep = 2;
        }

        // PS5 Cross = BLUE; Circle = RED. Called during INIT only.
        void chooseAllianceFromGamepad(Gamepad gamepad) {
            if (gamepad.a) setAlliance(Alliance.BLUE);
            else if (gamepad.b) setAlliance(Alliance.RED);
        }

        void setAlliance(Alliance newAlliance) {
            if (newAlliance != alliance) {
                alliance = newAlliance;
                reset();
            }
        }

        Alliance getAlliance() { return alliance; }
        void close() { visionPortal.close(); }

        // Main driving-mode update: always use timestamped Pinpoint IMU heading.
        void update(double robotHeadingDeg) {
            runUpdate(true, robotHeadingDeg, System.nanoTime());
        }

        // Camera-only version used for stationary calibration.
        void update() { runUpdate(false, 0.0, 0L); }

        // Deterministic timestamp overload from teammate's original class.
        void update(double robotHeadingDeg, long nowNanos) {
            runUpdate(true, robotHeadingDeg, nowNanos);
        }

        private void runUpdate(boolean withHeading, double headingDeg, long nowNanos) {
            if (withHeading != usingHeading) {
                usingHeading = withHeading;
                reset();
            }
            if (withHeading) {
                headingNowDeg = headingDeg;
                recordHeading(nowNanos, headingDeg);
            }
            updateCameraSettings();
            double now = clock.seconds();
            AprilTagClusterDetection hive = pickHive();
            // Ignore duplicate reads of the same processed camera frame.
            if (hive != null && hive.frameAcquisitionNanoTime != lastFrameNanos) {
                lastFrameNanos = hive.frameAcquisitionNanoTime;
                useReading(hive, now);
            }
            double sinceSeen = now - lastSeenTime;
            if (!locked && candidateName != null && sinceSeen > ACQUIRE_GAP_SEC) {
                clearCandidate();
            }
            if (locked && sinceSeen > LOST_AFTER_SEC) {
                reset();
            }
            if (filterReady) computeErrors();
            calculateCommand(now, sinceSeen);
        }

        void reset() {
            state = State.IDLE;
            clearCandidate();
            locked = false;
            lockedName = null;
            lastSeenTime = -100.0;
            stopCommands();
        }

        private void clearCandidate() {
            candidateName = null;
            candidateFrames = 0;
            filterReady = false;
            jumpCount = 0;
            settledFrames = 0;
            parked = false;
            clearYawHistory();
        }

        private void stopCommands() {
            drive = 0.0;
            strafeRight = 0.0;
            turnRight = 0.0;
        }

        double getDrive() { return drive; }
        double getStrafeRight() { return strafeRight; }
        double getTurnRight() { return turnRight; }
        State getState() { return state; }
        boolean isDriving() {
            return state == State.TRACKING || state == State.COASTING || state == State.AT_TARGET;
        }
        boolean isAtTarget() { return state == State.AT_TARGET; }
        boolean hasLock() { return locked; }
        double getFilteredX() { return filteredX; }
        double getFilteredY() { return filteredY; }
        double getFilteredYaw() { return filteredYaw; }

        private AprilTagClusterDetection pickHive() {
            List<AprilTagDetection> detections = aprilTag.getDetections();
            AprilTagClusterDetection closest = null;
            for (AprilTagDetection detection : detections) {
                if (!(detection instanceof AprilTagClusterDetection)) continue;
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (whyNotUsable(cluster) != null) continue;
                String name = cluster.metadata.name;
                if (locked) {
                    if (name.equals(lockedName)) return cluster;
                    continue;
                }
                if (name.equals(candidateName)) return cluster;
                if (closest == null || cluster.ftcPose.range < closest.ftcPose.range) {
                    closest = cluster;
                }
            }
            return closest;
        }

        private String whyNotUsable(AprilTagClusterDetection cluster) {
            if (cluster.metadata == null || cluster.metadata.name == null) return "no metadata";
            if (cluster.ftcPose == null) return "no pose";
            if (!matchesAlliance(cluster.metadata.name)) return "other alliance";
            double range = cluster.ftcPose.range;
            if (Double.isNaN(range) || Double.isInfinite(range)) return "bad range";
            if (range < MIN_RANGE_M) return "too close";
            if (range > MAX_RANGE_M) return "too far";
            if (Math.abs(cluster.ftcPose.roll) >= 90.0) return "upside down";
            return null;
        }

        private boolean matchesAlliance(String name) {
            String upper = name.toUpperCase();
            switch (alliance) {
                case RED: return upper.startsWith("R");
                case BLUE: return upper.startsWith("B");
                default: return true;
            }
        }

        private void useReading(AprilTagClusterDetection cluster, double now) {
            String name = cluster.metadata.name;
            double x = cluster.ftcPose.x;
            double y = cluster.ftcPose.y;
            double range = cluster.ftcPose.range;
            double bearing = cluster.ftcPose.bearing;
            double yaw = cluster.ftcPose.yaw;
            double frameHeading = usingHeading ? headingAt(cluster.frameAcquisitionNanoTime) : 0.0;
            double newBearingSum = wrapDegrees(bearing + frameHeading);
            double newYawSum = wrapDegrees(yaw + YAW_SIGN * frameHeading);

            if (!locked && !name.equals(candidateName)) {
                clearCandidate();
                candidateName = name;
            }
            if (filterReady) {
                // Treat range/bearing discontinuities as probable single-frame errors.
                boolean jumped = Math.abs(range - filteredRange) > MAX_RANGE_JUMP_M ||
                        Math.abs(wrapDegrees(newBearingSum - bearingSum)) > MAX_BEARING_JUMP_DEG;
                if (jumped) {
                    jumpCount++;
                    if (jumpCount < JUMPS_BEFORE_RESEED) return;
                    filterReady = false;
                    if (!locked) candidateFrames = 0;
                }
            }
            jumpCount = 0;
            lastRawYaw = yaw;
            if (!filterReady) {
                filteredX = x;
                filteredY = y;
                filteredRange = range;
                bearingSum = newBearingSum;
                yawSum = newYawSum;
                clearYawHistory();
                addYaw(newYawSum);
                filterReady = true;
            } else {
                filteredX = blend(filteredX, x, FILTER_ALPHA);
                filteredY = blend(filteredY, y, FILTER_ALPHA);
                filteredRange = blend(filteredRange, range, FILTER_ALPHA);
                bearingSum = blendAngle(bearingSum, newBearingSum, FILTER_ALPHA);

                double expectedYaw = wrapDegrees(yawSum - YAW_SIGN * frameHeading);
                double yawGap = Math.abs(wrapDegrees(yaw - expectedYaw));
                if (yawGap <= YAW_GATE_DEG) {
                    yawGatedCount = 0;
                    addYaw(newYawSum);
                    yawSum = blendAngle(yawSum, medianYawNear(yawSum),
                            usingHeading ? FUSED_YAW_ALPHA : YAW_FILTER_ALPHA);
                } else {
                    yawGatedCount++;
                    if (yawGatedCount >= YAW_GATED_BEFORE_RESEED) {
                        clearYawHistory();
                        addYaw(newYawSum);
                        yawSum = newYawSum;
                    }
                }
            }
            lastSeenTime = now;
            lastPercentFound = cluster.percentClusterFound;
            if (!locked) {
                candidateFrames++;
                if (candidateFrames >= FRAMES_TO_LOCK) {
                    locked = true;
                    lockedName = name;
                    settledFrames = 0;
                }
            }
            computeErrors();
            boolean wellInside =
                    Math.abs(rangeError) < RANGE_TOLERANCE_M * PARK_FRACTION &&
                            Math.abs(bearingError) < BEARING_TOLERANCE_DEG * PARK_FRACTION &&
                            Math.abs(yawError) < YAW_TOLERANCE_DEG * PARK_FRACTION;
            if (locked && wellInside) settledFrames++;
            else settledFrames = 0;
        }

        private void computeErrors() {
            double headingNow = usingHeading ? headingNowDeg : 0.0;
            filteredBearing = wrapDegrees(bearingSum - headingNow);
            filteredYaw = wrapDegrees(yawSum - YAW_SIGN * headingNow);
            rangeError = filteredRange - TARGET_RANGE_M;
            bearingError = wrapDegrees(filteredBearing - TARGET_BEARING_DEG);
            yawError = wrapDegrees(filteredYaw - TARGET_YAW_DEG);
        }

        private void calculateCommand(double now, double sinceSeen) {
            double dt = lastUpdateTime < 0.0 ? 0.0 : Math.min(0.1, now - lastUpdateTime);
            lastUpdateTime = now;
            if (!locked) {
                state = candidateName == null ? State.SEARCHING : State.ACQUIRING;
                stopCommands();
                return;
            }
            if (sinceSeen > STOP_AFTER_SEC) {
                state = State.WAITING;
                stopCommands();
                return;
            }
            if (parked && (
                    Math.abs(rangeError) > RANGE_UNPARK_M ||
                            Math.abs(bearingError) > BEARING_UNPARK_DEG ||
                            Math.abs(yawError) > YAW_UNPARK_DEG)) {
                parked = false;
            }
            if (!parked && settledFrames >= FRAMES_TO_SETTLE) parked = true;
            double wantDrive = 0.0;
            double wantStrafeRight = 0.0;
            double wantTurnRight = 0.0;
            if (!parked) {
                wantDrive = Range.clip(rangeError * RANGE_KP, -MAX_DRIVE, MAX_DRIVE);
                wantTurnRight = Range.clip(-bearingError * BEARING_KP, -MAX_TURN, MAX_TURN);
                wantStrafeRight = Range.clip(
                        YAW_SIGN * yawError * YAW_KP, -MAX_STRAFE, MAX_STRAFE);
                if (sinceSeen > COAST_AFTER_SEC) {
                    wantDrive *= COAST_POWER_SCALE;
                    wantStrafeRight *= COAST_POWER_SCALE;
                    wantTurnRight *= COAST_POWER_SCALE;
                }
            }
            double maxStep = MAX_POWER_CHANGE_PER_SEC * dt;
            drive = rampToward(drive, wantDrive, maxStep);
            strafeRight = rampToward(strafeRight, wantStrafeRight, maxStep);
            turnRight = rampToward(turnRight, wantTurnRight, maxStep);
            if (parked) state = State.AT_TARGET;
            else if (sinceSeen > COAST_AFTER_SEC) state = State.COASTING;
            else state = State.TRACKING;
        }

        void addSetupTelemetry(Telemetry telemetry) {
            telemetry.addLine("--- HIVE Setup ---");
            if (alliance == Alliance.ANY) {
                telemetry.addData("Alliance", "NOT SET - press Cross (BLUE) or Circle (RED)");
                telemetry.addLine("!! Without it, Square targets the closest HIVE of EITHER color");
            } else {
                telemetry.addData("Alliance", alliance);
            }
            telemetry.addData("Camera", cameraStatus);
        }

        void addTelemetry(Telemetry telemetry) {
            telemetry.addLine("--- HIVE Align ---");
            telemetry.addData("Status", state);
            if (state == State.AT_TARGET) telemetry.addLine(">>> IN SHOOTING POSITION <<<");
            if (!locked) {
                if (candidateName != null) {
                    telemetry.addData("Locking on", "%s (%d / %d frames)",
                            candidateName, candidateFrames, FRAMES_TO_LOCK);
                } else {
                    telemetry.addLine("No usable HIVE in view - point the camera at it");
                }
                return;
            }
            telemetry.addData("HIVE", "%s (%d%% of its tags seen)", lockedName, lastPercentFound);
            telemetry.addData("Range", "%.3f -> %.3f m (err %+.3f)",
                    filteredRange, TARGET_RANGE_M, rangeError);
            telemetry.addData("Bearing", "%.1f -> %.1f deg (err %+.1f)",
                    filteredBearing, TARGET_BEARING_DEG, bearingError);
            telemetry.addData("Yaw", "%.1f -> %.1f deg (err %+.1f)",
                    filteredYaw, TARGET_YAW_DEG, yawError);
            telemetry.addData("Yaw raw", "%.1f deg", lastRawYaw);
            if (usingHeading) {
                telemetry.addData("Pinpoint", "helping (heading %.1f deg)", headingNowDeg);
            } else {
                telemetry.addData("Pinpoint", "not used (camera only)");
            }
            telemetry.addData("Power", "F %+.2f | R %+.2f | Turn %+.2f",
                    drive, strafeRight, turnRight);
        }

        void addVisibleHivesTelemetry(Telemetry telemetry) {
            telemetry.addLine("--- Camera sees ---");
            List<AprilTagDetection> detections = aprilTag.getDetections();
            int singleTags = 0;
            int hives = 0;
            for (AprilTagDetection detection : detections) {
                if (!(detection instanceof AprilTagClusterDetection)) {
                    singleTags++;
                    continue;
                }
                hives++;
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                String why = whyNotUsable(cluster);
                String name = cluster.metadata != null && cluster.metadata.name != null
                        ? cluster.metadata.name : "(unnamed HIVE)";
                if (cluster.ftcPose == null) {
                    telemetry.addData(name, why);
                    continue;
                }
                telemetry.addData(name, "%s | %.2f m | bearing %.0f | roll %.0f | %d%% tags",
                        why == null ? "OK" : why,
                        cluster.ftcPose.range, cluster.ftcPose.bearing,
                        cluster.ftcPose.roll, cluster.percentClusterFound);
            }
            if (hives == 0) {
                telemetry.addLine(singleTags > 0
                        ? "Single tags seen, but NO HIVE clusters"
                        : "No AprilTags in view");
            }
            telemetry.addData("Single tags", singleTags);
        }

        private void recordHeading(long nanos, double headingDeg) {
            headingTimes[headingNext] = nanos;
            headingValues[headingNext] = headingDeg;
            headingNext = (headingNext + 1) % HEADING_HISTORY;
            if (headingCount < HEADING_HISTORY) headingCount++;
        }

        private double headingAt(long frameNanos) {
            double best = headingNowDeg;
            long bestGap = Long.MAX_VALUE;
            for (int i = 0; i < headingCount; i++) {
                long gap = Math.abs(headingTimes[i] - frameNanos);
                if (gap < bestGap) {
                    bestGap = gap;
                    best = headingValues[i];
                }
            }
            if (bestGap > 500_000_000L) return headingNowDeg;
            return best;
        }

        private void addYaw(double value) {
            yawHistory[yawNext] = value;
            yawNext = (yawNext + 1) % YAW_MEDIAN_FRAMES;
            if (yawCount < YAW_MEDIAN_FRAMES) yawCount++;
        }

        private void clearYawHistory() {
            yawCount = 0;
            yawNext = 0;
            yawGatedCount = 0;
        }

        private double medianYawNear(double reference) {
            double[] offsets = new double[yawCount];
            for (int i = 0; i < yawCount; i++) {
                offsets[i] = wrapDegrees(yawHistory[i] - reference);
            }
            Arrays.sort(offsets);
            int middle = yawCount / 2;
            double medianOffset = yawCount % 2 == 1 ? offsets[middle] :
                    (offsets[middle - 1] + offsets[middle]) / 2.0;
            return wrapDegrees(reference + medianOffset);
        }

        private static double blend(double oldValue, double newValue, double alpha) {
            return oldValue + alpha * (newValue - oldValue);
        }
        private static double blendAngle(double oldAngle, double newAngle, double alpha) {
            return wrapDegrees(oldAngle + alpha * wrapDegrees(newAngle - oldAngle));
        }
        private static double rampToward(double current, double target, double maxStep) {
            return current + Range.clip(target - current, -maxStep, maxStep);
        }
        private static double wrapDegrees(double degrees) {
            while (degrees > 180.0) degrees -= 360.0;
            while (degrees < -180.0) degrees += 360.0;
            return degrees;
        }
    }

}