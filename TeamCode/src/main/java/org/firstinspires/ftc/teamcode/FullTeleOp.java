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


/*
 * ================================================================
 * FULL TELEOP
 * ================================================================
 *
 * DRIVE
 * Left stick       = drive / strafe
 * Right stick X    = rotate
 * LB               = precision mode (50%)
 * Normal           = 80%
 *
 * MECHANISMS
 * L2               = intake at 100%
 * R2               = shooter RPM
 * Triangle         = servo0 approximately 50 degrees
 * Circle           = servo10 approximately 90 degrees
 *
 * AUTOMATION
 * Hold Square      = align to nearest valid HIVE AprilTag cluster
 *
 * AFTER SQUARE HAS BEEN USED
 * R2 becomes:
 * released         = shooter off
 * pressed > 5%     = fixed 3700 RPM
 *
 * ODOMETRY HOLD
 * When the driver stops commanding movement, Pinpoint records
 * that location and automatically attempts to hold it.
 *
 * DRIVE PRIORITY
 * 1. Square AprilTag alignment
 * 2. Manual driver control
 * 3. Pinpoint position hold
 */
@TeleOp(name = "Full TeleOp", group = "One")
public class FullTeleOp extends LinearOpMode {


    // ============================================================
    // HARDWARE CONFIGURATION NAMES
    // ============================================================

    private static final String FRONT_LEFT_NAME  = "motor0";
    private static final String BACK_LEFT_NAME   = "motor1";
    private static final String FRONT_RIGHT_NAME = "motor2";
    private static final String BACK_RIGHT_NAME  = "motor3";

    private static final String INTAKE_NAME = "motor10";
    private static final String SHOOTER_NAME = "motor11";

    private static final String SERVO_NAME = "servo0";
    private static final String LARGE_TRIGGER_SERVO_NAME = "servo10";

    private static final String ODOMETRY_NAME = "odometry";

    private static final String CAMERA_NAME = "Webcam 1";


    // ============================================================
    // DRIVE SETTINGS
    // ============================================================

    private static final double NORMAL_SPEED = 0.80;
    private static final double PRECISION_SPEED = 0.50;

    private static final double STRAFE_CORRECTION = 1.10;

    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_DEADZONE = 0.05;


    // ============================================================
    // INTAKE SETTINGS
    // ============================================================

    private static final double INTAKE_SPEED = 1.0;


    // ============================================================
    // SHOOTER SETTINGS
    // ============================================================

    private static final double SHOOTER_MAX_RPM = 6000.0;

    /*
     * 6000 RPM goBILDA 5203 motor:
     * 28 encoder ticks per revolution.
     */
    private static final double SHOOTER_TICKS_PER_REV = 28.0;


    // ============================================================
    // APRILTAG SHOOTING RPM - ADJUST HERE IF NEEDED
    // ============================================================

    /*
     * Once Square has been used, pressing R2 at ANY amount above
     * the deadzone commands exactly this RPM.
     */
    private static final double APRILTAG_SHOOTER_RPM = 3700.0;


    // ============================================================
    // SERVO0 - TRIANGLE
    // ============================================================

    private static final double SERVO_REST_POSITION = 0.0;

    /*
     * Approximately 50 degrees assuming ~180 degrees total travel.
     */
    private static final double SERVO_ACTUATED_POSITION =
            50.0 / 180.0;


    // ============================================================
    // SERVO10 - CIRCLE - LARGE SHOOTER TRIGGER
    // ============================================================

    private static final double LARGE_TRIGGER_REST_POSITION = 0.0;

    /*
     * Approximately 90 degrees assuming ~180 degrees total travel.
     */
    private static final double LARGE_TRIGGER_ACTUATED_POSITION =
            90.0 / 180.0;


    // ============================================================
    // PINPOINT PHYSICAL OFFSETS
    // ============================================================

    /*
     * MEASURED ON YOUR ROBOT:
     *
     * X / forward pod:
     * 90 mm LEFT of the robot's front-back center axis.
     *
     * Left = positive
     */
    private static final double PINPOINT_X_POD_OFFSET_MM = 90.0;


    /*
     * Y / strafe pod:
     * 156 mm BEHIND the robot's left-right center axis.
     *
     * Behind = negative
     */
    private static final double PINPOINT_Y_POD_OFFSET_MM = -156.0;


    // ============================================================
    // ODOMETRY HOLD SETTINGS
    // ============================================================

    /*
     * Absolute maximum correction power.
     *
     * The controller usually uses much less than 80%.
     * 80% is simply the hard upper limit.
     */
    private static final double ODOMETRY_MAX_POWER = 0.80;


    /*
     * Translation correction gain.
     *
     * Error is in meters.
     */
    private static final double ODOMETRY_TRANSLATION_KP = 2.5;


    /*
     * Heading correction gain.
     *
     * Error is in degrees.
     */
    private static final double ODOMETRY_HEADING_KP = 0.025;


    /*
     * Ignore very small displacement/noise.
     */
    private static final double ODOMETRY_POSITION_TOLERANCE_M = 0.010;
    private static final double ODOMETRY_HEADING_TOLERANCE_DEG = 1.0;


    /*
     * Safety:
     *
     * If Pinpoint suddenly claims an enormous displacement,
     * stop instead of trying to race back.
     */
    private static final double ODOMETRY_MAX_RECOVERY_DISTANCE_M = 0.50;
    private static final double ODOMETRY_MAX_RECOVERY_HEADING_DEG = 45.0;


    // ============================================================
    // APRILTAG SHOOTING POSITION - ADJUST THESE
    // ============================================================

    /*
     * THESE ARE THE MAIN VALUES TO CHANGE WHILE TESTING.
     *
     * Your measured successful position:
     *
     * X right   = 0.188 m
     * Y forward = 1.604 m
     * Range     = 1.612 m
     *
     * The target was therefore somewhat to the camera's right.
     */

    private static final double TAG_TARGET_X_M = 0.188;

    private static final double TAG_TARGET_Y_M = 1.604;

    private static final double TAG_TARGET_RANGE_M = 1.612;


    /*
     * We did not record the successful Yaw value yet.
     *
     * START WITH ZERO.
     *
     * When you manually place the robot at the known-good
     * shooting position, record Yaw from telemetry and replace
     * this value.
     */
    private static final double TAG_TARGET_YAW_DEG = 0.0;


    /*
     * Automatically calculated desired bearing based on your
     * measured X and Y position.
     *
     * Current value is approximately -6.685 degrees.
     */
    private static final double TAG_TARGET_BEARING_DEG =
            -Math.toDegrees(
                    Math.atan2(
                            TAG_TARGET_X_M,
                            TAG_TARGET_Y_M
                    )
            );


    // ============================================================
    // APRILTAG CONTROL TUNING
    // ============================================================

    /*
     * These determine HOW AGGRESSIVELY the robot moves.
     *
     * Do NOT change these merely to change the desired
     * shooting position.
     */
    private static final double TAG_RANGE_KP = 0.80;
    private static final double TAG_BEARING_KP = 0.012;
    private static final double TAG_YAW_KP = 0.015;


    /*
     * Conservative first-test speed limits.
     *
     * These prevent the robot from charging toward the wall.
     */
    private static final double TAG_MAX_DRIVE = 0.22;
    private static final double TAG_MAX_STRAFE = 0.20;
    private static final double TAG_MAX_TURN = 0.16;

    private static final double TAG_MAX_WHEEL_POWER = 0.28;


    // ============================================================
    // APRILTAG POSITION TOLERANCES
    // ============================================================

    /*
     * Once errors are smaller than these values,
     * that axis stops correcting.
     */
    private static final double TAG_RANGE_TOLERANCE_M = 0.025;
    private static final double TAG_BEARING_TOLERANCE_DEG = 1.5;
    private static final double TAG_YAW_TOLERANCE_DEG = 2.0;


    // ============================================================
    // APRILTAG FILTERING
    // ============================================================

    /*
     * Require several consecutive valid frames before moving.
     */
    private static final int TAG_FRAMES_TO_LOCK = 3;


    /*
     * Exponential moving average.
     *
     * Smaller = smoother
     * Larger = faster response
     */
    private static final double TAG_FILTER_ALPHA = 0.30;


    /*
     * Short camera dropout:
     * briefly continue at heavily reduced power.
     */
    private static final double TAG_DROPOUT_GRACE_SEC = 0.25;


    /*
     * If the target disappears longer than this,
     * completely release it and reacquire.
     */
    private static final double TAG_FULL_REACQUIRE_SEC = 0.80;


    /*
     * Candidate lock must remain relatively continuous.
     */
    private static final double TAG_INITIAL_FRAME_GAP_SEC = 0.20;


    // ============================================================
    // APRILTAG SANITY LIMITS
    // ============================================================

    private static final double TAG_MIN_RANGE_M = 0.40;
    private static final double TAG_MAX_RANGE_M = 3.00;


    /*
     * Once locked, reject massive one-frame jumps.
     */
    private static final double TAG_MAX_RANGE_JUMP_M = 0.35;
    private static final double TAG_MAX_BEARING_JUMP_DEG = 12.0;
    private static final double TAG_MAX_YAW_JUMP_DEG = 15.0;


    // ============================================================
    // HARDWARE OBJECTS
    // ============================================================

    private DcMotor frontLeft;
    private DcMotor backLeft;
    private DcMotor frontRight;
    private DcMotor backRight;

    private DcMotor intake;

    private DcMotorEx shooter;

    private Servo servo0;
    private Servo servo10;

    private GoBildaPinpointDriver pinpoint;

    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;


    // ============================================================
    // ODOMETRY HOLD STATE
    // ============================================================

    private boolean holdTargetValid = false;

    private double holdX = 0.0;
    private double holdY = 0.0;
    private double holdHeadingDeg = 0.0;


    // ============================================================
    // APRILTAG STATE
    // ============================================================

    private final ElapsedTime runtime = new ElapsedTime();

    /*
     * Once Square has been held, this remains true for the rest
     * of the current TeleOp.
     *
     * R2 then becomes a fixed 3700 RPM enable.
     */
    private boolean aprilTagShotMode = false;


    private boolean squareWasHeld = false;

    private boolean tagLocked = false;
    private boolean tagFilterInitialized = false;

    private int tagConsecutiveFrames = 0;

    private String candidateClusterName = null;
    private String lockedClusterName = null;

    private double lastTagSeenTime = -100.0;


    private double filteredTagX = 0.0;
    private double filteredTagY = 0.0;

    private double filteredTagRange = 0.0;
    private double filteredTagBearing = 0.0;
    private double filteredTagYaw = 0.0;


    // ============================================================
    // MAIN
    // ============================================================

    @Override
    public void runOpMode() {


        // --------------------------------------------------------
        // DRIVETRAIN
        // --------------------------------------------------------

        frontLeft = initDriveMotor(
                FRONT_LEFT_NAME,
                DcMotorSimple.Direction.REVERSE
        );

        backLeft = initDriveMotor(
                BACK_LEFT_NAME,
                DcMotorSimple.Direction.REVERSE
        );

        frontRight = initDriveMotor(
                FRONT_RIGHT_NAME,
                DcMotorSimple.Direction.FORWARD
        );

        backRight = initDriveMotor(
                BACK_RIGHT_NAME,
                DcMotorSimple.Direction.FORWARD
        );


        // --------------------------------------------------------
        // INTAKE
        // --------------------------------------------------------

        intake = hardwareMap.get(
                DcMotor.class,
                INTAKE_NAME
        );

        intake.setDirection(
                DcMotorSimple.Direction.FORWARD
        );

        /*
         * No encoder wire is attached to motor10.
         */
        intake.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        intake.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );


        // --------------------------------------------------------
        // SHOOTER
        // --------------------------------------------------------

        shooter = hardwareMap.get(
                DcMotorEx.class,
                SHOOTER_NAME
        );

        shooter.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );


        // --------------------------------------------------------
        // SERVO0
        // --------------------------------------------------------

        servo0 = hardwareMap.get(
                Servo.class,
                SERVO_NAME
        );

        servo0.setPosition(
                SERVO_REST_POSITION
        );


        // --------------------------------------------------------
        // SERVO10
        // --------------------------------------------------------

        servo10 = hardwareMap.get(
                Servo.class,
                LARGE_TRIGGER_SERVO_NAME
        );

        /*
         * If physical testing shows this moves counter-clockwise
         * rather than clockwise, change FORWARD to REVERSE.
         */
        servo10.setDirection(
                Servo.Direction.REVERSE
        );

        servo10.setPosition(
                LARGE_TRIGGER_REST_POSITION
        );


        // --------------------------------------------------------
        // PINPOINT
        // --------------------------------------------------------

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                ODOMETRY_NAME
        );

        configurePinpoint();


        // --------------------------------------------------------
        // APRILTAG CAMERA
        // --------------------------------------------------------

        initAprilTag();


        // --------------------------------------------------------
        // READY TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("FULL TELEOP READY");
        telemetry.addLine("");

        telemetry.addLine("--- Drive ---");
        telemetry.addLine("Left stick = drive / strafe");
        telemetry.addLine("Right stick = turn");
        telemetry.addLine("LB = precision");

        telemetry.addLine("");

        telemetry.addLine("--- Mechanisms ---");
        telemetry.addLine("L2 = intake");
        telemetry.addLine("R2 = shooter");
        telemetry.addLine("Triangle = servo0");
        telemetry.addLine("Circle = servo10");

        telemetry.addLine("");

        telemetry.addLine("--- Automation ---");
        telemetry.addLine("Hold Square = HIVE alignment");

        telemetry.addLine("");

        telemetry.addData(
                "Tag Target Range",
                "%.3f m",
                TAG_TARGET_RANGE_M
        );

        telemetry.addData(
                "Tag Target Bearing",
                "%.2f deg",
                TAG_TARGET_BEARING_DEG
        );

        telemetry.addData(
                "Tag Target Yaw",
                "%.2f deg",
                TAG_TARGET_YAW_DEG
        );

        telemetry.addData(
                "Auto Shot RPM",
                "%.0f",
                APRILTAG_SHOOTER_RPM
        );

        telemetry.update();


        // --------------------------------------------------------
        // START
        // --------------------------------------------------------

        waitForStart();

        if (isStopRequested()) {

            if (visionPortal != null) {
                visionPortal.close();
            }

            return;
        }

        runtime.reset();


        // ========================================================
        // TELEOP LOOP
        // ========================================================

        while (opModeIsActive()) {


            // ----------------------------------------------------
            // UPDATE PINPOINT
            // ----------------------------------------------------

            pinpoint.update();

            Pose2D currentPose =
                    pinpoint.getPosition();


            // ----------------------------------------------------
            // DRIVE
            // ----------------------------------------------------

            updateDriveControl(
                    currentPose
            );


            // ----------------------------------------------------
            // MECHANISMS
            // ----------------------------------------------------

            updateIntake();
            updateShooter();
            updateServo0();
            updateServo10();


            // ----------------------------------------------------
            // PINPOINT TELEMETRY
            // ----------------------------------------------------

            telemetry.addLine("");
            telemetry.addLine("--- Odometry ---");

            telemetry.addData(
                    "X Forward",
                    "%.3f m",
                    currentPose.getX(
                            DistanceUnit.METER
                    )
            );

            telemetry.addData(
                    "Y Left",
                    "%.3f m",
                    currentPose.getY(
                            DistanceUnit.METER
                    )
            );

            telemetry.addData(
                    "Heading",
                    "%.1f deg",
                    currentPose.getHeading(
                            AngleUnit.DEGREES
                    )
            );


            telemetry.update();

            sleep(20);
        }


        // ========================================================
        // STOP
        // ========================================================

        stopAllMotors();

        servo0.setPosition(
                SERVO_REST_POSITION
        );

        servo10.setPosition(
                LARGE_TRIGGER_REST_POSITION
        );

        if (visionPortal != null) {

            visionPortal.close();
        }
    }


    // ============================================================
    // DRIVE CONTROL PRIORITY
    // ============================================================

    private void updateDriveControl(
            Pose2D currentPose
    ) {

        boolean squareHeld =
                gamepad1.x;


        boolean manualMovementRequested =
                Math.abs(gamepad1.left_stick_x)
                        > STICK_DEADZONE
                        ||
                        Math.abs(gamepad1.left_stick_y)
                                > STICK_DEADZONE
                        ||
                        Math.abs(gamepad1.right_stick_x)
                                > STICK_DEADZONE;


        // --------------------------------------------------------
        // PRIORITY 1 - APRILTAG ALIGNMENT
        // --------------------------------------------------------

        if (squareHeld) {

            /*
             * Square has now been used.
             *
             * For the remainder of this TeleOp:
             * R2 becomes fixed 3700 RPM.
             */
            aprilTagShotMode = true;


            /*
             * Prevent Pinpoint hold from fighting vision.
             */
            holdTargetValid = false;


            runAprilTagAlignment();

            squareWasHeld = true;

            return;
        }


        // --------------------------------------------------------
        // SQUARE WAS JUST RELEASED
        // --------------------------------------------------------

        if (squareWasHeld) {

            /*
             * Forget current camera lock.
             *
             * Next Square press obtains a fresh HIVE.
             */
            resetAprilTagTracking();


            /*
             * The robot will capture a new Pinpoint hold
             * location on the next neutral loop.
             */
            holdTargetValid = false;
        }


        squareWasHeld = false;


        // --------------------------------------------------------
        // PRIORITY 2 - MANUAL CONTROL
        // --------------------------------------------------------

        if (manualMovementRequested) {

            /*
             * Driver intentionally moved.
             *
             * When sticks return to neutral, capture a new
             * position for the hold system.
             */
            holdTargetValid = false;

            runManualDrive();

            return;
        }


        // --------------------------------------------------------
        // PRIORITY 3 - PINPOINT HOLD
        // --------------------------------------------------------

        runOdometryHold(
                currentPose
        );
    }


    // ============================================================
    // MANUAL DRIVE
    // ============================================================

    private void runManualDrive() {

        double y =
                -gamepad1.left_stick_y;


        double x =
                gamepad1.left_stick_x
                        * STRAFE_CORRECTION;


        double rotation =
                gamepad1.right_stick_x;


        // --------------------------------------------------------
        // LEFT STICK DEADZONE
        // --------------------------------------------------------

        double magnitude =
                Math.hypot(
                        x,
                        y
                );


        if (magnitude > 0.0) {

            double scale =
                    applyDeadzone(
                            magnitude,
                            STICK_DEADZONE
                    )
                            / magnitude;


            x *= scale;
            y *= scale;
        }


        // --------------------------------------------------------
        // ROTATION DEADZONE
        // --------------------------------------------------------

        rotation =
                applyDeadzone(
                        rotation,
                        STICK_DEADZONE
                );


        // --------------------------------------------------------
        // SPEED
        // --------------------------------------------------------

        double speed;
        String mode;


        if (gamepad1.left_bumper) {

            speed = PRECISION_SPEED;
            mode = "Precision";

        } else {

            speed = NORMAL_SPEED;
            mode = "Normal";
        }


        // --------------------------------------------------------
        // WORKING MECANUM MATH
        // --------------------------------------------------------

        double fl =
                y + x + rotation;

        double bl =
                y - x + rotation;

        double fr =
                y - x - rotation;

        double br =
                y + x - rotation;


        double max =
                Math.max(
                        1.0,
                        Math.max(
                                Math.max(
                                        Math.abs(fl),
                                        Math.abs(bl)
                                ),
                                Math.max(
                                        Math.abs(fr),
                                        Math.abs(br)
                                )
                        )
                );


        fl = (fl / max) * speed;
        bl = (bl / max) * speed;
        fr = (fr / max) * speed;
        br = (br / max) * speed;


        frontLeft.setPower(fl);
        backLeft.setPower(bl);
        frontRight.setPower(fr);
        backRight.setPower(br);


        telemetry.addLine("--- Drive ---");

        telemetry.addData(
                "Control",
                "MANUAL"
        );

        telemetry.addData(
                "Mode",
                "%s %.2f",
                mode,
                speed
        );
    }


    // ============================================================
    // PINPOINT POSITION HOLD
    // ============================================================

    private void runOdometryHold(
            Pose2D currentPose
    ) {

        double currentX =
                currentPose.getX(
                        DistanceUnit.METER
                );


        double currentY =
                currentPose.getY(
                        DistanceUnit.METER
                );


        double currentHeadingDeg =
                currentPose.getHeading(
                        AngleUnit.DEGREES
                );


        // --------------------------------------------------------
        // CAPTURE HOLD POSITION
        // --------------------------------------------------------

        if (!holdTargetValid) {

            holdX = currentX;
            holdY = currentY;
            holdHeadingDeg = currentHeadingDeg;

            holdTargetValid = true;

            stopDrive();


            telemetry.addLine("--- Drive ---");

            telemetry.addData(
                    "Control",
                    "ODOMETRY HOLD - CAPTURED"
            );

            return;
        }


        // --------------------------------------------------------
        // FIELD POSITION ERRORS
        // --------------------------------------------------------

        double errorX =
                holdX - currentX;


        double errorY =
                holdY - currentY;


        double headingErrorDeg =
                normalizeDegrees(
                        holdHeadingDeg
                                - currentHeadingDeg
                );


        double totalPositionError =
                Math.hypot(
                        errorX,
                        errorY
                );


        // --------------------------------------------------------
        // SAFETY
        // --------------------------------------------------------

        if (totalPositionError
                > ODOMETRY_MAX_RECOVERY_DISTANCE_M
                ||
                Math.abs(headingErrorDeg)
                        > ODOMETRY_MAX_RECOVERY_HEADING_DEG) {


            stopDrive();


            telemetry.addLine("--- Drive ---");

            telemetry.addData(
                    "Control",
                    "ODOMETRY SAFETY STOP"
            );

            telemetry.addData(
                    "Position Error",
                    "%.3f m",
                    totalPositionError
            );

            telemetry.addData(
                    "Heading Error",
                    "%.1f deg",
                    headingErrorDeg
            );

            return;
        }


        // --------------------------------------------------------
        // FIELD ERROR -> ROBOT ERROR
        // --------------------------------------------------------

        double headingRad =
                Math.toRadians(
                        currentHeadingDeg
                );


        /*
         * Pinpoint:
         *
         * +X = forward relative to starting orientation
         * +Y = left relative to starting orientation
         */
        double forwardError =
                errorX * Math.cos(headingRad)
                        +
                        errorY * Math.sin(headingRad);


        double leftError =
                -errorX * Math.sin(headingRad)
                        +
                        errorY * Math.cos(headingRad);


        double rightError =
                -leftError;


        // --------------------------------------------------------
        // DEADBANDS
        // --------------------------------------------------------

        if (Math.abs(forwardError)
                < ODOMETRY_POSITION_TOLERANCE_M) {

            forwardError = 0.0;
        }


        if (Math.abs(rightError)
                < ODOMETRY_POSITION_TOLERANCE_M) {

            rightError = 0.0;
        }


        if (Math.abs(headingErrorDeg)
                < ODOMETRY_HEADING_TOLERANCE_DEG) {

            headingErrorDeg = 0.0;
        }


        // --------------------------------------------------------
        // PROPORTIONAL CORRECTION
        // --------------------------------------------------------

        double drive =
                Range.clip(
                        forwardError
                                * ODOMETRY_TRANSLATION_KP,
                        -1.0,
                        1.0
                );


        double strafeRight =
                Range.clip(
                        rightError
                                * ODOMETRY_TRANSLATION_KP,
                        -1.0,
                        1.0
                );


        /*
         * Pinpoint positive heading = CCW.
         *
         * Our drivetrain positive rotation = clockwise/right.
         *
         * Invert sign.
         */
        double turnRight =
                Range.clip(
                        -headingErrorDeg
                                * ODOMETRY_HEADING_KP,
                        -1.0,
                        1.0
                );


        setAutomaticMecanum(
                drive,
                strafeRight,
                turnRight,
                ODOMETRY_MAX_POWER
        );


        telemetry.addLine("--- Drive ---");

        telemetry.addData(
                "Control",
                "ODOMETRY HOLD"
        );

        telemetry.addData(
                "Position Error",
                "%.3f m",
                totalPositionError
        );

        telemetry.addData(
                "Heading Error",
                "%.1f deg",
                headingErrorDeg
        );

        telemetry.addData(
                "Correction",
                "F %.2f | R %.2f | Turn %.2f",
                drive,
                strafeRight,
                turnRight
        );
    }


    // ============================================================
    // APRILTAG ALIGNMENT
    // ============================================================

    private void runAprilTagAlignment() {

        double now =
                runtime.seconds();


        AprilTagClusterDetection detection =
                findTargetCluster();


        boolean freshDetection =
                false;


        // --------------------------------------------------------
        // VALID DETECTION
        // --------------------------------------------------------

        if (detection != null) {

            double newX =
                    detection.ftcPose.x;


            double newY =
                    detection.ftcPose.y;


            double newRange =
                    detection.ftcPose.range;


            double newBearing =
                    detection.ftcPose.bearing;


            double newYaw =
                    detection.ftcPose.yaw;


            String detectedName =
                    detection.metadata.shortName;


            // ----------------------------------------------------
            // ACQUISITION
            // ----------------------------------------------------

            if (!tagLocked) {

                if (candidateClusterName == null
                        ||
                        !candidateClusterName.equals(
                                detectedName
                        )) {


                    candidateClusterName =
                            detectedName;

                    tagConsecutiveFrames = 1;

                    tagFilterInitialized = false;


                } else {

                    tagConsecutiveFrames++;
                }
            }


            // ----------------------------------------------------
            // OUTLIER REJECTION
            // ----------------------------------------------------

            boolean plausible =
                    true;


            if (tagLocked
                    &&
                    tagFilterInitialized) {


                if (Math.abs(
                        newRange
                                - filteredTagRange
                ) > TAG_MAX_RANGE_JUMP_M) {

                    plausible = false;
                }


                if (Math.abs(
                        normalizeDegrees(
                                newBearing
                                        - filteredTagBearing
                        )
                ) > TAG_MAX_BEARING_JUMP_DEG) {

                    plausible = false;
                }


                if (Math.abs(
                        normalizeDegrees(
                                newYaw
                                        - filteredTagYaw
                        )
                ) > TAG_MAX_YAW_JUMP_DEG) {

                    plausible = false;
                }
            }


            // ----------------------------------------------------
            // ACCEPT / FILTER
            // ----------------------------------------------------

            if (plausible) {

                freshDetection = true;

                lastTagSeenTime = now;


                if (!tagFilterInitialized) {

                    filteredTagX = newX;
                    filteredTagY = newY;

                    filteredTagRange = newRange;
                    filteredTagBearing = newBearing;
                    filteredTagYaw = newYaw;

                    tagFilterInitialized = true;


                } else {

                    filteredTagX =
                            blendLinear(
                                    filteredTagX,
                                    newX,
                                    TAG_FILTER_ALPHA
                            );


                    filteredTagY =
                            blendLinear(
                                    filteredTagY,
                                    newY,
                                    TAG_FILTER_ALPHA
                            );


                    filteredTagRange =
                            blendLinear(
                                    filteredTagRange,
                                    newRange,
                                    TAG_FILTER_ALPHA
                            );


                    filteredTagBearing =
                            blendAngleDegrees(
                                    filteredTagBearing,
                                    newBearing,
                                    TAG_FILTER_ALPHA
                            );


                    filteredTagYaw =
                            blendAngleDegrees(
                                    filteredTagYaw,
                                    newYaw,
                                    TAG_FILTER_ALPHA
                            );
                }


                // ------------------------------------------------
                // LOCK AFTER MULTIPLE CONSISTENT FRAMES
                // ------------------------------------------------

                if (!tagLocked
                        &&
                        tagConsecutiveFrames
                                >= TAG_FRAMES_TO_LOCK) {


                    tagLocked = true;

                    lockedClusterName =
                            detectedName;
                }
            }
        }


        // --------------------------------------------------------
        // INTERRUPTED INITIAL ACQUISITION
        // --------------------------------------------------------

        if (!tagLocked
                &&
                !freshDetection
                &&
                now - lastTagSeenTime
                        > TAG_INITIAL_FRAME_GAP_SEC) {


            candidateClusterName = null;

            tagConsecutiveFrames = 0;

            tagFilterInitialized = false;
        }


        double timeSinceSeen =
                now - lastTagSeenTime;


        // --------------------------------------------------------
        // LONG LOSS - FULL RESET
        // --------------------------------------------------------

        if (tagLocked
                &&
                timeSinceSeen
                        > TAG_FULL_REACQUIRE_SEC) {


            resetAprilTagTracking();

            stopDrive();


            telemetry.addLine("--- AprilTag ---");

            telemetry.addData(
                    "Status",
                    "TARGET LOST - REACQUIRING"
            );

            return;
        }


        // --------------------------------------------------------
        // WAIT FOR LOCK
        // --------------------------------------------------------

        if (!tagLocked
                ||
                !tagFilterInitialized) {


            stopDrive();


            telemetry.addLine("--- AprilTag ---");

            telemetry.addData(
                    "Status",
                    "ACQUIRING TARGET"
            );


            telemetry.addData(
                    "Frames",
                    "%d / %d",
                    tagConsecutiveFrames,
                    TAG_FRAMES_TO_LOCK
            );

            return;
        }


        // --------------------------------------------------------
        // DETECTION LOST TOO LONG TO MOVE
        // --------------------------------------------------------

        if (timeSinceSeen
                > TAG_DROPOUT_GRACE_SEC) {


            stopDrive();


            telemetry.addLine("--- AprilTag ---");

            telemetry.addData(
                    "Status",
                    "WAITING FOR TARGET"
            );


            telemetry.addData(
                    "Last Seen",
                    "%.2f sec ago",
                    timeSinceSeen
            );

            return;
        }


        // --------------------------------------------------------
        // ERRORS
        // --------------------------------------------------------

        double rangeError =
                filteredTagRange
                        - TAG_TARGET_RANGE_M;


        double bearingError =
                normalizeDegrees(
                        filteredTagBearing
                                - TAG_TARGET_BEARING_DEG
                );


        double yawError =
                normalizeDegrees(
                        filteredTagYaw
                                - TAG_TARGET_YAW_DEG
                );


        // --------------------------------------------------------
        // TOLERANCES
        // --------------------------------------------------------

        if (Math.abs(rangeError)
                < TAG_RANGE_TOLERANCE_M) {

            rangeError = 0.0;
        }


        if (Math.abs(bearingError)
                < TAG_BEARING_TOLERANCE_DEG) {

            bearingError = 0.0;
        }


        if (Math.abs(yawError)
                < TAG_YAW_TOLERANCE_DEG) {

            yawError = 0.0;
        }


        // --------------------------------------------------------
        // PROPORTIONAL CONTROL
        // --------------------------------------------------------

        double drive =
                Range.clip(
                        rangeError
                                * TAG_RANGE_KP,
                        -TAG_MAX_DRIVE,
                        TAG_MAX_DRIVE
                );


        /*
         * Positive FTC bearing = target left.
         *
         * Positive drivetrain turn = right.
         */
        double turnRight =
                Range.clip(
                        -bearingError
                                * TAG_BEARING_KP,
                        -TAG_MAX_TURN,
                        TAG_MAX_TURN
                );


        /*
         * Positive command here means strafe right.
         */
        double strafeRight =
                Range.clip(
                        yawError
                                * TAG_YAW_KP,
                        -TAG_MAX_STRAFE,
                        TAG_MAX_STRAFE
                );


        // --------------------------------------------------------
        // SHORT CAMERA DROPOUT
        // --------------------------------------------------------

        if (!freshDetection) {

            /*
             * Only creep using the cached position.
             */
            drive *= 0.35;
            strafeRight *= 0.35;
            turnRight *= 0.35;
        }


        // --------------------------------------------------------
        // DRIVE
        // --------------------------------------------------------

        setAutomaticMecanum(
                drive,
                strafeRight,
                turnRight,
                TAG_MAX_WHEEL_POWER
        );


        // --------------------------------------------------------
        // TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("--- AprilTag ---");

        telemetry.addData(
                "Status",
                freshDetection
                        ? "TRACKING"
                        : "SHORT DROPOUT"
        );


        telemetry.addData(
                "HIVE",
                lockedClusterName
        );


        telemetry.addData(
                "X Right",
                "%.3f / %.3f m",
                filteredTagX,
                TAG_TARGET_X_M
        );


        telemetry.addData(
                "Y Forward",
                "%.3f / %.3f m",
                filteredTagY,
                TAG_TARGET_Y_M
        );


        telemetry.addData(
                "Range",
                "%.3f / %.3f m",
                filteredTagRange,
                TAG_TARGET_RANGE_M
        );


        telemetry.addData(
                "Bearing",
                "%.2f / %.2f deg",
                filteredTagBearing,
                TAG_TARGET_BEARING_DEG
        );


        telemetry.addData(
                "Yaw",
                "%.2f / %.2f deg",
                filteredTagYaw,
                TAG_TARGET_YAW_DEG
        );


        telemetry.addData(
                "Auto Power",
                "F %.2f | R %.2f | Turn %.2f",
                drive,
                strafeRight,
                turnRight
        );


        // --------------------------------------------------------
        // POSITION REACHED
        // --------------------------------------------------------

        if (rangeError == 0.0
                &&
                bearingError == 0.0
                &&
                yawError == 0.0) {


            telemetry.addLine(
                    ">>> SHOOTING POSITION REACHED <<<"
            );


            telemetry.addData(
                    "Shot RPM",
                    "%.0f",
                    APRILTAG_SHOOTER_RPM
            );
        }
    }


    // ============================================================
    // FIND CLOSEST VALID HIVE
    // ============================================================

    private AprilTagClusterDetection findTargetCluster() {

        List<AprilTagDetection> detections =
                aprilTag.getDetections();


        AprilTagClusterDetection best =
                null;


        double bestRange =
                Double.MAX_VALUE;


        for (AprilTagDetection detection : detections) {


            /*
             * We want BIOBUZZ HIVE clusters, not arbitrary
             * individual tags.
             */
            if (!(detection
                    instanceof AprilTagClusterDetection)) {

                continue;
            }


            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detection;


            if (cluster.metadata == null
                    ||
                    cluster.ftcPose == null) {

                continue;
            }


            double range =
                    cluster.ftcPose.range;


            // ----------------------------------------------------
            // RANGE SANITY CHECK
            // ----------------------------------------------------

            if (Double.isNaN(range)
                    ||
                    Double.isInfinite(range)
                    ||
                    range < TAG_MIN_RANGE_M
                    ||
                    range > TAG_MAX_RANGE_M) {

                continue;
            }


            /*
             * Reject an upside-down / absurdly oriented cluster.
             */
            if (Math.abs(
                    cluster.ftcPose.roll
            ) >= 90.0) {

                continue;
            }


            String name =
                    cluster.metadata.shortName;


            /*
             * Once locked:
             * only follow the SAME HIVE.
             */
            if (tagLocked
                    &&
                    lockedClusterName != null
                    &&
                    !lockedClusterName.equals(
                            name
                    )) {

                continue;
            }


            /*
             * Before lock:
             * choose closest valid cluster.
             */
            if (range < bestRange) {

                bestRange = range;

                best = cluster;
            }
        }


        return best;
    }


    // ============================================================
    // RESET APRILTAG TRACKING
    // ============================================================

    private void resetAprilTagTracking() {

        tagLocked = false;

        tagFilterInitialized = false;

        tagConsecutiveFrames = 0;


        candidateClusterName = null;

        lockedClusterName = null;


        lastTagSeenTime =
                -100.0;
    }


    // ============================================================
    // INTAKE
    // ============================================================

    private void updateIntake() {

        boolean intakeHeld =
                gamepad1.left_trigger
                        > TRIGGER_DEADZONE;


        double power =
                intakeHeld
                        ? INTAKE_SPEED
                        : 0.0;


        intake.setPower(
                power
        );


        telemetry.addLine("");
        telemetry.addLine("--- Intake ---");


        telemetry.addData(
                "L2",
                "%.2f",
                gamepad1.left_trigger
        );


        telemetry.addData(
                "Power",
                "%.2f",
                power
        );
    }


    // ============================================================
    // SHOOTER
    // ============================================================

    private void updateShooter() {

        double rawTrigger =
                gamepad1.right_trigger;


        double targetRPM;


        // --------------------------------------------------------
        // APRILTAG SHOT MODE
        // --------------------------------------------------------

        if (aprilTagShotMode) {

            /*
             * AFTER Square has been used:
             *
             * Any meaningful R2 press = exactly 3700 RPM.
             */
            if (rawTrigger
                    > TRIGGER_DEADZONE) {


                targetRPM =
                        APRILTAG_SHOOTER_RPM;


            } else {

                targetRPM = 0.0;
            }


        } else {


            // ----------------------------------------------------
            // NORMAL ANALOG R2 MODE
            // ----------------------------------------------------

            double trigger =
                    rawTrigger;


            if (trigger
                    < TRIGGER_DEADZONE) {


                trigger = 0.0;


            } else {


                trigger =
                        (trigger
                                - TRIGGER_DEADZONE)
                                /
                                (1.0
                                        - TRIGGER_DEADZONE);
            }


            targetRPM =
                    trigger
                            * SHOOTER_MAX_RPM;
        }


        // --------------------------------------------------------
        // RPM -> TICKS / SECOND
        // --------------------------------------------------------

        double targetTicksPerSecond =
                (targetRPM / 60.0)
                        * SHOOTER_TICKS_PER_REV;


        shooter.setVelocity(
                targetTicksPerSecond
        );


        // --------------------------------------------------------
        // ACTUAL RPM
        // --------------------------------------------------------

        double actualTicksPerSecond =
                shooter.getVelocity();


        double actualRPM =
                Math.abs(
                        actualTicksPerSecond
                                /
                                SHOOTER_TICKS_PER_REV
                                *
                                60.0
                );


        // --------------------------------------------------------
        // TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("");
        telemetry.addLine("--- Shooter ---");


        telemetry.addData(
                "Mode",
                aprilTagShotMode
                        ? "APRILTAG FIXED RPM"
                        : "NORMAL ANALOG"
        );


        telemetry.addData(
                "R2",
                "%.2f",
                rawTrigger
        );


        telemetry.addData(
                "Target RPM",
                "%.0f",
                targetRPM
        );


        telemetry.addData(
                "Actual RPM",
                "%.0f",
                actualRPM
        );


        telemetry.addData(
                "RPM Error",
                "%.0f",
                targetRPM
                        - actualRPM
        );
    }


    // ============================================================
    // SERVO0 - TRIANGLE
    // ============================================================

    private void updateServo0() {

        boolean actuated =
                gamepad1.y;


        double position =
                actuated
                        ? SERVO_ACTUATED_POSITION
                        : SERVO_REST_POSITION;


        servo0.setPosition(
                position
        );


        telemetry.addLine("");
        telemetry.addLine("--- Servo0 ---");


        telemetry.addData(
                "Triangle",
                actuated
                        ? "ACTUATED"
                        : "REST"
        );
    }


    // ============================================================
    // SERVO10 - CIRCLE
    // ============================================================

    private void updateServo10() {

        /*
         * PS5 Circle = gamepad1.b
         */
        boolean actuated =
                gamepad1.b;


        double position =
                actuated
                        ? LARGE_TRIGGER_ACTUATED_POSITION
                        : LARGE_TRIGGER_REST_POSITION;


        servo10.setPosition(
                position
        );


        telemetry.addLine("");
        telemetry.addLine("--- Servo10 ---");


        telemetry.addData(
                "Circle",
                actuated
                        ? "TRIGGER ACTUATED"
                        : "REST"
        );


        telemetry.addData(
                "Position",
                "%.3f",
                position
        );
    }


    // ============================================================
    // DRIVE MOTOR INITIALIZATION
    // ============================================================

    private DcMotor initDriveMotor(
            String name,
            DcMotorSimple.Direction direction
    ) {

        DcMotor motor =
                hardwareMap.get(
                        DcMotor.class,
                        name
                );


        motor.setDirection(
                direction
        );


        motor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );


        motor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );


        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );


        return motor;
    }


    // ============================================================
    // PINPOINT CONFIGURATION
    // ============================================================

    private void configurePinpoint() {


        /*
         * YOUR MEASURED OFFSETS:
         *
         * X pod = +90 mm
         * Y pod = -156 mm
         */
        pinpoint.setOffsets(
                PINPOINT_X_POD_OFFSET_MM,
                PINPOINT_Y_POD_OFFSET_MM,
                DistanceUnit.MM
        );


        /*
         * goBILDA 4-Bar odometry pods.
         */
        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver
                        .GoBildaOdometryPods
                        .goBILDA_4_BAR_POD
        );


        /*
         * INITIAL DIRECTION ASSUMPTION.
         *
         * VERIFY:
         *
         * Push robot forward:
         * X should INCREASE.
         *
         * Push robot left:
         * Y should INCREASE.
         *
         * If either is backwards, reverse that encoder here.
         */
        pinpoint.setEncoderDirections(

                GoBildaPinpointDriver
                        .EncoderDirection
                        .FORWARD,

                GoBildaPinpointDriver
                        .EncoderDirection
                        .FORWARD
        );


        /*
         * Robot MUST remain stationary while this runs.
         */
        pinpoint.resetPosAndIMU();


        sleep(300);
    }


    // ============================================================
    // APRILTAG INITIALIZATION
    // ============================================================

    private void initAprilTag() {

        aprilTag =
                new AprilTagProcessor.Builder()

                        .setOutputUnits(
                                DistanceUnit.METER,
                                AngleUnit.DEGREES
                        )

                        .build();


        /*
         * Good initial balance between range and processing speed.
         */
        aprilTag.setDecimation(
                2
        );


        visionPortal =
                new VisionPortal.Builder()

                        .setCamera(
                                hardwareMap.get(
                                        WebcamName.class,
                                        CAMERA_NAME
                                )
                        )

                        .setCameraResolution(
                                new Size(
                                        640,
                                        480
                                )
                        )

                        .addProcessor(
                                aprilTag
                        )

                        .build();
    }


    // ============================================================
    // AUTOMATIC MECANUM
    // ============================================================

    /*
     * drive:
     * positive = forward
     *
     * strafeRight:
     * positive = right
     *
     * turnRight:
     * positive = clockwise / right
     */
    private void setAutomaticMecanum(
            double drive,
            double strafeRight,
            double turnRight,
            double maxWheelPower
    ) {

        double fl =
                drive
                        + strafeRight
                        + turnRight;


        double bl =
                drive
                        - strafeRight
                        + turnRight;


        double fr =
                drive
                        - strafeRight
                        - turnRight;


        double br =
                drive
                        + strafeRight
                        - turnRight;


        double max =
                Math.max(
                        Math.max(
                                Math.abs(fl),
                                Math.abs(bl)
                        ),
                        Math.max(
                                Math.abs(fr),
                                Math.abs(br)
                        )
                );


        /*
         * Preserve the ratios between wheels but never exceed
         * the requested absolute power limit.
         */
        if (max > maxWheelPower) {

            double scale =
                    maxWheelPower
                            / max;


            fl *= scale;
            bl *= scale;
            fr *= scale;
            br *= scale;
        }


        frontLeft.setPower(fl);
        backLeft.setPower(bl);
        frontRight.setPower(fr);
        backRight.setPower(br);
    }


    // ============================================================
    // STOP DRIVE
    // ============================================================

    private void stopDrive() {

        frontLeft.setPower(0.0);
        backLeft.setPower(0.0);

        frontRight.setPower(0.0);
        backRight.setPower(0.0);
    }


    // ============================================================
    // STOP EVERYTHING
    // ============================================================

    private void stopAllMotors() {

        stopDrive();


        intake.setPower(
                0.0
        );


        shooter.setVelocity(
                0.0
        );


        shooter.setPower(
                0.0
        );
    }


    // ============================================================
    // MATH HELPERS
    // ============================================================

    private static double applyDeadzone(
            double value,
            double deadzone
    ) {

        if (Math.abs(value)
                < deadzone) {

            return 0.0;
        }


        return Math.signum(value)
                *
                (Math.abs(value)
                        - deadzone)
                /
                (1.0
                        - deadzone);
    }


    private static double normalizeDegrees(
            double degrees
    ) {

        while (degrees > 180.0) {

            degrees -= 360.0;
        }


        while (degrees < -180.0) {

            degrees += 360.0;
        }


        return degrees;
    }


    private static double blendLinear(
            double oldValue,
            double newValue,
            double alpha
    ) {

        return oldValue
                +
                alpha
                        *
                        (newValue
                                - oldValue);
    }


    private static double blendAngleDegrees(
            double oldAngle,
            double newAngle,
            double alpha
    ) {

        double difference =
                normalizeDegrees(
                        newAngle
                                - oldAngle
                );


        return normalizeDegrees(
                oldAngle
                        +
                        alpha
                                * difference
        );
    }
}