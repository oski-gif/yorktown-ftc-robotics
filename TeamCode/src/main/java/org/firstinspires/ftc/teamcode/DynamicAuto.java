package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * DynamicAuto: a 30-second autonomous using DRIVE MOTOR ENCODERS ONLY.
 * No Pinpoint, odometry localization, IMU, or AprilTag camera is used.
 *
 * Sequence (defaults):
 *  1. Start shooter at 3700 RPM, allow 2.5 seconds to spin up.
 *  2. Hold servo0 actuated for 2.5 seconds, shooter still running.
 *  3. Retract servo0 and stop the shooter.
 *  4. Apply optional turnOffset (0 degrees by default).
 *  5. Strafe 1.25 meters LEFT (adjustable signed distance).
 *  6. Drive first 75% of the backward movement, then STOP.
 *  7. Strafe intermediateLateral (+RIGHT / -LEFT), then STOP.
 *  8. Complete the remaining 25% of the backward movement.
 *  9. Stop and idle through the end of the 30-second autonomous.
 *
 * IMPORTANT: Drive-encoder distances and turns are estimates. They cannot
 * correct wheel slip or heading drift. Measure actual travel on a clear
 * practice surface and tune the calibration constants below.
 */
@Autonomous(name = "DynamicAuto", group = "One")
public class DynamicAuto extends LinearOpMode {

    // ====================================================================
    // *** CHANGE THESE SETTINGS TO CUSTOMIZE THE ENTIRE AUTO ***
    // ====================================================================

    // SHOOTING
    private static final double SHOOTER_RPM = 3800.0;
    private static final double SHOOTER_SPINUP_SEC = 2.5;
    private static final double SERVO_FIRE_SEC = 2.5;

    // OPTIONAL WAITS (0.0 = do not wait)
    private static final double WAIT_BEFORE_SHOOTING_SEC = 0.0;
    private static final double WAIT_AFTER_SHOOTING_SEC = 0.0;
    private static final double WAIT_AFTER_TURN_SEC = 0.0;
    private static final double WAIT_AFTER_STRAFE_SEC = 0.0;

    // MOVEMENT DISTANCES ARE SIGNED (negative reverses direction):
    // STRAFE: + meters = RIGHT;  - meters = LEFT
    // DRIVE:  + meters = FORWARD; - meters = BACKWARD
    // Your previously tested starting strafe was LEFT, so the default is -1.25.
    private static final double STRAFE_DISTANCE_M = +0.95;
    private static final double DRIVE_DISTANCE_M = -2.20;

    // NEW: lateral movement inserted 75% through DRIVE_DISTANCE_M.
    // + meters = RIGHT, - meters = LEFT, 0 = skip this intermediate strafe.
    // Start at 0.0 so the change doesn't add unexpected lateral travel.
    private static final double intermediateLateral = +0.11;

    // TURN BEFORE TRANSLATING (signed degrees):
    // +10 = turn LEFT 10 degrees (counterclockwise)
    // -10 = turn RIGHT 10 degrees (clockwise)
    //   0 = do not turn (the current default)
    private static final double turnOffset = 0.0;

    // Entire autonomous cannot run beyond this many seconds.
    private static final double AUTO_DURATION_SEC = 30.0;

    // ====================================================================
    // MOVEMENT CALIBRATION (TUNE AFTER MEASURING ACTUAL TRAVEL)
    // ====================================================================
    // 537.7 ticks/rev, 104 mm wheels from the existing robot configuration.
    private static final double DRIVE_TICKS_PER_WHEEL_REV = 537.7;
    private static final double WHEEL_DIAMETER_M = 0.104;

    // For strafing: increase if robot travels too little; decrease if too far.
    private static final double STRAFE_ENCODER_MULTIPLIER = 1.10;
    // Forward and backward share one drive-distance calibration.
    private static final double DRIVE_ENCODER_MULTIPLIER = 1.00;

    // Approximate encoder ticks per degree for in-place rotation.
    // 8.6 is only an INITIAL ESTIMATE (roughly 30 cm effective rotation
    // radius); actual robot geometry/slip are unmeasured. Calibrate with
    // small turns before relying on turnOffset for precise orientation.
    private static final double TURN_TICKS_PER_DEGREE = 8.6;
    private static final double TURN_ENCODER_MULTIPLIER = 1.00;

    private static final double STRAFE_POWER = 0.35;
    private static final double DRIVE_POWER = 0.40;
    private static final double TURN_POWER = 0.25;

    // Safety timeouts per movement; also capped by AUTO_DURATION_SEC.
    private static final double STRAFE_TIMEOUT_SEC = 8.0;
    private static final double DRIVE_TIMEOUT_SEC = 11.0;
    private static final double TURN_TIMEOUT_SEC = 4.0;

    // Smaller tolerance for turning so small turnOffsets aren't ignored.
    private static final int DRIVE_TOLERANCE_TICKS = 35;
    private static final int TURN_TOLERANCE_TICKS = 12;

    // ====================================================================
    // HARDWARE / SERVO SETTINGS — UNCHANGED FROM FULL TELEOP
    // ====================================================================
    private static final String FL_NAME = "motor0";
    private static final String BL_NAME = "motor1";
    private static final String FR_NAME = "motor2";
    private static final String BR_NAME = "motor3";
    private static final String SHOOTER_NAME = "motor11";
    private static final String SERVO0_NAME = "servo0";

    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SERVO0_REST = 0.0;
    private static final double SERVO0_ACTUATED = 50.0 / 180.0;
    private static final long CONTROL_LOOP_MS = 20;

    private DcMotor frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx shooter;
    private Servo servo0;
    private final ElapsedTime autoClock = new ElapsedTime();

    @Override
    public void runOpMode() {
        frontLeft = initDriveMotor(FL_NAME, DcMotorSimple.Direction.REVERSE);
        backLeft = initDriveMotor(BL_NAME, DcMotorSimple.Direction.REVERSE);
        frontRight = initDriveMotor(FR_NAME, DcMotorSimple.Direction.FORWARD);
        backRight = initDriveMotor(BR_NAME, DcMotorSimple.Direction.FORWARD);

        shooter = hardwareMap.get(DcMotorEx.class, SHOOTER_NAME);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.setVelocity(0.0);

        servo0 = hardwareMap.get(Servo.class, SERVO0_NAME);
        servo0.setPosition(SERVO0_REST);

        telemetry.addLine("DYNAMIC AUTO READY — MOTOR ENCODERS ONLY");
        telemetry.addData("Shooter", "%.0f RPM | %.1f s spin-up | %.1f s fire",
                SHOOTER_RPM, SHOOTER_SPINUP_SEC, SERVO_FIRE_SEC);
        telemetry.addData("Turn offset", "%+.1f deg (+ LEFT / - RIGHT)", turnOffset);
        telemetry.addData("Strafe", "%+.2f m (+ RIGHT / - LEFT)", STRAFE_DISTANCE_M);
        telemetry.addData("Drive", "%+.2f m (+ FORWARD / - BACK)", DRIVE_DISTANCE_M);
        telemetry.addData("Intermediate lateral", "%+.2f m (+ RIGHT / - LEFT)", intermediateLateral);
        telemetry.addData("Backward split", "75%, lateral, then 25%");
        telemetry.addData("Auto length", "%.1f s", AUTO_DURATION_SEC);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        autoClock.reset();

        boolean sequenceOK = true;
        try {
            // STEP 0: optional delay before starting the shooter.
            sequenceOK = waitForSeconds(WAIT_BEFORE_SHOOTING_SEC, "INITIAL WAIT");

            // STEP 1: shoot at adjustable RPM and spin-up time.
            if (sequenceOK) {
                shooter.setVelocity(rpmToTicksPerSecond(SHOOTER_RPM));
                sequenceOK = waitForSeconds(SHOOTER_SPINUP_SEC, "SPINNING UP");
            }

            // STEP 2: actuate servo0 while shooter remains spinning.
            if (sequenceOK) {
                servo0.setPosition(SERVO0_ACTUATED);
                sequenceOK = waitForSeconds(SERVO_FIRE_SEC, "FIRING SERVO0");
            }

            // STEP 3: always retract and stop shooter BEFORE driving.
            servo0.setPosition(SERVO0_REST);
            stopShooter();
            if (sequenceOK) {
                sequenceOK = waitForSeconds(WAIT_AFTER_SHOOTING_SEC, "WAIT AFTER SHOOTING");
            }

            // STEP 4: optional in-place turn BEFORE translation.
            // Positive angle = LEFT (FL-, BL-, FR+, BR+).
            // Negative angle = RIGHT (FL+, BL+, FR-, BR-).
            if (sequenceOK && Math.abs(turnOffset) > 0.001) {
                int ticks = (int) Math.round(
                        turnOffset * TURN_TICKS_PER_DEGREE * TURN_ENCODER_MULTIPLIER);
                sequenceOK = driveEncoderStep(
                        "TURN (positive=LEFT)",
                        -ticks, -ticks, +ticks, +ticks,
                        TURN_POWER, TURN_TIMEOUT_SEC, TURN_TOLERANCE_TICKS);
            }
            if (sequenceOK) {
                sequenceOK = waitForSeconds(WAIT_AFTER_TURN_SEC, "WAIT AFTER TURN");
            }

            // STEP 5: + STRAFE_DISTANCE_M goes right, negative goes left.
            if (sequenceOK && Math.abs(STRAFE_DISTANCE_M) > 0.0001) {
                int ticks = metersToTicks(
                        STRAFE_DISTANCE_M * STRAFE_ENCODER_MULTIPLIER);
                sequenceOK = driveEncoderStep(
                        "STRAFE (positive=RIGHT)",
                        +ticks, -ticks, -ticks, +ticks,
                        STRAFE_POWER, STRAFE_TIMEOUT_SEC, DRIVE_TOLERANCE_TICKS);
            }
            if (sequenceOK) {
                sequenceOK = waitForSeconds(WAIT_AFTER_STRAFE_SEC, "WAIT AFTER STRAFE");
            }

            // STEP 6: travel the FIRST 75% of the signed forward/backward distance.
            // Example: -2.25 m => -1.6875 m here and -0.5625 m after the strafe.
            double firstDriveDistance = DRIVE_DISTANCE_M * 0.75;
            double finalDriveDistance = DRIVE_DISTANCE_M - firstDriveDistance;
            if (sequenceOK && Math.abs(firstDriveDistance) > 0.0001) {
                int ticks = metersToTicks(firstDriveDistance * DRIVE_ENCODER_MULTIPLIER);
                sequenceOK = driveEncoderStep(
                        "DRIVE 75% (positive=FORWARD)",
                        ticks, ticks, ticks, ticks,
                        DRIVE_POWER, DRIVE_TIMEOUT_SEC, DRIVE_TOLERANCE_TICKS);
            }

            // The encoder-step helper already stops all four wheels before returning.
            // STEP 7: move LATERALLY (+right, -left), at this intermediate point.
            if (sequenceOK && Math.abs(intermediateLateral) > 0.0001) {
                int ticks = metersToTicks(intermediateLateral * STRAFE_ENCODER_MULTIPLIER);
                sequenceOK = driveEncoderStep(
                        "INTERMEDIATE LATERAL (positive=RIGHT)",
                        +ticks, -ticks, -ticks, +ticks,
                        STRAFE_POWER, STRAFE_TIMEOUT_SEC, DRIVE_TOLERANCE_TICKS);
            }

            // STEP 8: finish the FINAL 25% of that same signed drive distance.
            if (sequenceOK && Math.abs(finalDriveDistance) > 0.0001) {
                int ticks = metersToTicks(finalDriveDistance * DRIVE_ENCODER_MULTIPLIER);
                sequenceOK = driveEncoderStep(
                        "DRIVE FINAL 25% (positive=FORWARD)",
                        ticks, ticks, ticks, ticks,
                        DRIVE_POWER, DRIVE_TIMEOUT_SEC, DRIVE_TOLERANCE_TICKS);
            }

            // STEP 9: park until the 30-second autonomous period expires.
            stopDrive();
            telemetry.addData("Auto result", sequenceOK ? "COMPLETE" : "HALTED / TIMED OUT");
            telemetry.update();
            while (opModeIsActive() && autoClock.seconds() < AUTO_DURATION_SEC) {
                telemetry.addData("Phase", "PARKED / WAITING");
                telemetry.addData("Time", "%.1f / %.1f sec",
                        autoClock.seconds(), AUTO_DURATION_SEC);
                telemetry.update();
                sleep(CONTROL_LOOP_MS);
            }
        } finally {
            // Stop is safe even if interrupted during any stage.
            stopDrive();
            stopShooter();
            servo0.setPosition(SERVO0_REST);
        }
    }

    private DcMotor initDriveMotor(String name, DcMotorSimple.Direction direction) {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPower(0.0);
        return motor;
    }

    private int metersToTicks(double distanceMeters) {
        double circumference = Math.PI * WHEEL_DIAMETER_M;
        return (int) Math.round(distanceMeters / circumference * DRIVE_TICKS_PER_WHEEL_REV);
    }

    private double rpmToTicksPerSecond(double rpm) {
        return rpm * SHOOTER_TICKS_PER_REV / 60.0;
    }

    /**
     * Run a SIGNED relative encoder movement for all four mecanum wheels.
     * RUN_TO_POSITION uses drive motor encoders, NOT Pinpoint odometry.
     */
    private boolean driveEncoderStep(String label,
                                     int flDelta, int blDelta,
                                     int frDelta, int brDelta,
                                     double power, double timeoutSeconds,
                                     int toleranceTicks) {
        if (!opModeIsActive() || autoClock.seconds() >= AUTO_DURATION_SEC) return false;

        DcMotor[] motors = {frontLeft, backLeft, frontRight, backRight};
        int[] deltas = {flDelta, blDelta, frDelta, brDelta};
        int[] targets = new int[motors.length];

        for (int i = 0; i < motors.length; i++) {
            targets[i] = motors[i].getCurrentPosition() + deltas[i];
            motors[i].setTargetPosition(targets[i]);
        }
        for (DcMotor motor : motors) {
            motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            motor.setPower(Math.abs(power));
        }

        ElapsedTime moveClock = new ElapsedTime();
        boolean reached = false;
        try {
            while (opModeIsActive() &&
                    autoClock.seconds() < AUTO_DURATION_SEC &&
                    moveClock.seconds() < timeoutSeconds) {
                reached = true;
                for (int i = 0; i < motors.length; i++) {
                    if (Math.abs(targets[i] - motors[i].getCurrentPosition()) > toleranceTicks) {
                        reached = false;
                    }
                }
                telemetry.addData("Auto phase", label);
                telemetry.addData("Time", "%.1f / %.1f sec", autoClock.seconds(), AUTO_DURATION_SEC);
                telemetry.addData("Target ticks FL/BL/FR/BR", "%d / %d / %d / %d",
                        targets[0], targets[1], targets[2], targets[3]);
                telemetry.addData("Current ticks FL/BL/FR/BR", "%d / %d / %d / %d",
                        motors[0].getCurrentPosition(), motors[1].getCurrentPosition(),
                        motors[2].getCurrentPosition(), motors[3].getCurrentPosition());
                telemetry.update();
                if (reached) break;
                sleep(CONTROL_LOOP_MS);
            }
        } finally {
            for (DcMotor motor : motors) motor.setPower(0.0);
            for (DcMotor motor : motors) motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        if (!reached) {
            telemetry.addData("Auto phase", "%s STOPPED (timeout or STOP)", label);
            telemetry.update();
        }
        return reached && opModeIsActive() && autoClock.seconds() < AUTO_DURATION_SEC;
    }

    private boolean waitForSeconds(double seconds, String label) {
        ElapsedTime phaseClock = new ElapsedTime();
        while (opModeIsActive() &&
                autoClock.seconds() < AUTO_DURATION_SEC &&
                phaseClock.seconds() < seconds) {
            telemetry.addData("Auto phase", label);
            telemetry.addData("Shooter actual RPM", "%.0f",
                    Math.abs(shooter.getVelocity()) * 60.0 / SHOOTER_TICKS_PER_REV);
            telemetry.addData("Time", "%.1f / %.1f sec", autoClock.seconds(), AUTO_DURATION_SEC);
            telemetry.update();
            sleep(CONTROL_LOOP_MS);
        }
        return opModeIsActive() &&
                autoClock.seconds() < AUTO_DURATION_SEC &&
                phaseClock.seconds() >= seconds;
    }

    private void stopDrive() {
        DcMotor[] motors = {frontLeft, backLeft, frontRight, backRight};
        for (DcMotor motor : motors) motor.setPower(0.0);
    }

    private void stopShooter() {
        shooter.setVelocity(0.0);
        shooter.setPower(0.0);
    }
}
