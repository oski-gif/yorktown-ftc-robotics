package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * Range TeleOp
 *
 * SHOOTER:
 * R2 must be held AND one RPM preset button must be held.
 *
 * R2 + D-Pad Left   = 3500 RPM
 * R2 + D-Pad Down   = 3650 RPM
 * R2 + D-Pad Right  = 3800 RPM
 * R2 + D-Pad Up     = 3950 RPM
 * R2 + Create/Share = 4100 RPM
 *
 * Releasing R2 OR the preset button stops the shooter.
 *
 * SERVO:
 * Hold Triangle = actuate servo approximately 50 degrees
 * Release Triangle = return servo to rest
 */
@TeleOp(name = "Range TeleOp", group = "Test")
public class RangeTeleOp extends LinearOpMode {

    // ------------------------------------------------------------
    // ROBOT CONFIGURATION NAMES
    // ------------------------------------------------------------

    private static final String SHOOTER_NAME = "motor11";
    private static final String SERVO_NAME = "servo0";


    // ------------------------------------------------------------
    // SHOOTER SETTINGS
    // ------------------------------------------------------------

    /*
     * goBILDA 5203 6000 RPM motor
     * Encoder resolution: 28 ticks per revolution
     */
    private static final double SHOOTER_TICKS_PER_REV = 28.0;

    private static final double RPM_LEFT  = 3500.0;
    private static final double RPM_DOWN  = 3650.0;
    private static final double RPM_RIGHT = 3800.0;
    private static final double RPM_UP    = 3950.0;
    private static final double RPM_MAX   = 4100.0;

    /*
     * Prevent tiny accidental R2 readings from enabling shooter.
     */
    private static final double TRIGGER_DEADZONE = 0.05;


    // ------------------------------------------------------------
    // SERVO SETTINGS
    // ------------------------------------------------------------

    /*
     * Assuming approximately 180 degrees of servo travel:
     *
     * 50 / 180 = 0.278
     *
     * This can be adjusted later after physical testing.
     */
    private static final double SERVO_REST_POSITION = 0.0;
    private static final double SERVO_ACTUATED_POSITION = 50.0 / 180.0;


    // ------------------------------------------------------------
    // HARDWARE
    // ------------------------------------------------------------

    private DcMotorEx shooter;
    private Servo servo0;


    // ------------------------------------------------------------
    // MAIN OPMODE
    // ------------------------------------------------------------

    @Override
    public void runOpMode() {

        // --------------------------------------------------------
        // SHOOTER INITIALIZATION
        // --------------------------------------------------------

        shooter = hardwareMap.get(
                DcMotorEx.class,
                SHOOTER_NAME
        );

        /*
         * Shooter direction was physically tested and needs
         * to run in REVERSE.
         */
        shooter.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        /*
         * Use encoder feedback for closed-loop RPM control.
         */
        shooter.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        /*
         * Allow shooter wheel to coast when turned off.
         */
        shooter.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );


        // --------------------------------------------------------
        // SERVO INITIALIZATION
        // --------------------------------------------------------

        servo0 = hardwareMap.get(
                Servo.class,
                SERVO_NAME
        );

        servo0.setPosition(
                SERVO_REST_POSITION
        );


        // --------------------------------------------------------
        // READY TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("RANGE TELEOP READY");
        telemetry.addLine("");

        telemetry.addLine("--- Shooter ---");
        telemetry.addLine("Hold R2 + one preset:");
        telemetry.addLine("");
        telemetry.addLine("D-Pad Left  = 3500 RPM");
        telemetry.addLine("D-Pad Down  = 3650 RPM");
        telemetry.addLine("D-Pad Right = 3800 RPM");
        telemetry.addLine("D-Pad Up    = 3950 RPM");
        telemetry.addLine("Create      = 4100 RPM");

        telemetry.addLine("");
        telemetry.addLine("--- Servo ---");
        telemetry.addLine("Triangle = actuate servo");

        telemetry.update();


        // --------------------------------------------------------
        // WAIT FOR START
        // --------------------------------------------------------

        waitForStart();

        if (isStopRequested()) {
            return;
        }


        // --------------------------------------------------------
        // TELEOP LOOP
        // --------------------------------------------------------

        while (opModeIsActive()) {

            updateShooter();
            updateServo();

            telemetry.update();

            sleep(20);
        }


        // --------------------------------------------------------
        // STOP EVERYTHING
        // --------------------------------------------------------

        shooter.setVelocity(0);
        shooter.setPower(0);

        servo0.setPosition(
                SERVO_REST_POSITION
        );
    }


    // ============================================================
    // SHOOTER
    // ============================================================

    private void updateShooter() {

        /*
         * Shooter only becomes enabled if R2 is pressed
         * beyond the trigger deadzone.
         */
        boolean r2Held =
                gamepad1.right_trigger > TRIGGER_DEADZONE;


        // --------------------------------------------------------
        // DETERMINE RPM PRESET
        // --------------------------------------------------------

        double selectedRPM = 0.0;
        String selectedPreset = "NONE";


        /*
         * Create/Share gets highest priority if multiple
         * preset buttons happen to be pressed.
         */
        if (gamepad1.share) {

            selectedRPM = RPM_MAX;
            selectedPreset = "CREATE / MAX";

        } else if (gamepad1.dpad_up) {

            selectedRPM = RPM_UP;
            selectedPreset = "UP";

        } else if (gamepad1.dpad_right) {

            selectedRPM = RPM_RIGHT;
            selectedPreset = "RIGHT";

        } else if (gamepad1.dpad_down) {

            selectedRPM = RPM_DOWN;
            selectedPreset = "DOWN";

        } else if (gamepad1.dpad_left) {

            selectedRPM = RPM_LEFT;
            selectedPreset = "LEFT";
        }


        // --------------------------------------------------------
        // REQUIRE BOTH R2 AND AN RPM PRESET
        // --------------------------------------------------------

        double targetRPM;

        if (r2Held && selectedRPM > 0.0) {

            targetRPM = selectedRPM;

        } else {

            targetRPM = 0.0;
        }


        // --------------------------------------------------------
        // CONVERT RPM TO ENCODER TICKS / SECOND
        // --------------------------------------------------------

        double targetTicksPerSecond =
                (targetRPM / 60.0)
                        * SHOOTER_TICKS_PER_REV;


        // --------------------------------------------------------
        // CLOSED-LOOP VELOCITY CONTROL
        // --------------------------------------------------------

        shooter.setVelocity(
                targetTicksPerSecond
        );


        // --------------------------------------------------------
        // READ ACTUAL SHOOTER SPEED
        // --------------------------------------------------------

        double actualTicksPerSecond =
                shooter.getVelocity();

        double actualRPM =
                Math.abs(
                        (actualTicksPerSecond
                                / SHOOTER_TICKS_PER_REV)
                                * 60.0
                );

        double rpmError =
                targetRPM - actualRPM;


        // --------------------------------------------------------
        // SHOOTER TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("--- Shooter ---");

        telemetry.addData(
                "R2",
                "%.2f",
                gamepad1.right_trigger
        );

        telemetry.addData(
                "R2 Enabled",
                r2Held ? "YES" : "NO"
        );

        telemetry.addData(
                "Preset",
                selectedPreset
        );

        telemetry.addData(
                "Selected RPM",
                "%.0f",
                selectedRPM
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
                rpmError
        );

        telemetry.addData(
                "Encoder Velocity",
                "%.0f ticks/sec",
                actualTicksPerSecond
        );
    }


    // ============================================================
    // SERVO
    // ============================================================

    private void updateServo() {

        /*
         * PS5 Triangle = gamepad1.y
         *
         * Hold Triangle:
         * servo moves approximately 50 degrees.
         *
         * Release Triangle:
         * servo returns to rest.
         */
        boolean servoActuated =
                gamepad1.y;

        double servoPosition =
                servoActuated
                        ? SERVO_ACTUATED_POSITION
                        : SERVO_REST_POSITION;

        servo0.setPosition(
                servoPosition
        );


        // --------------------------------------------------------
        // SERVO TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("");
        telemetry.addLine("--- Servo ---");

        telemetry.addData(
                "Triangle",
                servoActuated
                        ? "PRESSED"
                        : "Released"
        );

        telemetry.addData(
                "Servo [" + SERVO_NAME + "]",
                "Position %.3f",
                servoPosition
        );
    }
}