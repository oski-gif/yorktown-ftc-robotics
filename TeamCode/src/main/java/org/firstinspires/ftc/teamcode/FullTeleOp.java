package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

/*
 * Full TeleOp
 *
 * DRIVE:
 * Left stick       - drive / strafe
 * Right stick X    - turn
 * LB               - precision mode (0.3)
 * RB               - fast mode (0.8)
 *
 * MECHANISMS:
 * L2               - intake at 100% power
 * R2               - shooter RPM control
 * Triangle         - actuate servo
 *
 * SHOOTER:
 * R2 = 0%   -> 0 RPM target
 * R2 = 50%  -> 3000 RPM target
 * R2 = 100% -> 6000 RPM target
 */
@TeleOp(name = "Full TeleOp", group = "One")
public class FullTeleOp extends LinearOpMode {

    // ------------------------------------------------------------
    // ROBOT CONFIGURATION NAMES
    // ------------------------------------------------------------

    private static final String FRONT_LEFT_NAME  = "motor0";
    private static final String BACK_LEFT_NAME   = "motor1";
    private static final String FRONT_RIGHT_NAME = "motor2";
    private static final String BACK_RIGHT_NAME  = "motor3";

    private static final String INTAKE_NAME = "motor10";
    private static final String SHOOTER_NAME = "motor11";
    private static final String SERVO_NAME = "servo0";


    // ------------------------------------------------------------
    // DRIVE SETTINGS
    // ------------------------------------------------------------

    private static final double NORMAL_SPEED = 0.6;
    private static final double PRECISION_SPEED = 0.3;
    private static final double FAST_SPEED = 0.8;

    private static final double STRAFE_CORRECTION = 1.1;
    private static final double STICK_DEADZONE = 0.05;


    // ------------------------------------------------------------
    // INTAKE SETTINGS
    // ------------------------------------------------------------

    private static final double INTAKE_SPEED = 1.0;

    // Treat very small accidental trigger readings as zero
    private static final double TRIGGER_DEADZONE = 0.05;


    // ------------------------------------------------------------
    // SHOOTER SETTINGS
    // ------------------------------------------------------------

    /*
     * goBILDA 5203 6000 RPM motor:
     *
     * Gear ratio: 1:1
     * Encoder resolution: 28 ticks per output revolution
     */
    private static final double SHOOTER_MAX_RPM = 6000.0;
    private static final double SHOOTER_TICKS_PER_REV = 28.0;


    // ------------------------------------------------------------
    // SERVO SETTINGS
    // ------------------------------------------------------------

    /*
     * Servo.setPosition() uses a value from 0.0 to 1.0.
     *
     * We do not yet know the exact servo model/range.
     * 0.5 is therefore our INITIAL TEST position.
     *
     * We can adjust this after seeing how far the servo actually moves.
     */
    private static final double SERVO_REST_POSITION = 0.0;
    private static final double SERVO_ACTUATED_POSITION = 0.5;


    // ------------------------------------------------------------
    // HARDWARE
    // ------------------------------------------------------------

    private DcMotor frontLeft;
    private DcMotor backLeft;
    private DcMotor frontRight;
    private DcMotor backRight;

    private DcMotor intake;

    /*
     * DcMotorEx is used for the shooter because it gives us
     * setVelocity() and getVelocity().
     */
    private DcMotorEx shooter;

    private Servo servo0;


    // ------------------------------------------------------------
    // MAIN OPMODE
    // ------------------------------------------------------------

    @Override
    public void runOpMode() {

        // --------------------------------------------------------
        // DRIVETRAIN INITIALIZATION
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
        // INTAKE INITIALIZATION
        // --------------------------------------------------------

        /*
         * motor10 has no encoder wire.
         *
         * We therefore use RUN_WITHOUT_ENCODER and never attempt
         * to reset or read an intake encoder.
         */
        intake = initIntakeMotor(
                INTAKE_NAME,
                DcMotorSimple.Direction.FORWARD
        );


        // --------------------------------------------------------
        // SHOOTER INITIALIZATION
        // --------------------------------------------------------

        /*
         * motor11 HAS its encoder connected.
         *
         * RUN_USING_ENCODER allows the REV Hub to perform
         * closed-loop velocity control.
         */
        shooter = initShooterMotor(
                SHOOTER_NAME,
                DcMotorSimple.Direction.FORWARD
        );


        // --------------------------------------------------------
        // SERVO INITIALIZATION
        // --------------------------------------------------------

        servo0 = hardwareMap.get(
                Servo.class,
                SERVO_NAME
        );

        // Begin with the servo in its resting position
        servo0.setPosition(SERVO_REST_POSITION);


        // --------------------------------------------------------
        // READY TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("FULL TELEOP READY");
        telemetry.addLine("");

        telemetry.addLine("--- Drive ---");
        telemetry.addLine("Left stick: drive / strafe");
        telemetry.addLine("Right stick X: turn");
        telemetry.addLine("LB: precision (0.3)");
        telemetry.addLine("RB: fast (0.8)");

        telemetry.addLine("");

        telemetry.addLine("--- Mechanisms ---");
        telemetry.addLine("L2: intake");
        telemetry.addLine("R2: shooter RPM");
        telemetry.addLine("Triangle: servo");

        telemetry.update();


        // --------------------------------------------------------
        // WAIT FOR MATCH START
        // --------------------------------------------------------

        waitForStart();

        if (isStopRequested()) {
            return;
        }


        // --------------------------------------------------------
        // TELEOP LOOP
        // --------------------------------------------------------

        while (opModeIsActive()) {

            updateDrive();
            updateIntake();
            updateShooter();
            updateServo();

            telemetry.update();

            sleep(20);
        }


        // --------------------------------------------------------
        // STOP EVERYTHING
        // --------------------------------------------------------

        stopAllMotors();

        servo0.setPosition(SERVO_REST_POSITION);
    }


    // ============================================================
    // DRIVE
    // ============================================================

    private void updateDrive() {

        // FTC joystick Y axis is inverted
        double y = -gamepad1.left_stick_y;

        // Slight mecanum strafe compensation
        double x =
                gamepad1.left_stick_x
                        * STRAFE_CORRECTION;

        // Right stick controls rotation
        double rotation =
                gamepad1.right_stick_x;


        // --------------------------------------------------------
        // LEFT STICK DEADZONE
        // --------------------------------------------------------

        double magnitude =
                Math.hypot(x, y);

        if (magnitude > 0) {

            double scale =
                    applyDeadzone(
                            magnitude,
                            STICK_DEADZONE
                    ) / magnitude;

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
        // DRIVE SPEED MODE
        // --------------------------------------------------------

        double speed;
        String mode;

        /*
         * Precision wins if both bumpers are held.
         */
        if (gamepad1.left_bumper) {

            speed = PRECISION_SPEED;
            mode = "Precision";

        } else if (gamepad1.right_bumper) {

            speed = FAST_SPEED;
            mode = "Fast";

        } else {

            speed = NORMAL_SPEED;
            mode = "Normal";
        }


        // --------------------------------------------------------
        // MECANUM DRIVE CALCULATIONS
        // --------------------------------------------------------

        double fl =
                y + x + rotation;

        double bl =
                y - x + rotation;

        double fr =
                y - x - rotation;

        double br =
                y + x - rotation;


        // --------------------------------------------------------
        // NORMALIZE MOTOR POWERS
        // --------------------------------------------------------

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


        // --------------------------------------------------------
        // SEND POWER TO MOTORS
        // --------------------------------------------------------

        frontLeft.setPower(fl);
        backLeft.setPower(bl);
        frontRight.setPower(fr);
        backRight.setPower(br);


        // --------------------------------------------------------
        // DRIVE TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("--- Drive ---");

        telemetry.addData(
                "Mode",
                "%s (%.2f)",
                mode,
                speed
        );

        telemetry.addData(
                "Stick",
                "x %.2f | y %.2f | rot %.2f",
                x,
                y,
                rotation
        );

        telemetry.addData(
                "FL [" + FRONT_LEFT_NAME + "]",
                "pwr %5.2f | enc %d",
                fl,
                frontLeft.getCurrentPosition()
        );

        telemetry.addData(
                "BL [" + BACK_LEFT_NAME + "]",
                "pwr %5.2f | enc %d",
                bl,
                backLeft.getCurrentPosition()
        );

        telemetry.addData(
                "FR [" + FRONT_RIGHT_NAME + "]",
                "pwr %5.2f | enc %d",
                fr,
                frontRight.getCurrentPosition()
        );

        telemetry.addData(
                "BR [" + BACK_RIGHT_NAME + "]",
                "pwr %5.2f | enc %d",
                br,
                backRight.getCurrentPosition()
        );
    }


    // ============================================================
    // INTAKE
    // ============================================================

    private void updateIntake() {

        /*
         * L2 controls the intake.
         *
         * For now this is ON/OFF:
         *
         * L2 released -> 0%
         * L2 pressed  -> 100%
         */
        boolean intakeHeld =
                gamepad1.left_trigger
                        > TRIGGER_DEADZONE;

        double intakePower =
                intakeHeld
                        ? INTAKE_SPEED
                        : 0.0;

        intake.setPower(intakePower);


        // --------------------------------------------------------
        // INTAKE TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("");

        telemetry.addLine("--- Intake ---");

        telemetry.addData(
                "L2",
                "%.2f",
                gamepad1.left_trigger
        );

        telemetry.addData(
                "Intake [" + INTAKE_NAME + "]",
                "Power %.2f",
                intakePower
        );

        /*
         * No encoder telemetry here because motor10
         * does not have an encoder connected.
         */
    }


    // ============================================================
    // SHOOTER
    // ============================================================

    private void updateShooter() {

        /*
         * R2 is an analog trigger from 0.0 to 1.0.
         */
        double shooterTrigger =
                gamepad1.right_trigger;


        /*
         * Remove tiny accidental trigger readings.
         *
         * Then rescale the usable trigger range back to 0 -> 1.
         */
        if (shooterTrigger < TRIGGER_DEADZONE) {

            shooterTrigger = 0.0;

        } else {

            shooterTrigger =
                    (shooterTrigger - TRIGGER_DEADZONE)
                            / (1.0 - TRIGGER_DEADZONE);
        }


        // --------------------------------------------------------
        // CALCULATE TARGET RPM
        // --------------------------------------------------------

        double targetRPM =
                shooterTrigger
                        * SHOOTER_MAX_RPM;


        /*
         * DcMotorEx.setVelocity() uses encoder ticks per second.
         *
         * Convert:
         *
         * RPM -> revolutions/sec -> ticks/sec
         */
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
        // MEASURE ACTUAL RPM
        // --------------------------------------------------------

        double actualTicksPerSecond =
                shooter.getVelocity();

        double actualRPM =
                (actualTicksPerSecond
                        / SHOOTER_TICKS_PER_REV)
                        * 60.0;


        /*
         * Display positive RPM regardless of which physical
         * motor direction we eventually choose.
         */
        actualRPM =
                Math.abs(actualRPM);


        double rpmError =
                targetRPM - actualRPM;


        // --------------------------------------------------------
        // SHOOTER TELEMETRY
        // --------------------------------------------------------

        telemetry.addLine("");

        telemetry.addLine("--- Shooter ---");

        telemetry.addData(
                "R2",
                "%.2f",
                gamepad1.right_trigger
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
         * For the first test:
         *
         * Hold Triangle -> actuated position
         * Release       -> rest position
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
                "Position %.2f",
                servoPosition
        );
    }


    // ============================================================
    // MOTOR INITIALIZATION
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


    /*
     * Intake initialization.
     *
     * NO ENCODER.
     */
    private DcMotor initIntakeMotor(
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
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        return motor;
    }


    /*
     * Shooter initialization.
     *
     * DcMotorEx allows direct encoder velocity control.
     */
    private DcMotorEx initShooterMotor(
            String name,
            DcMotorSimple.Direction direction
    ) {

        DcMotorEx motor =
                hardwareMap.get(
                        DcMotorEx.class,
                        name
                );

        motor.setDirection(
                direction
        );

        /*
         * Velocity regulation requires encoder feedback.
         */
        motor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        /*
         * FLOAT is intentional for the shooter.
         *
         * When R2 is released, the flywheel can coast down rather
         * than aggressively electrically braking.
         */
        motor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        return motor;
    }


    // ============================================================
    // STOP
    // ============================================================

    private void stopAllMotors() {

        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);

        intake.setPower(0);

        shooter.setVelocity(0);
        shooter.setPower(0);
    }


    // ============================================================
    // DEADZONE FUNCTION
    // ============================================================

    private static double applyDeadzone(
            double value,
            double deadzone
    ) {

        if (Math.abs(value) < deadzone) {
            return 0.0;
        }

        return Math.signum(value)
                * (Math.abs(value) - deadzone)
                / (1.0 - deadzone);
    }
}