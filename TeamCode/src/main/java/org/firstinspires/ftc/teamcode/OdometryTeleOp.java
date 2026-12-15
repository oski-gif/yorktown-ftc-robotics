package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * OdometryTeleOp - passive goBILDA Pinpoint X/Y/heading diagnostic.
 *
 * This OpMode NEVER commands the motors or servos. Move the robot BY HAND.
 * It uses the Pinpoint's built-in position calculation with correctly wired pods:
 *   X port: forward/backward pod, 89 mm RIGHT of center.
 *   Y port: left/right pod, 159 mm BEHIND center.
 *
 * Expected sensor convention when the robot starts facing its usual forward:
 *   Push robot FORWARD        -> X position and X ticks increase.
 *   Push robot LEFT           -> Y position and Y ticks increase.
 *   Turn robot LEFT (CCW)     -> heading increases in degrees.
 *   Rotate in place          -> fused X/Y should stay near zero.
 *
 * Press CROSS (A) ONLY WHILE ROBOT IS STATIONARY to zero pose and recalibrate IMU.
 * The IMU calibrates for roughly a quarter second following reset.
 */
@TeleOp(name = "Odometry Test", group = "Testing")
public class OdometryTeleOp extends LinearOpMode {

    // MUST match the sensor name in the Driver Station robot configuration.
    private static final String PINPOINT_NAME = "odometry";

    // Pinpoint's X offset = SIDEWAYS location of the FORWARD pod.
    // LEFT positive; RIGHT negative. X pod is 89 mm RIGHT -> -89 mm.
    private static final double X_POD_OFFSET_MM = -89.0;

    // Pinpoint's Y offset = FORE/AFT location of the LATERAL pod.
    // FORWARD positive; BEHIND negative. Y pod is 159 mm BEHIND -> -159 mm.
    private static final double Y_POD_OFFSET_MM = -159.0;

    // These other measured dimensions are recorded for reference.
    // They are NOT inputs to Pinpoint's 2-offset position correction:
    // X pod also sits 159 mm behind center.
    // Y pod also sits  97 mm to the LEFT of center.

    // Prior working setup uses goBILDA 4-Bar pods. Change to
    // goBILDA_SWINGARM_POD only if you have that physical pod type.
    private static final GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

    // Start with no encoder reversals, then inspect telemetry while moving BY HAND.
    // If X decreases when robot moves FORWARD, change REVERSE_X to true.
    // If Y decreases when robot moves LEFT, change REVERSE_Y to true.
    private static final boolean REVERSE_X = true;
    private static final boolean REVERSE_Y = false;

    private static final long LOOP_DELAY_MS = 20;

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        // Correct, unswapped physical wiring: X is forward, Y is lateral.
        // Unlike the old FullTeleOp localizer, do NOT swap encoder channels here.
        pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(POD_TYPE);
        pinpoint.setEncoderDirections(
                REVERSE_X ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                REVERSE_Y ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD);

        // Device must be motionless when its internal IMU is calibrated.
        pinpoint.resetPosAndIMU();

        telemetry.addLine("PINPOINT ODOMETRY TEST - NO MOTORS CONTROLLED");
        telemetry.addData("Device", PINPOINT_NAME);
        telemetry.addData("X forward pod offset", "%.0f mm (RIGHT)", X_POD_OFFSET_MM);
        telemetry.addData("Y lateral pod offset", "%.0f mm (BEHIND)", Y_POD_OFFSET_MM);
        telemetry.addData("Pod type", POD_TYPE);
        telemetry.addLine("Move robot by hand after START.");
        telemetry.addLine("FORWARD: X+    LEFT: Y+    CCW/LEFT TURN: heading+");
        telemetry.addLine("Rotate in place: X/Y should stay near zero.");
        telemetry.addLine("CROSS: zero pose + recalibrate IMU (ONLY when still).");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;

        boolean crossWasDown = false;
        boolean referenceReady = false;
        boolean headingReady = false;
        int initialTicksX = 0;
        int initialTicksY = 0;
        double lastHeadingDeg = 0.0;
        double accumulatedTurnDeg = 0.0;

        while (opModeIsActive()) {
            // Detect one press, not a continuous reset while CROSS is held.
            boolean crossDown = gamepad1.a;
            if (crossDown && !crossWasDown) {
                pinpoint.resetPosAndIMU();
                referenceReady = false;
                headingReady = false;
                accumulatedTurnDeg = 0.0;
            }
            crossWasDown = crossDown;

            // Refresh the sensor once per loop; getters use this updated data.
            pinpoint.update();

            GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
            Pose2D position = pinpoint.getPosition();
            double xM = position.getX(DistanceUnit.METER);
            double yM = position.getY(DistanceUnit.METER);
            double headingDeg = position.getHeading(AngleUnit.DEGREES);
            // SDK Pinpoint exposes velocity through separate X/Y getters.
            // Do NOT call getVelocity(): it is unavailable in some SDK versions.
            double vxMps = pinpoint.getVelX(DistanceUnit.METER);
            double vyMps = pinpoint.getVelY(DistanceUnit.METER);
            int ticksX = pinpoint.getEncoderX();
            int ticksY = pinpoint.getEncoderY();

            boolean valid = status == GoBildaPinpointDriver.DeviceStatus.READY
                    && Double.isFinite(xM) && Double.isFinite(yM)
                    && Double.isFinite(headingDeg);

            if (valid) {
                // Report signed raw encoder movement since the most recent zero.
                if (!referenceReady) {
                    initialTicksX = ticksX;
                    initialTicksY = ticksY;
                    referenceReady = true;
                }

                // Unwrap the Z-axis heading so a complete 360-degree turn is
                // easier to diagnose even if the SDK wraps heading at +/-180.
                if (!headingReady) {
                    lastHeadingDeg = headingDeg;
                    accumulatedTurnDeg = headingDeg;
                    headingReady = true;
                } else {
                    accumulatedTurnDeg += wrapDegrees(headingDeg - lastHeadingDeg);
                    lastHeadingDeg = headingDeg;
                }
            } else {
                // Do not accumulate bad/calibrating IMU readings.
                referenceReady = false;
                headingReady = false;
            }

            telemetry.addLine("=== PINPOINT SENSOR-ONLY DIAGNOSTICS ===");
            telemetry.addData("Sensor status", status);
            telemetry.addData("Data valid", valid ? "YES - READY" : "NO - check status / wait for calibration");
            telemetry.addData("Offsets X, Y", "%.0f, %.0f mm", X_POD_OFFSET_MM, Y_POD_OFFSET_MM);
            telemetry.addData("Encoder directions", "X %s / Y %s",
                    REVERSE_X ? "REVERSED" : "FORWARD",
                    REVERSE_Y ? "REVERSED" : "FORWARD");

            telemetry.addLine("--- FUSED POSITION (RELATIVE TO RESET) ---");
            telemetry.addData("X (forward +)", "%+.3f m  (%+.0f mm)", xM, xM * 1000.0);
            telemetry.addData("Y (left +)", "%+.3f m  (%+.0f mm)", yM, yM * 1000.0);
            telemetry.addData("Heading Z (CCW +)", "%+.1f deg", headingDeg);
            telemetry.addData("Total turn since zero", "%+.1f deg", accumulatedTurnDeg);
            telemetry.addData("Distance from zero", "%.3f m", Math.hypot(xM, yM));

            telemetry.addLine("--- RAW POD COUNTS ---");
            telemetry.addData("Encoder X (forward)", "%d  (delta %+d)",
                    ticksX, referenceReady ? ticksX - initialTicksX : 0);
            telemetry.addData("Encoder Y (lateral)", "%d  (delta %+d)",
                    ticksY, referenceReady ? ticksY - initialTicksY : 0);

            telemetry.addLine("--- FUSED FIELD VELOCITY ---");
            telemetry.addData("Vx (forward world)", "%+.3f m/s", vxMps);
            telemetry.addData("Vy (left world)", "%+.3f m/s", vyMps);

            telemetry.addLine("--- TESTS (PUSH BY HAND) ---");
            telemetry.addLine("1) Forward 0.5 m -> X ~+0.5, Y ~0, heading ~0");
            telemetry.addLine("2) Left 0.5 m -> Y ~+0.5, X ~0, heading ~0");
            telemetry.addLine("3) CCW turn 90 deg -> heading ~+90, X/Y ~0");
            telemetry.addLine("4) CROSS resets (robot MUST be stationary)");
            telemetry.update();

            sleep(LOOP_DELAY_MS);
        }
    }

    private static double wrapDegrees(double angle) {
        while (angle > 180.0) angle -= 360.0;
        while (angle < -180.0) angle += 360.0;
        return angle;
    }
}
