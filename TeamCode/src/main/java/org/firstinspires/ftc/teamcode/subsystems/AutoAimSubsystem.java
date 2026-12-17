
package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class AutoAimSubsystem extends SubsystemBase {

    private final MecanumDriveSubsystem drive;

    private Telemetry telemetry;

    // ==========================================
    // BIOBUZZ HIVE COORDINATES
    // ENTER YOUR OWN FIELD POSITIONS
    // ==========================================

    // RED ALLIANCE
    private static final Pose RED_POSITIVE_Y = new Pose(48, 84, 0);
    private static final Pose RED_NEGATIVE_Y = new Pose(48, 60, 0);

    // BLUE ALLIANCE
    private static final Pose BLUE_POSITIVE_Y = new Pose(96, 84, 0);
    private static final Pose BLUE_NEGATIVE_Y = new Pose(96, 60, 0);

    // ==========================================
    // ALLIANCE SELECTION
    // ==========================================

    public enum Alliance {
        RED,
        BLUE
    }

    // Alliance should be supplied from autonomous
    private Alliance alliance = null;

    private Pose activeHive;

    // ==========================================
    // HIVE SWITCHING POSITION
    // ==========================================

    // Standard 144-inch field centerline example.
    // Verify this against your Pedro coordinate setup.
    private static final double HIVE_SWITCH_Y = 72.0;

    // ==========================================
    // PID SETTINGS
    // ==========================================

    private double kP = 0.05;
    private double kD = 0.0;

    private double maxTurnPower = 0.8;
    private double tolerance = Math.toRadians(10);

    private double previousError = 0;
    private long previousTime = 0;

    private double targetHeading;
    private double headingError;
    private double turnPower;

    private boolean aiming = false;
    private boolean aimed = false;

    public AutoAimSubsystem(MecanumDriveSubsystem drive) {
        this.drive = drive;
    }

    // ==========================================
    // SET ALLIANCE FROM AUTONOMOUS
    // ==========================================

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
        resetController();
        aimed = false;
    }

    // ==========================================
    // UPDATE AUTO AIM
    // ==========================================

    public void update() {

        if (!aiming || alliance == null) {
            turnPower = 0;
            aimed = false;
            return;
        }

        Pose robotPose = drive.getPose();

        double robotX = robotPose.x();
        double robotY = robotPose.y();

        double currentHeading = robotPose.heading();

        // ======================================
        // AUTOMATIC HIVE SELECTION
        // ======================================

        if (alliance == Alliance.RED) {

            if (robotY >= HIVE_SWITCH_Y) {
                activeHive = RED_POSITIVE_Y;
            } else {
                activeHive = RED_NEGATIVE_Y;
            }

        } else if (alliance == Alliance.BLUE) {

            if (robotY >= HIVE_SWITCH_Y) {
                activeHive = BLUE_POSITIVE_Y;
            } else {
                activeHive = BLUE_NEGATIVE_Y;
            }
        }

        // ======================================
        // CALCULATE TARGET HEADING
        // ======================================

        double targetX = activeHive.x();
        double targetY = activeHive.y();

        targetHeading = Math.atan2(
                targetY - robotY,
                targetX - robotX
        );

        headingError = normalizeAngle(
                targetHeading - currentHeading
        );

        // ======================================
        // PID CONTROLLER
        // ======================================

        long now = System.nanoTime();

        double dt = (now - previousTime) / 1e9;
        previousTime = now;

        if (dt <= 0 || dt > 0.1) {
            dt = 0.02;
        }

        double derivative = (headingError - previousError) / dt;

        turnPower = (kP * headingError)
                + (kD * derivative);

        turnPower = Math.max(
                -maxTurnPower,
                Math.min(maxTurnPower, turnPower)
        );

        aimed = Math.abs(headingError) <= tolerance;

        if (aimed) {
            turnPower = 0;
        }


        previousError = headingError;


        // ==========================================
// ROBOT POSITION TELEMETRY
// ==========================================

        if (telemetry != null) {

            telemetry.addLine("===== BIOBUZZ AUTO AIM =====");

            telemetry.addData("Alliance", alliance);

            telemetry.addData("Robot X", "%.2f", robotPose.x());
            telemetry.addData("Robot Y", "%.2f", robotPose.y());

            telemetry.addData(
                    "Robot Heading",
                    "%.2f degrees",
                    Math.toDegrees(robotPose.heading())
            );

            telemetry.addData("Hive Switch Y", HIVE_SWITCH_Y);

            telemetry.addData(
                    "Selected Hive",
                    activeHive == null ? "None" :
                            (alliance == Alliance.RED
                                    ? (robotPose.y() >= HIVE_SWITCH_Y
                                    ? "Red Positive Y" : "Red Negative Y")
                                    : (robotPose.y() >= HIVE_SWITCH_Y
                                    ? "Blue Positive Y" : "Blue Negative Y"))
            );

            telemetry.addData("Target Heading", "%.2f degrees",
                    getTargetHeadingDegrees());

            telemetry.addData("Heading Error", "%.2f degrees",
                    getHeadingErrorDegrees());

            telemetry.addData("Turn Power", "%.3f", getTurnPower());

            telemetry.addData("Aimed", aimed);

            telemetry.update();
        }
    }

    // ==========================================
    // ANGLE NORMALIZATION
    // ==========================================

    private double normalizeAngle(double angle) {
        return Math.atan2(
                Math.sin(angle),
                Math.cos(angle)
        );
    }

    // ==========================================
    // RESET PID
    // ==========================================

    private void resetController() {
        previousError = 0;
        previousTime = System.nanoTime();
        turnPower = 0;
    }

    // ==========================================
    // START / STOP
    // ==========================================

    public void startAiming() {
        if (!aiming) {
            aiming = true;
            resetController();
        }
    }

    public void stopAiming() {
        aiming = false;
        aimed = false;
        turnPower = 0;
        resetController();
    }

    // ==========================================
    // GETTERS
    // ==========================================

    public double getTurnPower() {
        return aiming ? turnPower : 0;
    }

    public boolean isAiming() {
        return aiming;
    }

    public boolean isAimed() {
        return aimed;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public Pose getActiveHive() {
        return activeHive;
    }

    public double getTargetHeadingDegrees() {
        return Math.toDegrees(targetHeading);
    }

    public double getHeadingErrorDegrees() {
        return Math.toDegrees(headingError);
    }

    // ==========================================
    // PID CONFIGURATION
    // ==========================================

    public void setToleranceDegrees(double degrees) {
        tolerance = Math.toRadians(degrees);
    }

    public void setPID(double p, double d) {
        kP = p;
        kD = d;
    }

    public void setMaxTurnPower(double power) {
        maxTurnPower = Math.abs(power);
    }

    public void setTelemetry(Telemetry telemetry) {
        this.telemetry = telemetry;
    }
}
