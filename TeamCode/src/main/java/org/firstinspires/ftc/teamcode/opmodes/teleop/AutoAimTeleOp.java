package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NectarShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenShooterSubsystem;

@TeleOp(name = "Auto Aim TeleOp", group = "Competition")
public class AutoAimTeleOp extends LinearOpMode {

    PollenShooterSubsystem pss;

    NectarShooterSubsystem nss;

    GamepadEx driverGamepad;
    private DcMotorEx frontLeft;
    private DcMotorEx frontRight;
    private DcMotorEx backLeft;
    private DcMotorEx backRight;

    private GoBildaPinpointDriver pinpoint;

    private AutoAimSubsystem autoAim;


    // CHANGE THIS BASED ON YOUR ALLIANCE





    @Override
    public void runOpMode() {



        // Initialize drivetrain
        frontLeft = hardwareMap.get(
                DcMotorEx.class, "frontLeft");

        frontRight = hardwareMap.get(
                DcMotorEx.class, "frontRight");

        backLeft = hardwareMap.get(
                DcMotorEx.class, "backLeft");

        backRight = hardwareMap.get(
                DcMotorEx.class, "backRight");

        // Motor directions
        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        backLeft.setDirection(DcMotor.Direction.REVERSE);

        // Initialize Pinpoint
        // Initialize Pinpoint
        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "pinpoint");

// Set starting position to center of field
        pinpoint.setPosition(
                new Pose2D(
                        DistanceUnit.INCH,
                        0,  // X position
                        0,  // Y position
                        AngleUnit.DEGREES,
                        0   // Heading
                )
        );
        // Initialize Auto Aim


        autoAim.setPID(0.05, 0.0);
        autoAim.setMaxTurnPower(0.8);
        autoAim.setToleranceDegrees(10);

        telemetry.addLine("Auto Aim Initialized");

        telemetry.update();


        // Initialize shooter subsystems
        pss = new PollenShooterSubsystem(hardwareMap);
        nss = new NectarShooterSubsystem(hardwareMap);

        waitForStart();

        while (opModeIsActive()) {

            // Initialize shooter subsystems
            pss = new PollenShooterSubsystem(hardwareMap);
            nss = new NectarShooterSubsystem(hardwareMap);

            if( gamepad1.right_bumper){
                        pss.runPollenShooterAtVelocityCommand();
                        nss.runNectarShooterAtVelocityCommand();
            }


            // RIGHT TRIGGER = AUTO AIM
            boolean aimingButton =
                    gamepad1.right_trigger > 0.2;

            // Update auto aim
            if (aimingButton) {

                autoAim.startAiming();
                autoAim.update();

            } else {

                autoAim.stopAiming();

            }

            // Update Pinpoint
            pinpoint.update();

// Get robot heading in radians
            double heading = pinpoint.getPosition()
                    .getHeading(AngleUnit.RADIANS);

// Driver joystick inputs
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;

// FIELD-CENTRIC TRANSFORMATION
            double rotX = x * Math.cos(-heading)
                    - y * Math.sin(-heading);

            double rotY = x * Math.sin(-heading)
                    + y * Math.cos(-heading);

// Rotation control
            double turn;

            if (aimingButton) {
                turn = autoAim.getTurnPower();
            } else {
                turn = -gamepad1.right_stick_x;
            }

// Mecanum calculations
            double denominator = Math.max(
                    Math.abs(rotY)
                            + Math.abs(rotX)
                            + Math.abs(turn), 1.0);

            double fl = (rotY + rotX + turn) / denominator;
            double bl = (rotY - rotX + turn) / denominator;
            double fr = (rotY - rotX - turn) / denominator;
            double br = (rotY + rotX - turn) / denominator;

            // Drive motors
            frontLeft.setPower(fl);
            backLeft.setPower(bl);
            frontRight.setPower(fr);
            backRight.setPower(br);

            // driver: right bumper should be start shooter


            // SHOOT WHEN AIMED
            if (aimingButton) {
                Commands.waitMillis(500);
                        pss.shootPollenCommand();
                                Commands.waitMillis(500);
                                nss.shootNectarCommand();

            }

           if( gamepad1.left_bumper){
                            pss.stopPollenShooterCommand();
                            pss.holdPollenCommand();
                            nss.holdNectarCommand();
                            nss.stopNectarShooterCommand();
           }

            // Telemetry

            telemetry.addData("Target Heading",
                    autoAim.getTargetHeadingDegrees());

            telemetry.addData("Heading Error",
                    autoAim.getHeadingErrorDegrees());

            telemetry.addData("Turn Power",
                    autoAim.getTurnPower());

            telemetry.addData("Aimed",
                    autoAim.isAimed());

            telemetry.update();
        }

        // Stop everything
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);

        autoAim.stopAiming();
    }
}
