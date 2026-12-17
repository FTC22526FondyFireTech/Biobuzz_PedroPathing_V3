package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.util.Timing;

import org.firstinspires.ftc.teamcode.commands.AimAtLLTXCommand;
import org.firstinspires.ftc.teamcode.commands.AlignToPoseCommand;
import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.subsystems.AutoAimSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NectarShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsysytem;
import org.firstinspires.ftc.teamcode.utils.Configurables;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.FieldConstants;
import org.firstinspires.ftc.teamcode.utils.GPTrig;
import org.firstinspires.ftc.teamcode.utils.GlobalData;
import org.firstinspires.ftc.teamcode.utils.PedroPaths;

import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;

@TeleOp(name = "Teleop", group = "Teleop")
//@Disabled

public class TeleopOpmode extends CommandOpMode {

    TelemetryManager telemetryM;
    GamepadEx driverGamepad;

    GPTrig leftTrigger;
    GPTrig rightTrigger;

    GamepadEx codriverGamepad;
    MecanumDriveSubsystem drive;
    VisionSubsysytem vss;

    AutoAimSubsystem autoAim;
    IntakeSubsystem intake;

    PollenShooterSubsystem pss;
    NectarShooterSubsystem nss;


    //For Red Alliance put robot in the red driver scoring side corner facing the blue driver side
    private final Pose redResetOdometry =
            new Pose(FieldConstants.robotLength / 2,
                    FieldConstants.fieldLength - FieldConstants.robotWidth / 2,
                    0);
    //For Blue Alliance put robot in the blue driver audience side corner facing the blue driver side
    private final Pose blueResetOdometry = new Pose(
            FieldConstants.fieldWidth - FieldConstants.robotLength / 2,
            FieldConstants.robotWidth / 2, 0);

    private Pose resetOdometry = Pose.zero();

    private Follower follower;


    static String f3(double v) {
        return String.format(Locale.US, "%.3f", v);
    }

    static String f1(double v) {
        return String.format(Locale.US, "%.1f", v);
    }

    static String f0(double v) {
        return String.format(Locale.US, "%.0f", v);
    }

    static String f3M2I(double v) {
        return String.format(Locale.US, "%.3f", v * 39.37);
    }

    Timing.Timer readCamera;
    long readMilliSecs = 250;

    @Override
    public void initialize() {

        drive = new MecanumDriveSubsystem(this.hardwareMap, Pose.zero());

        autoAim = new AutoAimSubsystem(drive);

        autoAim.setToleranceDegrees(10);

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        telemetryM.update(telemetry);

        readCamera = new Timing.Timer(readMilliSecs, TimeUnit.MILLISECONDS);

        readCamera.start();

//If starting in Teleop without alliance being set in Auto, force red alliance
        if (!GlobalData.isBlueAlliance() && !GlobalData.isRedAlliance())
            GlobalData.setRedAlliance();

        if (GlobalData.isRedAlliance()) {
            resetOdometry = redResetOdometry;
        } else {
            resetOdometry = blueResetOdometry;
        }
        //If auto has been run, set robot pose to last known pose from auto
        if (GlobalData.autoHasRun) {
            drive.setPose(GlobalData.robotPose);
            GlobalData.autoHasRun = false;
        }

        driverGamepad = new GamepadEx(gamepad1);
        codriverGamepad = new GamepadEx(gamepad2);


//        drive.setDefaultCommand(new DriveCommand(drive,
//                () -> driverGamepad.getLeftY(),
//                () -> -driverGamepad.getLeftX(),
//                () -> driverGamepad.getRightX()));


        drive.setDefaultCommand(new DriveCommand(drive,
                () -> driverGamepad.getLeftY(),
                () -> -driverGamepad.getLeftX(),

                () -> autoAim.isAiming()
                        ? autoAim.getTurnPower()
                        : driverGamepad.getRightX()
        ));

        vss = new VisionSubsysytem(this);

        pss = new PollenShooterSubsystem(this.hardwareMap);

        nss = new NectarShooterSubsystem(this.hardwareMap);

        intake = new IntakeSubsystem(this.hardwareMap);

        follower = Constants.createFollower(this.hardwareMap);

        driverGamepad.getGamepadButton(GamepadKeys.Button.BACK)
                .whileActiveOnce(GlobalData.toggleAllianceCommand());

        driverGamepad.getGamepadButton(GamepadKeys.Button.START)
                .whileActiveOnce(drive.setPoseCommand(resetOdometry));
        //  .whenPressed(drive.setPoseCommand(FieldConstants.redAudienceHiHiveStartPose));

        //Triggers

        leftTrigger = new GPTrig(driverGamepad, GPTrig.Side.LEFT);
        rightTrigger = new GPTrig(driverGamepad, GPTrig.Side.RIGHT);

        // drive: left trigger should be intake
        leftTrigger.whenActive(intake.runIntakeCommand())
                .whenInactive(intake.stopIntakeCommand())
                .whenInactive(intake.armUpCommand());

        driverGamepad.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(Commands.defer(() -> (
                                //intake.stepArmPositionCommand()),
                                intake.toggleArmPositionCommand()),
                        Collections.emptyList()));

//        driverGamepad.getGamepadButton(GamepadKeys.Button.X)
//                .whileHeld(Commands.sequence(
//                        intake.armDownCommand(),
//                        Commands.waitMillis(250),
//                        intake.armFlowerCommand(),
//                        Commands.waitMillis(250)));

        // driver: right bumper should be start shooter
        driverGamepad.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER).whenPressed(Commands.parallel(
                        pss.runPollenShooterAtVelocityCommand(),
                        nss.runNectarShooterAtVelocityCommand()))
                .whileHeld(Commands.defer(() ->
                                new AlignToPoseCommand(drive, () -> driverGamepad.getLeftY(), () -> -driverGamepad.getLeftX()),
                        Collections.emptyList()));


        // driver: right trigger should be run shooter
        rightTrigger.whenActive(

                Commands.parallel(
                        Commands.sequence(
                                pss.teleopShootOnePollenCommand(),
                                pss.teleopShootOnePollenCommand(),
                                pss.teleopShootOnePollenCommand(),
                                pss.teleopShootOnePollenCommand()),

                        Commands.sequence(
                                Commands.waitMillis(500),
                                nss.shootNectarCommand())));

//
//        rightTrigger.whenInactive(
//                Commands.parallel(
//
//                        pss.holdPollenCommand(),
//                        nss.holdNectarCommand()));


        // RIGHT TRIGGER: AUTO-AIM AND SHOOT KEEP PLEASEEEEEEEEEE!

//        rightTrigger.whenActive(
//                        Commands.sequence(
//                                pss.shootPollenCommand(),
//                                Commands.waitMillis(250),
//                                nss.shootNectarCommand())
//
//        );


        rightTrigger.whenInactive(

                Commands.parallel(

                        Commands.runOnce(() -> autoAim.stopAiming()),

                        pss.holdPollenCommand(),
                        nss.holdNectarCommand()
                )
        );


        rightTrigger.and(driverGamepad.getGamepadButton(GamepadKeys.Button.X))
                .whenActive(
                        nss.shootNectarCommand())
                .whenInactive(
                        Commands.parallel(
                                pss.holdPollenCommand(),
                                nss.holdNectarCommand()));

        // driver: left bumper should be stop shooter
        driverGamepad.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(Commands.parallel(
                        pss.stopPollenShooterCommand(),
                        pss.holdPollenCommand(),
                        nss.holdNectarCommand(),
                        nss.stopNectarShooterCommand()));

        driverGamepad.getGamepadButton(GamepadKeys.Button.B)
                .whileHeld(Commands.defer(() ->
                                new AlignToPoseCommand(drive, () -> driverGamepad.getLeftY(), () -> -driverGamepad.getLeftX()),
                        Collections.emptyList()));


        driverGamepad.getGamepadButton(GamepadKeys.Button.Y)
                .whenPressed(
                        Commands.defer
                                (() -> Commands.sequence(
                                                Commands.runOnce(() -> follower.setPose(drive.getPose())),
                                                new FollowPathCommand(follower,
                                                        PedroPaths.line(drive.getPose(), GlobalData.getActiveStartPose()),
                                                        false)),
                                        // new AlignToPoseCommand(drive)),
                                        Collections.emptyList()));


//        driverGamepad.getGamepadButton(
//                        GamepadKeys.Button.X)
//                .whenPressed(
//                        Commands.sequence(
//                                Commands.parallel(
//                                        nss.shootOneNectarCommand(), pss.shootOnePollenCommand()),
//                                Commands.waitMillis(1000),
//                                Commands.parallel(nss.shootOneNectarCommand(), pss.shootOnePollenCommand()),
//                                Commands.waitMillis(1000),
//                                Commands.parallel(nss.shootOneNectarCommand(), pss.shootOnePollenCommand())));


        double rpmChange = 10;
        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_UP)
                .whenPressed(pss.changePollenTargetRPMCommand(rpmChange));
        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
                .whenPressed(pss.changePollenTargetRPMCommand(-rpmChange));
        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(nss.changeNectarTargetRPMCommand(rpmChange));
        driverGamepad.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(nss.changeNectarTargetRPMCommand(-rpmChange));
    }

    @Override
    public void runOpMode() throws InterruptedException {

        initialize();

        waitForStart();

//        while (!isStopRequested() && opModeIsActive()) {
//            run();
//
//            telemetryM.addData("IsBusy", follower.isBusy());

        while (!isStopRequested() && opModeIsActive()) {
            run();

            autoAim.update();

            telemetryM.addData("IsBusy", follower.isBusy());

            double dist = 0;
            double angle = 0;
            dist = getDistanceToTarget(GlobalData.getActiveHiveTargetPose(), drive.getPose());
            angle = getAngleToTarget(GlobalData.getActiveHiveTargetPose(), drive.getPose());

            if (Configurables.showDriveTelemetry)
                drive.showTelemetry(telemetryM);
            if (Configurables.showPollenTelemetry)
                pss.showTelemetry(telemetryM);
            if (Configurables.showNectarTelemetry)
                nss.showTelemetry(telemetryM);
            if (Configurables.showIntakeTelemetry)
                intake.showTelemetry(telemetryM);
            if (Configurables.showVisionTelemetry)
                vss.showTelemetry(telemetryM);

            if (!Configurables.showDriveTelemetry && !Configurables.showPollenTelemetry && !Configurables.showNectarTelemetry
                    && !Configurables.showIntakeTelemetry && !Configurables.showVisionTelemetry) {


                telemetryM.addData("Alliance", GlobalData.getAlliance());

                autoAim = new AutoAimSubsystem(drive);

                autoAim.setTelemetry(telemetry);

                double batteryVolts = pss.getBatteryVoltage();

                telemetryM.addData("Battery Volts", f1(batteryVolts));
                telemetryM.addData("PollenActRPM", f0(pss.getPollenShooterRPM()));
                telemetryM.addData("Pollen Amps", f1(pss.getPollenCurrent()));

                telemetryM.addData("NectarActRPM", f0(nss.getNectarShooterRPM()));
                telemetryM.addData("Nectar Amps", f1(nss.getNectarCurrent()));

                telemetryM.addData("Target Distance Inches", f0(dist));
                telemetryM.addData("Target Angle Degrees", f0(angle));
                telemetryM.addData("Odometry Zone", GlobalData.getCurrentOdometryZone());
                telemetryM.addData("Vision Zone", vss.isInCurrentZone(vss.getFiducialResults()));
                telemetryM.addData("Vision Tags Seen", vss.getZoneTagsSeen());
            }


            telemetryM.addData("Auto Aim Active", autoAim.isAiming());
            telemetryM.addData("Auto Aim Aligned", autoAim.isAimed());
            telemetryM.addData("Auto Aim Error", f1(autoAim.getHeadingErrorDegrees()));
            telemetryM.addData("Auto Aim Target", f1(autoAim.getTargetHeadingDegrees()));


            telemetryM.update(telemetry);

            if (readCamera.done()) {
                boolean zoneCheck = checkOdometryZoneSameAsVisionZone(vss);
                readCamera.start();
            }
        }
        reset();
    }


    public double getAngleToTarget(Pose targetPose, Pose robotPose) {
        double XDiff = targetPose.x() - robotPose.x();
        double YDiff = targetPose.y() - robotPose.y();
        return Math.toDegrees(Math.atan2(YDiff, XDiff));
    }

    public double getDistanceToTarget(Pose targetPose, Pose robotPose) {
        double XDiff = targetPose.x() - robotPose.x();
        double YDiff = targetPose.y() - robotPose.y();
        return Math.hypot(XDiff, YDiff);
    }

    public boolean checkOdometryZoneSameAsVisionZone(VisionSubsysytem vss) {
        List<LLResultTypes.FiducialResult> llResults = vss.getFiducialResults();
        vss.updateCurrentTagZone(llResults);
        return GlobalData.getCurrentOdometryZone() == vss.getCurrentTagZone();
    }


}