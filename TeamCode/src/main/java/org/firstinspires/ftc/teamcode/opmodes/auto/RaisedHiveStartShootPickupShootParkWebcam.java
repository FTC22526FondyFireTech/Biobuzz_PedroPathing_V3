package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.commands.CheckAllianceNectarOnFloor;
import org.firstinspires.ftc.teamcode.commands.CheckIfOdometryZoneTagsSeen;
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.commands.TurnToCommand;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NectarShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsysytem;
import org.firstinspires.ftc.teamcode.subsystems.WebcamSubsystem;
import org.firstinspires.ftc.teamcode.utils.AutoCommands;
import org.firstinspires.ftc.teamcode.utils.Configurables;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.FieldConstants;
import org.firstinspires.ftc.teamcode.utils.GlobalData;
import org.firstinspires.ftc.teamcode.utils.PedroPaths;

import java.util.Collections;

/*
 * {@link MecanumDriveSubsystemSimulation} instead of real hardware - no robot required.
 * Swap {@link Constants#createFollower(com.qualcomm.robotcore.hardware.HardwareMap)}
 * for {@link SimulatorConstants#createSimulatedFollower(MecanumDriveSubsystemSimulation)} and
 * everything else (Paths, FollowPathCommand, follower.update()/getPose()) works unchanged,
 * since both factories hand back a real {@code Follower}.
 */

/**
 * Used only when partner can score in the initial raised hive.
 * Robot starts at the red or blue low hive and waits until it raises before shooting.
 * Then moves to pick up from adjacent flower and shoots those before parking.
 * If hive doesn't raise before 20 seconds robot goes straight to park.
 *
 *
 *
 *
 */
@Autonomous(name = "Raised Hive Start Extended Webcam", group = "Auto")
public class RaisedHiveStartShootPickupShootParkWebcam extends CommandOpMode {
    private MecanumDriveSubsystem drive;
    private IntakeSubsystem intake;
    private PollenShooterSubsystem pss;
    private NectarShooterSubsystem nss;

    private WebcamSubsystem wcs;
    private VisionSubsysytem vss;
    private Follower follower;
    TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
    private Pose startPose, flowerApproachPose, finalApproachPose,
            parkFromStartControlPointPose, flowerPickupPose, flowerPickupRetractPose, parkPose,
            secondShootIntermediatePose, parkControlPointPose, parkPoseFromStart, secondShootPose,
            controlPointPoseSecondShoot1,
            controlPointPoseSecondShoot2,
            scoringWallFlowerApproachControlPointPose;
    private Path approachFlowerPath, pickupFlowerPath, retractFlowerPickupPath, retractFlowerPath,
            returnToStart, parkFromStartPath, moveToIntermediateSecondShootPath, moveToSecondShootPath, parkAfterSecondShootPath;

    private boolean isBlueAlliance;

    private ElapsedTime autoTimer;
    private AutoCommands ac;

    private int seqStep;
    private double distancetoTarget;
    private double targetRPMFromDistance;

    private boolean tagsSeen;

    @Override
    public void initialize() {
        super.reset();
        isBlueAlliance = GlobalData.isBlueAlliance();


        drive = new MecanumDriveSubsystem(this.hardwareMap);

        intake = new IntakeSubsystem(this.hardwareMap);

        pss = new PollenShooterSubsystem(this.hardwareMap);

        nss = new NectarShooterSubsystem(this.hardwareMap);

        vss = new VisionSubsysytem(this);
        wcs = new WebcamSubsystem(this.hardwareMap);

        ac = new AutoCommands(drive, pss, nss);

        GlobalData.autoHasRun = true;

        autoTimer = new ElapsedTime();

        setPoses();
        // Only this line differs from PedroAutoSample.initialize() - everything below is
        // identical Follower/Path/FollowPathCommand usage.

        follower = Constants.createFollower(this.hardwareMap);

        follower.setPose(startPose);

        buildPaths();


        schedule(
                ShootPickupShootPark()
        );

    }


    /**
     * BIOBUZZ: blue = red rotated 180° about field center (72,72).
     */
    static double FIELD = 144;

    public static Pose toBlue(Pose red) {
        return new Pose(
                FIELD - red.x(),
                FIELD - red.y(),
                AngleUnit.normalizeRadians(red.heading() + Math.PI));
    }

    public static Pose forAlliance(Pose redPose, boolean isBlue) {
        return isBlue ? toBlue(redPose) : redPose;
    }


    private Command ShootPickupShootPark() {
        return Commands.sequence(

                pss.setTargetRPMCommand(PollenShooterSubsystem.autoShootRPM),
                pss.runPollenShooterAtVelocityCommand(),
                new WaitUntilCommand(pss::pollenShooterAtSpeed),
                new WaitCommand(500),
                Commands.parallel(
                        shoot(),
                        Commands.sequence(
                                Commands.waitMillis(IntakeSubsystem.slowIntakeWait),
                                intake.runIntakeSlowCommand())),
                moveToPickup(),
                Commands.defer(
                        () -> Commands.deadline(
                                pickup(),
                                new CheckAllianceNectarOnFloor(wcs)),
                        Collections.emptyList()),
                Commands.defer(() -> new ConditionalCommand(
                                Commands.sequence(
                                        Commands.parallel(
                                                intake.stopIntakeCommand(),
                                                intake.armUpCommand()),
                                        Commands.waitMillis(500),
                                        moveForIntermediateSecondShoot(),
                                        pss.setTargetRPMCommand(PollenShooterSubsystem.autoShootRPM),
                                        pss.runPollenShooterAtVelocityCommand(),
                                        Commands.runOnce(() -> follower.stop()),
                                        Commands.waitMillis(500),
                                        Commands.defer(() ->
                                                buildAndRunSecondShootPathCommand().withTimeout(1000), Collections.emptyList()),
                                        shoot(),
                                        parkFromSecondShoot()),
                                Commands.sequence(
                                        Commands.parallel(
                                                intake.stopIntakeCommand(),
                                                intake.armUpCommand()),
                                        moveForMissedShoot(),
                                        pss.setTargetRPMCommand(PollenShooterSubsystem.autoShootRPM),
                                        pss.runPollenShooterAtVelocityCommand(),
                                        Commands.runOnce(() -> follower.stop()),
                                        //new AlignToPoseCommand(drive),
                                        shoot(),
                                        parkFromStart()),

                                () -> wcs.allianceNectarSeen),

                        Collections.emptyList()));
    }

    public Command moveToPickup() {
        return new FollowPathCommand(follower, approachFlowerPath);
    }

    public Command pickup() {
        return Commands.sequence(
                Commands.parallel(
                        intake.runIntakeCommand(),
                        intake.armDownCommand()),
                new WaitCommand(100),
                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(1200),
                new WaitCommand(Configurables.flowerPickupWait),
                new TurnToCommand(follower, Math.PI - Math.toRadians(10)).withTimeout(1000),
                new WaitCommand(250),
                new TurnToCommand(follower, Math.PI),
                new FollowPathCommand(follower, retractFlowerPath).setGlobalMaxPower(Configurables.flowerRetractRate),
//                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(1200),
//                new WaitCommand(Configurables.flowerPickupWait),
//                new FollowPathCommand(follower, retractFlowerPickupPath).setGlobalMaxPower(Configurables.flowerRetractRate),
//                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(Configurables.flowerPickupTimeout),
//                new WaitCommand(Configurables.flowerPickupWait),
//                new FollowPathCommand(follower, retractFlowerPickupPath).setGlobalMaxPower(Configurables.flowerRetractRate),
//                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(Configurables.flowerPickupTimeout),
//                new WaitCommand(Configurables.flowerPickupWait),
//                new FollowPathCommand(follower, retractFlowerPickupPath).setGlobalMaxPower(Configurables.flowerRetractRate),
//                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(Configurables.flowerPickupTimeout),
//                new WaitCommand(Configurables.flowerPickupWait),
//                new FollowPathCommand(follower, retractFlowerPath).setGlobalMaxPower(Configurables.flowerRetractRate),
                checkSequenceStepCommand());
    }

    public Command moveForMissedShoot() {

        return Commands.sequence(
                new FollowPathCommand(follower, returnToStart, true),
                checkSequenceStepCommand(),
                Commands.parallel(
                        intake.stopIntakeCommand(),
                        intake.armUpCommand()),
                Commands.waitMillis(500),
                // Release Pedro's end-pose hold so it doesn't override the align turn.
                Commands.runOnce(() -> follower.stop()));
        //  new AlignToPoseCommand(drive));
    }

    public Command moveForIntermediateSecondShoot() {
        return Commands.parallel(
                new FollowPathCommand(follower, moveToIntermediateSecondShootPath, false),
                intake.runIntakeCommand());
    }

    private Command shoot() {
        return Commands.parallel(
                intake.stopIntakeCommand(),
                ac.autoContinuousShootPollenCommand());
    }


    public Command parkFromStart() {
        return new FollowPathCommand(follower, parkFromStartPath, false);
    }

    public Command parkFromSecondShoot() {
        return new FollowPathCommand(follower, parkAfterSecondShootPath, false);
    }


    @Override
    public void runOpMode() throws InterruptedException {

        initialize();
        waitForStart();
        autoTimer.reset();

        while (!isStopRequested() && opModeIsActive() && GlobalData.allianceIsConfirmed) {
            run();

            follower.update();

            //telemetryM.addData("TagsSeen", vss.zoneTagsSeen);
            telemetryM.addData("OdoZone", GlobalData.getCurrentOdometryZone());
            //telemetryM.addData("CameraZone", vss.getCurrentTagZone());

//            telemetryM.addData("ENDPOSX", parkFromStartPath.endPose().x());
//            telemetryM.addData("ENDPOSX=Y", parkFromStartPath.endPose().y());
//            telemetryM.addData("ENDPOSH", parkFromStartPath.endPose().heading());
//            telemetryM.addData("ROBPOSX", drive.getPose().x());
//            telemetryM.addData("ROBPOSY", drive.getPose().y());
//            telemetryM.addData("ROBPOSH", drive.getPose().heading());
            telemetryM.addData("DistRem", follower.remainingDistance());
            telemetryM.addData("PathCompl", follower.completion());
            telemetryM.addData("Nectar Seen", wcs.allianceNectarSeen);

            telemetryM.addData("Auto Timer", autoTimer.seconds());
            telemetryM.addData("Follower Is Busy", follower.isBusy());
            telemetryM.addData("Shooting", pss.shooterServoTargetPosition == PollenShooterSubsystem.shootPosition);
            telemetryM.addData("Intake Running", intake.intakeRunning);
            telemetryM.addData("Intake Arm Down", intake.getArmPosition() == IntakeSubsystem.downPosition);
            telemetryM.addData("PollenAtSpeed", pss.pollenShooterAtSpeed());

            telemetryM.addData("SeqStep", seqStep);

            telemetryM.update(telemetry);
        }
        reset();
    }

    public void setPoses() {
        startPose = forAlliance(FieldConstants.redAudienceHiHiveStartPose, isBlueAlliance);
        flowerApproachPose = forAlliance(FieldConstants.redAllianceWallFlowerApproachPose, isBlueAlliance);
        flowerPickupPose = forAlliance(FieldConstants.redAllianceWallFlowerPickupPose, isBlueAlliance);
        flowerPickupRetractPose = forAlliance(FieldConstants.redAllianceWallFlowerPickupRetractPose, isBlueAlliance);
        parkPose = forAlliance(FieldConstants.redScoringParkPose.withX(19), GlobalData.isBlueAlliance());
        parkPoseFromStart = forAlliance(FieldConstants.redAudienceParkPoseFromStart, isBlueAlliance);
        secondShootIntermediatePose = forAlliance(FieldConstants.redScoringLoHiveApproachPose.withX(63), isBlueAlliance);
        secondShootPose = forAlliance(FieldConstants.redScoringLoHiveStartPose.withX(66), isBlueAlliance);
        parkFromStartControlPointPose = forAlliance(FieldConstants.redAllianceParkfromStartControlPointPose, isBlueAlliance);


        controlPointPoseSecondShoot1 = forAlliance(FieldConstants.raisedHiveShoot2ControlPointPose1, isBlueAlliance);
        controlPointPoseSecondShoot2 = forAlliance(FieldConstants.raisedHiveShoot2ControlPointPose2, isBlueAlliance);

        scoringWallFlowerApproachControlPointPose = GlobalData.isBlueAlliance()
                ? FieldConstants.toBlueXY(FieldConstants.scoringWallFlowerApproachControlPointPose)
                : FieldConstants.scoringWallFlowerApproachControlPointPose;

        parkControlPointPose = GlobalData.isBlueAlliance()
                ? FieldConstants.toBlueXY(FieldConstants.lowHiveStartControlPointPose)
                : FieldConstants.lowHiveStartControlPointPose;

        parkControlPointPose = GlobalData.isBlueAlliance()
                ? FieldConstants.toBlueXY(FieldConstants.lowHiveStartControlPointPose)
                : FieldConstants.lowHiveStartControlPointPose;

    }


    public void buildPaths() {
        approachFlowerPath = PedroPaths.line(startPose, flowerApproachPose);
        pickupFlowerPath = PedroPaths.line(flowerApproachPose, flowerPickupPose);
        retractFlowerPath = PedroPaths.line(flowerPickupPose, flowerApproachPose);
        retractFlowerPickupPath = PedroPaths.line(flowerPickupPose, flowerPickupRetractPose);
        returnToStart = PedroPaths.line(flowerApproachPose, startPose);
        parkFromStartPath = PedroPaths.curve(startPose, parkFromStartControlPointPose, parkPoseFromStart);
        moveToIntermediateSecondShootPath = PedroPaths.curve(flowerApproachPose,
                controlPointPoseSecondShoot1,
                controlPointPoseSecondShoot2,
                secondShootIntermediatePose);
        parkAfterSecondShootPath = PedroPaths.curve(secondShootPose, parkControlPointPose, parkPose);
    }

    public Pose getCurrentRobotPose() {
        return drive.getPose();
    }

    public Path buildSecondShootPath() {
        return PedroPaths.line(getCurrentRobotPose(), secondShootPose);
    }

    public Command buildAndRunSecondShootPathCommand() {
        Path temp = buildSecondShootPath();
        return new FollowPathCommand(follower, temp).setGlobalMaxPower(.5);
    }

    public double getDistanceToTarget(Pose targetPose, Pose robotPose) {
        double XDiff = targetPose.x() - robotPose.x();
        double YDiff = targetPose.y() - robotPose.y();
        return Math.hypot(XDiff, YDiff);
    }

    public Command checkSequenceStepCommand() {
        return Commands.runOnce(() -> seqStep++);
    }


}
