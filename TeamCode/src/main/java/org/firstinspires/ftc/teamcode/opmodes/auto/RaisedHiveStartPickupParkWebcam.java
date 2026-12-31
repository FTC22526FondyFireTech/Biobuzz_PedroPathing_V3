package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.commands.CheckAllianceNectarOnFloor;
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
import java.util.Locale;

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
@Autonomous(name = "Raised Hive Start Basic Webcam", group = "Auto")
public class RaisedHiveStartPickupParkWebcam extends CommandOpMode {

    private MecanumDriveSubsystem drive;
    private IntakeSubsystem intake;
    private PollenShooterSubsystem pss;
    private NectarShooterSubsystem nss;
    private VisionSubsysytem vss;

    private WebcamSubsystem wcs;
    private Follower follower;
    TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
    private Pose startPose, flowerApproachPose, controlPointPose, flowerPickupPose, flowerPickupRetractPose,
            parkPose, parkPoseFromStart;

    private Path approachFlowerPath, pickupFlowerPath, retractFlowerPickupPath, retractFlowerPath,
            returnToStart, parkPath, parkFromStartPath;

    private boolean isBlueAlliance;

    private ElapsedTime autoTimer;
    private AutoCommands ac;

    private int seqStep;

    static String f3(double v) {
        return String.format(Locale.US, "%.3f", v);
    }

    static String f1(double v) {
        return String.format(Locale.US, "%.1f", v);
    }

    static String f0(double v) {
        return String.format(Locale.US, "%.0f", v);
    }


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
        startPose = forAlliance(FieldConstants.redAudienceHiHiveStartPose, isBlueAlliance);
        flowerApproachPose = forAlliance(FieldConstants.redAllianceWallFlowerApproachPose, isBlueAlliance);
        flowerPickupPose = forAlliance(FieldConstants.redAllianceWallFlowerPickupPose, isBlueAlliance);
        flowerPickupRetractPose = forAlliance(FieldConstants.redAllianceWallFlowerPickupRetractPose, isBlueAlliance);

        parkPose = forAlliance(FieldConstants.redAudienceParkPose, isBlueAlliance);
        parkPoseFromStart = forAlliance(FieldConstants.redAudienceParkPoseFromStart, isBlueAlliance);

        controlPointPose = forAlliance(FieldConstants.redAllianceParkfromStartControlPointPose, isBlueAlliance);


        // Only this line differs from PedroAutoSample.initialize() - everything below is
        // identical Follower/Path/FollowPathCommand usage.

        follower = Constants.createFollower(this.hardwareMap);

        follower.setPose(startPose);

        follower.hold(startPose);


        buildPaths();
        //    hiveHasFallen = false;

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
                Commands.waitMillis(500),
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
                intake.stopIntakeCommand(),
                intake.armUpCommand(),
                Commands.waitMillis(500),
                Commands.defer(
                        () -> Commands.either(
                                park(),
                                Commands.sequence(
                                        moveForMissedShoot(),
                                        pss.setTargetRPMCommand(PollenShooterSubsystem.autoShootRPM),
                                        pss.runPollenShooterAtVelocityCommand(),
                                        new WaitUntilCommand(pss::pollenShooterAtSpeed),
                                        Commands.waitMillis(500),
                                        shoot(),
                                        parkFromStart()),

                                () -> wcs.allianceNectarSeen),
                        Collections.emptyList()));
    }

    public Command park() {
        return new FollowPathCommand(follower, parkPath, false);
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
                new TurnToCommand(follower, Math.PI - Math.toRadians(10)).withTimeout(500),
                new WaitCommand(100),
                new TurnToCommand(follower, Math.PI + Math.toRadians(10)).withTimeout(500),
                new WaitCommand(Configurables.flowerPickupWait),
                new TurnToCommand(follower, Math.PI),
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
                new FollowPathCommand(follower, retractFlowerPath).setGlobalMaxPower(Configurables.flowerRetractRate),
                checkSequenceStepCommand());
    }

    public Command moveForMissedShoot() {

        return Commands.sequence(
                new FollowPathCommand(follower, returnToStart, true),
                checkSequenceStepCommand(),
                Commands.parallel(
                        intake.stopIntakeCommand(),
                        intake.armUpCommand()),
                Commands.waitMillis(50),
                // Release Pedro's end-pose hold so it doesn't override the align turn.
                Commands.runOnce(() -> follower.stop()));
        //  new AlignToPoseCommand(drive));
    }


    private Command shoot() {
        return ac.autoContinuousShootPollenCommand();
    }


    public Command parkFromStart() {
        return new FollowPathCommand(follower, parkFromStartPath, false);
    }


    @Override
    public void runOpMode() throws InterruptedException {

        initialize();
        waitForStart();
        autoTimer.reset();

        while (!isStopRequested() && opModeIsActive() && GlobalData.allianceIsConfirmed) {
            run();

            follower.update();

            double batteryVolts = pss.getBatteryVoltage();

            telemetryM.addData("Battery Volts", f1(batteryVolts));
            telemetryM.addData("Alliance", GlobalData.getAlliance());
            telemetryM.addData("Pollen RPM", pss.getPollenShooterRPM());
            telemetryM.addData("PollenAtSpeed", pss.pollenShooterAtSpeed());
            telemetryM.addData("Nectar Seen", wcs.allianceNectarSeen);


            //telemetryM.addData("TagsSeen", vss.zoneTagsSeen);
            telemetryM.addData("OdoZone", GlobalData.getCurrentOdometryZone());
            //telemetryM.addData("CameraZone", vss.getCurrentTagZone());

            telemetryM.addData("RobPosX", drive.getPose().x());
            telemetryM.addData("RobPosY", drive.getPose().y());
            telemetryM.addData("RobPosH", drive.getPose().heading());
            telemetryM.addData("DistRem", follower.remainingDistance());
            telemetryM.addData("PathComplete", follower.completion());

            telemetryM.addData("Follower Is Busy", follower.isBusy());
            telemetryM.addData("Intake Running", intake.intakeRunning);
            telemetryM.addData("Intake Arm Down", intake.getArmPosition() == IntakeSubsystem.downPosition);

            telemetryM.update(telemetry);
        }
        reset();
    }

    public void buildPaths() {

        approachFlowerPath = PedroPaths.line(startPose, flowerApproachPose);
        pickupFlowerPath = PedroPaths.line(flowerApproachPose, flowerPickupPose);
        retractFlowerPath = PedroPaths.line(flowerPickupPose, flowerApproachPose);
        retractFlowerPickupPath = PedroPaths.line(flowerPickupPose, flowerPickupRetractPose);
        parkPath = PedroPaths.line(flowerApproachPose, parkPose);
        returnToStart = PedroPaths.line(flowerApproachPose, startPose);
        parkFromStartPath = PedroPaths.curve(startPose, controlPointPose, parkPoseFromStart);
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
