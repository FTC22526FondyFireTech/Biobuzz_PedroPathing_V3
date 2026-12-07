package org.firstinspires.ftc.teamcode.simulator.opmodes.auto;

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

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.simulator.SimulatorConstants;
import org.firstinspires.ftc.teamcode.simulator.commands.AlignToPoseCommandSim;
import org.firstinspires.ftc.teamcode.simulator.commands.AutoCommandsSim;
import org.firstinspires.ftc.teamcode.simulator.drivetrains.MecanumDriveSubsystemSimulation;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NectarShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenShooterSubsystem;
import org.firstinspires.ftc.teamcode.utils.Configurables;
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
@Autonomous(name = "Sim Raised Hive Start Extended", group = "Sim")

@Disabled
public class RaisedHiveStartPickupShootParkSim extends CommandOpMode {
    private MecanumDriveSubsystemSimulation driveSim;
    private IntakeSubsystem intake;
    private PollenShooterSubsystem pss;
    private NectarShooterSubsystem nss;
    //  private VisionSubsysytem vss;
    private Follower follower;
    TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
    private Pose startPose, flowerApproachPose,
            parkFromStartControlPointPose, flowerPickupPose, flowerPickupRetractPose, parkPose,
            secondShootStep1Pose, secondShootStep2Pose, parkControlPointPose, parkPoseFromStart, secondShootPose,
            controlPointPoseSecondShoot1,
            scoringWallFlowerApproachControlPointPose;
    private Path approachFlowerPath, pickupFlowerPath, retractFlowerPickupPath, retractFlowerPath, returnToStart, parkFromStartPath,
            moveToStep1SecondShootPath, moveToStep2SecondShootPath, moveToSecondShootPath, parkAfterSecondShootPath;


    private boolean isBlueAlliance;

    private ElapsedTime autoTimer;
    private AutoCommandsSim acSim;

    private int seqStep;
    private double distancetoTarget;
    private double targetRPMFromDistance;

    public boolean hiveHasFallen = true;

    @Override
    public void initialize() {
        super.reset();
        isBlueAlliance = GlobalData.isBlueAlliance();


        driveSim = new MecanumDriveSubsystemSimulation(this);

        intake = new IntakeSubsystem(this.hardwareMap);
        pss = new PollenShooterSubsystem(this.hardwareMap);

        nss = new NectarShooterSubsystem(this.hardwareMap);

        acSim = new AutoCommandsSim(driveSim, pss, nss);

        GlobalData.autoHasRun = true;

        autoTimer = new ElapsedTime();

        setPoses();

        // Only this line differs from PedroAutoSample.initialize() - everything below is
        // identical Follower/Path/FollowPathCommand usage.


        follower = SimulatorConstants
                .createSimulatedFollower(driveSim);

        follower.setPose(startPose);
        follower.hold(startPose);

        buildPaths();
        hiveHasFallen = false;


        schedule(
                ShootPickupShootPark());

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
                Commands.parallel(
                        shoot(),
                        Commands.sequence(
                                Commands.waitMillis(IntakeSubsystem.slowIntakeWait),
                                intake.runIntakeSlowCommand())),
                Commands.waitMillis(2000),//check hive fallen
                pickup(),
                Commands.defer(() -> new ConditionalCommand(
                                Commands.sequence(
                                        Commands.parallel(
                                                intake.stopIntakeCommand(),
                                                intake.armUpCommand()),
                                        Commands.waitMillis(500),
                                        moveForStep1SecondShoot(),
                                        Commands.runOnce(() -> follower.stop()),
                                        checkSequenceStepCommand(),
                                        Commands.waitMillis(500),
                                        moveForStep2SecondShoot(),
                                        moveToShoot(),
                                        shoot(),

                                        checkSequenceStepCommand(),
                                        //    Commands.waitUntil(()->!follower.isBusy()),
                                        Commands.runOnce(() -> follower.stop()),
                                        checkSequenceStepCommand(),
                                        shoot(),
                                        checkSequenceStepCommand(),
                                        parkFromSecondShoot()),
                                Commands.sequence(
                                        moveForMissedShoot(),
                                        Commands.runOnce(() -> follower.stop()),
                                        shoot(),
                                        parkFromStart()),

                                () -> Configurables.hiveHasFallenSim),

                        Collections.emptyList()));
    }


    public Command pickup() {
        return Commands.sequence(
                Commands.parallel(
                        checkSequenceStepCommand(),
                        new FollowPathCommand(follower, approachFlowerPath),
                        intake.runIntakeCommand(),
                        intake.armDownCommand()),
                checkSequenceStepCommand(),
                new WaitCommand(100),
                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(Configurables.flowerPickupTimeout),
                new WaitCommand(Configurables.flowerPickupWait),
                new FollowPathCommand(follower, retractFlowerPickupPath).setGlobalMaxPower(Configurables.flowerRetractRate),
                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(Configurables.flowerPickupTimeout),
                new WaitCommand(Configurables.flowerPickupWait),
                new FollowPathCommand(follower, retractFlowerPickupPath).setGlobalMaxPower(Configurables.flowerRetractRate),
                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(Configurables.flowerPickupTimeout),
                new WaitCommand(Configurables.flowerPickupWait),
                new FollowPathCommand(follower, retractFlowerPickupPath).setGlobalMaxPower(Configurables.flowerRetractRate),
                new FollowPathCommand(follower, pickupFlowerPath).setGlobalMaxPower(Configurables.flowerPickupRate).withTimeout(Configurables.flowerPickupTimeout),
                new WaitCommand(Configurables.flowerPickupWait),
                new FollowPathCommand(follower, retractFlowerPath).setGlobalMaxPower(Configurables.flowerRetractRate),
                checkSequenceStepCommand());
    }


    public Command moveForMissedShoot() {
        return Commands.sequence(
                new FollowPathCommand(follower, returnToStart, true),
                Commands.parallel(
                        intake.stopIntakeCommand(),
                        intake.armUpCommand()),
                Commands.waitMillis(500),
                // Release Pedro's end-pose hold so it doesn't override the align turn.
                Commands.runOnce(() -> follower.stop()));
    }

    public Command moveForStep1SecondShoot() {
        return new FollowPathCommand(follower, moveToStep1SecondShootPath, false);
    }

    public Command moveForStep2SecondShoot() {
        return new FollowPathCommand(follower, moveToStep2SecondShootPath, false);
    }

    public Command moveToShoot() {
        return new FollowPathCommand(follower, moveToSecondShootPath, true).setGlobalMaxPower(.25);
    }

    private Command shoot() {
        return acSim.autoShootPollenCommand();
    }


    public Command parkFromStart() {
        return new FollowPathCommand(follower, parkFromStartPath, false);
    }

    public Command parkFromSecondShoot() {
        return new FollowPathCommand(follower, parkAfterSecondShootPath, false).setGlobalMaxPower(.5);
    }


    @Override
    public void runOpMode() throws InterruptedException {

        initialize();
        waitForStart();
        autoTimer.reset();

        while (!isStopRequested() && opModeIsActive() && GlobalData.allianceIsConfirmed && autoTimer.seconds() <= 30) {
            run();

            follower.update();

//            distancetoTarget = getDistanceToTarget(GlobalData.getActiveHiveTargetPose(), driveSim.getOdometry().getRobotPose());
//            telemetryM.addData("RC", driveSim.isRobotCentric());
//            targetRPMFromDistance = grpmpollenfd.getPollenRPMFromDistanceSim(distancetoTarget);


//            telemetryM.addData("ENDPOSX", parkFromStartPath.endPose().x());
//            telemetryM.addData("ENDPOSX=Y", parkFromStartPath.endPose().y());
//            telemetryM.addData("ENDPOSH", parkFromStartPath.endPose().heading());
            telemetryM.addData("ROBPOSX", driveSim.getOdometry().getX());
            telemetryM.addData("ROBPOSY", driveSim.getOdometry().getY());
            telemetryM.addData("ROBPOSH", driveSim.getOdometry().getHeading());
//            telemetryM.addData("DistRem", follower.remainingDistance());
//            telemetryM.addData("PathCompl", follower.completion());


            telemetryM.addData("Auto Timer", autoTimer.seconds());
            telemetryM.addData("Follower Is Busy", follower.isBusy());
            telemetryM.addData("Shooting", pss.shooterServoTargetPosition == PollenShooterSubsystem.shootPosition);
            telemetryM.addData("Intake Running", intake.intakeRunning);
            telemetryM.addData("Intake Arm Down", intake.getArmPosition() == IntakeSubsystem.downPosition);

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
        parkPose = forAlliance(FieldConstants.redScoringParkPose.withX(14), GlobalData.isBlueAlliance());
        parkPoseFromStart = forAlliance(FieldConstants.redAudienceParkPoseFromStart, isBlueAlliance);
        secondShootStep1Pose = forAlliance(new Pose(
                FieldConstants.redAllianceWallFlowerPickupRetractPose.x(), FieldConstants.redScoringLoHiveApproachPose.y(), FieldConstants.redAllianceWallFlowerPickupPose.heading()), isBlueAlliance);
        secondShootStep2Pose = forAlliance(FieldConstants.redScoringLoHiveApproachPose, isBlueAlliance);

        secondShootPose = forAlliance(FieldConstants.redScoringLoHiveStartPose, isBlueAlliance);
        parkFromStartControlPointPose = forAlliance(FieldConstants.redAllianceParkfromStartControlPointPose, isBlueAlliance);


        controlPointPoseSecondShoot1 = forAlliance(FieldConstants.raisedHiveShoot2ControlPointPose1, isBlueAlliance);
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
        moveToStep1SecondShootPath = PedroPaths.curve(flowerApproachPose, controlPointPoseSecondShoot1, secondShootStep1Pose);
        moveToStep2SecondShootPath = PedroPaths.line(secondShootStep1Pose, secondShootStep2Pose);
        moveToSecondShootPath = PedroPaths.line(secondShootStep2Pose, secondShootPose);
        parkAfterSecondShootPath = PedroPaths.curve(secondShootPose, parkControlPointPose, parkPose);

    }

    public Pose getCurrentRobotPose() {
        return driveSim.getOdometry().getRobotPose();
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
