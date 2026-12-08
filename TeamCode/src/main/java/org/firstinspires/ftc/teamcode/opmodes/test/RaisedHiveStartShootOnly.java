package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.commands.AlignToPoseCommand;
import org.firstinspires.ftc.teamcode.commands.FollowPathCommand;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NectarShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsysytem;
import org.firstinspires.ftc.teamcode.utils.AutoCommands;
import org.firstinspires.ftc.teamcode.utils.Configurables;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.FieldConstants;
import org.firstinspires.ftc.teamcode.utils.GlobalData;
import org.firstinspires.ftc.teamcode.utils.PedroPaths;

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
@Autonomous(name = "Raised Hive Start Shoot Only", group = "Test")
//@Disabled
public class RaisedHiveStartShootOnly extends CommandOpMode {

    private MecanumDriveSubsystem drive;
    private IntakeSubsystem intake;
    private PollenShooterSubsystem pss;
    private NectarShooterSubsystem nss;
    private VisionSubsysytem vss;
    private Follower follower;
    TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
    private Pose startPose;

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

        ac = new AutoCommands(drive, pss, nss);



        GlobalData.autoHasRun = true;

        autoTimer = new ElapsedTime();
        startPose = forAlliance(FieldConstants.redAudienceHiHiveStartPose, isBlueAlliance);


        // Only this line differs from PedroAutoSample.initialize() - everything below is
        // identical Follower/Path/FollowPathCommand usage.

        follower = Constants.createFollower(this.hardwareMap);

        follower.setPose(startPose);

        follower.hold(startPose);



        schedule(
                ShootOnly()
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


    private Command ShootOnly() {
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
                Commands.none());
    }



    private Command shoot() {
        return ac.autoShootCommand();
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
            telemetryM.addData("Pollen RPM", f0(pss.getPollenShooterRPM()));
            telemetryM.addData("Pollen Amps", f1(pss.getPollenCurrent()));

            telemetryM.addData("PollenAtSpeed", pss.pollenShooterAtSpeed());

            telemetryM.addData("RobPosX", f1(drive.getPose().x()));
            telemetryM.addData("RobPosY", f1(drive.getPose().y()));
            telemetryM.addData("RobPosH", f1(drive.getPose().heading()));

            telemetryM.update(telemetry);
        }
        reset();
    }





}
