package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.Commands;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NectarShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenShooterSubsystem;

public class AutoCommands {

    private final MecanumDriveSubsystem drive;


    private final PollenShooterSubsystem pss;
    private final NectarShooterSubsystem nss;

    private final double startShootRPM = 5000;


    public AutoCommands(MecanumDriveSubsystem drive, PollenShooterSubsystem pss, NectarShooterSubsystem nss) {
        this.drive = drive;
        this.pss = pss;
        this.nss = nss;
    }

    public Command autoShootPollenCommand() {
        return
                new ConditionalCommand(
                        autoSingleShootFourPollenCommand(),
                        autoContinuousShootPollenCommand(),
                        () -> pss.usePollenSingleShoot);
    }

    public Command autoContinuousShootPollenCommand() {
        return Commands.sequence(
                pss.shootPollenCommand(),
                new WaitCommand(pss.autoShootFourTime),
                pss.holdPollenCommand(),
                pss.stopPollenShooterCommand());
    }

    public Command autoSingleShootFourPollenCommand() {
        return Commands.sequence(
                singleShootFourPollenCommand(),
                pss.stopPollenShooterCommand());
    }

    public Command singleShootFourPollenCommand() {
        return Commands.sequence(
                pss.shootOnePollenCommand(),
                pss.shootOnePollenCommand(),
                pss.shootOnePollenCommand(),
                pss.shootOnePollenCommand());
    }



    public Command autoShootNectarCommand() {
        return
                new ConditionalCommand(
                        autoSingleShootFourNectarCommand(),
                        autoContinuousShootNectarCommand(),
                        () -> nss.useNectarSingleShoot);
    }

    public Command autoContinuousShootNectarCommand() {
        return Commands.sequence(
                nss.shootNectarCommand(),
                new WaitCommand(nss.autoShootFourTime),
                nss.holdNectarCommand(),
                nss.stopNectarShooterCommand());
    }

    public Command autoSingleShootFourNectarCommand() {
        return Commands.sequence(
                singleShootFourNectarCommand(),
                nss.stopNectarShooterCommand());
    }

    public Command singleShootFourNectarCommand() {
        return Commands.sequence(
                nss.shootOneNectarCommand(),
                nss.shootOneNectarCommand(),
                nss.shootOneNectarCommand(),
                nss.shootOneNectarCommand());
    }


    public double getDistanceToTarget(Pose targetPose, Pose robotPose) {
        double XDiff = targetPose.x() - robotPose.x();
        double YDiff = targetPose.y() - robotPose.y();
        return Math.sqrt(Math.pow(XDiff, 2) - Math.pow(YDiff, 2));
    }

    public double getDistanceFromOdometry() {
        return getDistanceToTarget(GlobalData.getActiveHiveTargetPose(), drive.getPose());
    }


    public Command pollenShootUsingDistanceCommand(double distance) {

        return Commands.sequence(
                pss.runPollenShooterAtVelocityCommand(),
                new WaitUntilCommand(pss::pollenShooterAtSpeed),
                pss.shootPollenCommand(),
                new WaitCommand(2000),
                pss.holdPollenCommand(),
                pss.stopPollenShooterCommand());
    }

    public Command nectarShootUsingDistanceCommand() {
        double distance = getDistanceFromOdometry();
        nss.setTargetRPM(nss.getTargetRPMFromDistance(distance));
        return Commands.sequence(
                nss.runNectarShooterAtVelocityCommand(),
                new WaitUntilCommand(nss::nectarShooterAtSpeed),
                nss.shootNectarCommand(),
                new WaitCommand(2000),
                nss.holdNectarCommand(),
                nss.stopNectarShooterCommand());
    }

}

