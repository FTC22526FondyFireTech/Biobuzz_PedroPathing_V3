package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.camerastream.PanelsCameraStream;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.CV.BiobuzzBallPipeline_1;
import org.firstinspires.ftc.teamcode.subsystems.WebcamSubsystem;
import org.firstinspires.ftc.teamcode.utils.GlobalData;

public class CheckAllianceNectarOnFloor extends CommandBase {

    public int redNectarCount, blueNectarCount;
    private TelemetryManager telemetryM;
    private WebcamSubsystem wcs;
    private PanelsCameraStream pcs;
    private GamepadEx driverGamepad;

    public CheckAllianceNectarOnFloor(WebcamSubsystem wcs) {
        this.wcs = wcs;
    }

    @Override
    public void initialize() {
        pcs = PanelsCameraStream.INSTANCE;
        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
        pcs.startStream(wcs.webcam, 20);
    }


    @Override
    public void execute() {
        redNectarCount = wcs.getCount(BiobuzzBallPipeline_1.BallColor.RED);
        blueNectarCount = wcs.getCount(BiobuzzBallPipeline_1.BallColor.BLUE);

        wcs.allianceNectarSeen = false;
        if (GlobalData.isRedAlliance() && redNectarCount >= 1 || GlobalData.isBlueAlliance() && blueNectarCount >= 1) {
            wcs.allianceNectarSeen = true;
        }
    }

    @Override
    public void end(boolean interrupted) {
    }

    @Override
    public boolean isFinished() {
        return wcs.allianceNectarSeen;
    }
}
