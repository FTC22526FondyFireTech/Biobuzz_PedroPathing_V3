package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public class Configurables {

    public static double flowerPickupRate = 0.5;
    public static double flowerRetractRate = 0.75;
    public static long flowerPickupTimeout = 750; //750
    public static long flowerPickupWait = 250;


    //Telemetry
    public static boolean showPoseTelemetry = false;
    public static boolean showEncoderTelemetry = false;
    public static boolean showMotorTelemetry = false;
    public static boolean showDebugTelemetry = false;

    public static boolean showPollenTelemetry = false;
    public static boolean showPollenDebug = false;
    public static boolean showNectarTelemetry = false;
    public static boolean showNectarDebug = false;
    public static boolean showIntakeTelemetry = false;
    public static boolean showVisionTelemetry = false;
    public static boolean showDriveTelemetry = false;

    public static boolean doSimulation = false;

    public static boolean hiveHasFallenSim = false;

    public static boolean hiveRaisedSim = false;


}
