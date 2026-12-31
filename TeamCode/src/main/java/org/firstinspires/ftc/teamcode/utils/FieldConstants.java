package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class FieldConstants {

    public final static double fieldLength = 144;
    public final static double fieldWidth = 144;
    public final static double robotLength = 17.5;
    public final static double robotArmLengthAdder = 4;
    public final static double robotWidth = 18;

    public final static double flowerApproachClearance = 18;

    public final static double flowerPickupRetractDistance = 5; //5
    public static double loadZoneYLength = 24;
    public static double loadZoneXWidth = 12;
    public static double redLoadZoneYStart = 96;

    public final static double redHiveXCenter = 60;
    public final static double redScoringHiveYCenter = 90;
    public final static double redAudienceHiveYCenter = 54;
    public static PoseFactory factory = PoseFactory.radians();

    //Start Poses
    public static Pose redScoringLoHiveStartPose =
            factory.of(redHiveXCenter,
                    fieldLength - robotLength / 2, Math.PI / 2);
    public static Pose redAudienceHiHiveStartPose =
            factory.of(redHiveXCenter,
                    robotLength / 2,
                    1.5 * Math.PI);
    public static Pose redScoringCornerStartPose =
            factory.of(12, 133, Math.PI / 2);


    public static Pose redScoringLoHiveApproachPose =
            factory.of(redHiveXCenter,
                    fieldLength - robotLength / 2 - flowerApproachClearance, Math.PI / 2);

    //Park poses
    public static Pose redScoringParkPose =
            factory.of(loadZoneXWidth,
                    redLoadZoneYStart + loadZoneYLength - 2,
                    Math.PI / 2);
    public static Pose redScoringLongParkPose =
            factory.of(loadZoneXWidth,
                    redLoadZoneYStart,
                    Math.PI / 2);
    public static Pose redAudienceParkPose =
            factory.of(loadZoneXWidth + 8,
                    redLoadZoneYStart,
                    Math.PI);

    public static Pose redAudienceParkPoseFromStart =
            factory.of(loadZoneXWidth + 8,
                    redLoadZoneYStart - 8,
                    1.5 * Math.PI);


    // Flower Poses
    public static Pose redAllianceWallFlowerPose = factory.of(0, 48, 0);
    public static Pose scoringWallFlowerPose = factory.of(48, fieldLength, 0);


    //Hive targets

    public static Pose redAudienceHiveTargetPose = factory.of(redHiveXCenter, redAudienceHiveYCenter, -Math.PI / 2);
    public static Pose redScoringHiveTargetPose = factory.of(redHiveXCenter, redScoringHiveYCenter, Math.PI / 2);


    //Flower approach poses

    public static Pose scoringWallFlowerApproachPose =
            factory.of(scoringWallFlowerPose.x(),
                    fieldLength - robotLength / 2 - robotArmLengthAdder - flowerApproachClearance,
                    Math.PI / 2);

    public static Pose scoringWallFlowerPickupRetractPose =
            factory.of(scoringWallFlowerPose.x(),
                    fieldLength - robotLength / 2 - robotArmLengthAdder - flowerPickupRetractDistance,
                    Math.PI / 2);


    //Shoot poses

    public static Pose scoringWallFlowerApproachControlPointPose = factory.of(61, 101, 0);

    // Raised Hive Extended Shoot2 Control Points:
    public static Pose raisedHiveShoot2ControlPointPose1 = factory.of(39.89, 41, 0);
    public static Pose raisedHiveShoot2ControlPointPose2 = factory.of(23.33, 119.86, 0);


    public static final Pose redAllianceParkfromStartControlPointPose = factory.of(20, 36, 0);
    public static final Pose lowHiveStartControlPointPose = factory.of(62, 108, 0);

    public static Pose redAllianceWallFlowerApproachPose =
            factory.of(redAllianceWallFlowerPose.x() + robotLength / 2 + robotArmLengthAdder + flowerApproachClearance,
                    redAllianceWallFlowerPose.y(),
                    Math.PI);
    public static Pose redAllianceWallFlowerPickupPose =
            factory.of(redAllianceWallFlowerPose.x() + robotLength / 2 + robotArmLengthAdder + 4,
                    redAllianceWallFlowerPose.y(),
                    Math.PI);
    public static Pose redAllianceWallFlowerPickupRetractPose =
            factory.of(redAllianceWallFlowerPose.x() + robotLength / 2 + robotArmLengthAdder + flowerPickupRetractDistance,
                    redAllianceWallFlowerPose.y(),
                    Math.PI);


    // Flower pickup poses
    public static Pose scoringWallFlowerPickupPose =
            factory.of(scoringWallFlowerPose.x(),
                    fieldLength - robotLength / 2 - robotArmLengthAdder,
                    Math.PI / 2);
    public static Pose shimmieOnePose =
            factory.of(redAllianceWallFlowerPose.x() + robotLength / 2 + robotArmLengthAdder,
                    redAllianceWallFlowerPose.y(),
                    Math.PI - Math.toRadians(20));

    public static Pose shimmieTwoPose =
            factory.of(redAllianceWallFlowerPose.x() + robotLength / 2 + robotArmLengthAdder,
                    redAllianceWallFlowerPose.y(),
                    Math.PI + Math.toRadians(20));

    /**
     * BIOBUZZ: blue = red rotated 180° about field center (72,72).
     */
    static double FIELD = 144;

    public static Pose toBlue(Pose red) {
        return factory.of(
                FIELD - red.x(),
                FIELD - red.y(),
                AngleUnit.normalizeRadians(red.heading() + Math.PI));
    }

    public static Pose forAlliance(Pose redPose, boolean isBlue) {
        return isBlue ? toBlue(redPose) : redPose;
    }

    public static Pose toBlueXY(Pose red) {
        return factory.of(
                FIELD - red.x(),
                FIELD - red.y(),
                0);

    }

}
