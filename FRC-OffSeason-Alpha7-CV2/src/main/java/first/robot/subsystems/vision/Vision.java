// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.subsystems.vision;

import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.networktables.DoubleArraySubscriber;
import org.wpilib.networktables.IntegerSubscriber;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.TimestampedDoubleArray;

import static org.wpilib.units.Units.Rotation;

import java.util.Optional;

public class Vision extends SubsystemBase {
    
    private final String cameraName;
    private final DoubleArraySubscriber botPoseSubMT1;
    private final DoubleArraySubscriber botPoseSubMT2;
    private final DoubleArraySubscriber targetPoseCameraSpaceSub;
    private final DoubleArraySubscriber targetPoseRobotSpaceSub;
    private final DoubleArraySubscriber rawFidicialsSub; //raw tag data used for single tag data grabbing
    private final IntegerSubscriber tidSub;

    /** Creates a new Vision. */
    public Vision(String cameraName) {
        this.cameraName = cameraName;
        NetworkTable table = NetworkTableInstance.getDefault().getTable(cameraName);

        botPoseSubMT1 = table.getDoubleArrayTopic("botpose_wpiblue").subscribe(new double[0]);
        botPoseSubMT2 = table.getDoubleArrayTopic("botpose_org_wpiblue").subscribe(new double[0]);

        tidSub = table.getIntegerTopic("tid").subscribe(-1);
        targetPoseCameraSpaceSub = table.getDoubleArrayTopic("targetpose_cameraspace").subscribe(new double[0]);
        targetPoseRobotSpaceSub = table.getDoubleArrayTopic("robotpose_cameraspace").subscribe(new double[0]);
        rawFidicialsSub = table.getDoubleArrayTopic("rawfiducials").subscribe(new double[0]);



    }

    @Override
    public void periodic() {
        // This method will be called once per scheduler run
    }

    public record VisionEstimate(Pose2d pose2d, double timeStampSeconds, int tagCount) {}

    public record SingleTagData(int tagId, double txDegrees, double tyDegrees, double distanceToCameraMeters, double distanctoRobotMeters, double ambiguity) {}
    //ambiguity is like how confident limelight is in the correct tag. (lower = better)

    public Optional<VisionEstimate> getEstimatePoseGlobal() {
        TimestampedDoubleArray mostRecentEntry = botPoseSubMT2.getAtomic();
        double[] data = mostRecentEntry.value;

        //assure valid data and pass along if AprilTag count is there

        if (data.length < 8 || data[7] < 1) {
            return Optional.empty();
        }

        Pose2d pose = new Pose2d(data[0], data[1], Rotation2d.fromDegrees(data[5])
        );

        double latencySeconds = data[6] / 1000;
        double timeStamp = (mostRecentEntry.timestamp / 1000000.0) - latencySeconds;
        int tagCount = (int) data[7];

        return Optional.of(new VisionEstimate(pose, timeStamp, tagCount));

    }

    public Optional<SingleTagData> getTagDataById(int targetID) {
        double[] raw = rawFidicialsSub.get();

        //for some reason fid is a single double array where each tag is 7 data points. So we skip by 7 each time
        for (int i = 0; i + 6 < raw.length; i += 7) {
            int id = (int) raw[i];
            if (id == targetID) {
                return Optional.of(new SingleTagData(
                    id,
                    raw[i + 1], 
                    raw[i + 2], 
                    raw[i + 4], 
                    raw[i + 5], 
                    raw[i + 6] 
                    ));
            }
        }

        return Optional.empty();
    }
}
