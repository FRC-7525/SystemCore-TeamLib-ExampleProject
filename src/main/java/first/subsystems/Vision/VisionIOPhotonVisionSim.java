package first.subsystems.Vision;

import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;
import org.photonvision.estimation.TargetModel;
import org.photonvision.simulation.VisionTargetSim;

/** IO implementation for physics sim using PhotonVision simulator. */
public class VisionIOPhotonVisionSim extends VisionIOPhotonVision {
    private static VisionSystemSim visionSim;

    /**
     * Creates a new VisionIOPhotonVisionSim.
     *
     * @param name The name of the camera.
     */
    public VisionIOPhotonVisionSim(
        String name, Transform3d robotToCamera) {
        super(name, robotToCamera);

        // Initialize the shared vision simulation and field targets once.
        if (visionSim == null) {
            visionSim = new VisionSystemSim("main");
            for (var tag : VisionConstants.APRIL_TAG_LAYOUT.getTags()) {
                visionSim.addVisionTargets(
                    new VisionTargetSim(tag.getPose(), TargetModel.kAprilTag36h11, tag.getID()));
            }
        }

        // TODO: Match resolution, calibration, frame rate, and latency to the physical cameras.
        var cameraSim = new PhotonCameraSim(camera, SimCameraProperties.PERFECT_90DEG());
        visionSim.addCamera(cameraSim, robotToCamera);
    }

    public static void updateSimulation(Pose2d robotPose) {
        if (visionSim != null) {
            visionSim.update(robotPose);
        }
    }
}

