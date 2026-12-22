package first.subsystems.Vision;

import java.util.function.Supplier;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform3d;

public class VisionIOPhotonVisionSim extends VisionIOPhotonVision {

	private static VisionSystemSim visionSim;

	private final Supplier<Pose2d> poseSupplier;
	//private final PhotonCameraSim cameraSim;

	public VisionIOPhotonVisionSim(String name, Transform3d robotToCamera, Supplier<Pose2d> poseSupplier) {
		super(name, robotToCamera);
		this.poseSupplier = poseSupplier;

		if (visionSim == null) {
			visionSim = new VisionSystemSim("main");
			//visionSim.addAprilTags(APRIL_TAG_FIELD_LAYOUT);
		}

		// Add sim camera
		//var cameraProperties = new SimCameraProperties();
		//cameraSim = new PhotonCameraSim(camera, cameraProperties);
		//visionSim.addCamera(cameraSim, robotToCamera);
	}

	@Override
	public void updateInputs(VisionIOInputs outputs) {
		visionSim.update(poseSupplier.get());
		super.updateInputs(outputs);
	}
}
