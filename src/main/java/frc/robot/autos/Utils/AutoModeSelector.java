package frc.robot.autos.Utils;

import choreo.auto.AutoChooser;
import choreo.auto.AutoFactory;
import choreo.auto.AutoTrajectory;
import choreo.trajectory.TrajectorySample;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.RobotConstants;
import frc.robot.autos.Main.ATrenchR1;
import frc.robot.autos.Main.Trench2L1C;
import frc.robot.autos.Main.Trench2R1C;
import frc.robot.autos.Main.TrenchBumpL2C;
import frc.robot.autos.Main.TrenchBumpL2C2;
import frc.robot.autos.Main.TrenchBumpR2C;
import frc.robot.autos.Main.TrenchBumpR2C2;
import frc.robot.autos.Main.TrenchL1C;
import frc.robot.autos.Main.TrenchR1C;
import frc.robot.autos.Secondary.ADBackL2C;
import frc.robot.autos.Secondary.Trench2L2C;
import frc.robot.autos.Secondary.Trench2R2C;
import frc.robot.autos.Secondary.TrenchL2C;
import frc.robot.autos.Secondary.TrenchR2C;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;

public class AutoModeSelector {
	private final AutoChooser mAutoChooser = new AutoChooser();
	private String mPreviousAutoName = "";
	private final AutoFactory mFactory;

	/**
	 * Maps each display name → a constructor that produces an {@link AutoModeBase}.
	 * Using a LinkedHashMap keeps insertion order in the chooser.
	 */
	private final Map<String, Function<AutoFactory, AutoModeBase>> mAutoMap = new LinkedHashMap<>();

	public AutoModeSelector(AutoFactory factory) {
		this.mFactory = factory;
		
/*1*/	mAutoMap.put("TrenchR2C",f -> new TrenchR2C(f));
		mAutoMap.put("TrenchL2C",f -> new TrenchL2C(f));
		mAutoMap.put("TrenchR1C",f -> new TrenchR1C(f));
		mAutoMap.put("TrenchL1C",f -> new TrenchL1C(f));
		mAutoMap.put("ADBackL2C",f -> new ADBackL2C(f));
		mAutoMap.put("TrenchBumpR2C",f -> new TrenchBumpR2C(f));
		mAutoMap.put("TrenchBumpL2C",f -> new TrenchBumpL2C(f));
		mAutoMap.put("Trench2R2C",f -> new Trench2R2C(f));
		mAutoMap.put("Trench2L2C",f -> new Trench2L2C(f));
/*10*/	mAutoMap.put("Trench2R1C",f -> new Trench2R1C(f));
		mAutoMap.put("Trench2L1C",f -> new Trench2L1C(f));
		mAutoMap.put("TrenchBumpR2C2",f -> new TrenchBumpR2C2(f));
		mAutoMap.put("TrenchBumpL2C2",f -> new TrenchBumpL2C2(f));
		mAutoMap.put("ATrenchR1",f -> new ATrenchR1(f));
		// ─────────────────────────────────────────────────────────────────────

		// Add every registered auto into the chooser in one loop
		for (Map.Entry<String, Function<AutoFactory, AutoModeBase>> entry : mAutoMap.entrySet()) {
			final String name = entry.getKey();
			final Function<AutoFactory, AutoModeBase> ctor = entry.getValue();
			mAutoChooser.addRoutine(name, () -> ctor.apply(factory).getRoutine());
		}

		SmartDashboard.putData(mAutoChooser);
	}

	public Command getSelectedCommand() {
		return mAutoChooser.selectedCommandScheduler();
	}

	public AutoChooser getAutoChooser() {
		return mAutoChooser;
	}

	/**
	 * Returns {@code true} once per selection change (call every periodic cycle
	 * or at whatever rate you want to check).
	 */
	public boolean onChanged() {
		String currentName = mAutoChooser.selectedCommand().getName();
		if (!currentName.equals(mPreviousAutoName)) {
			mPreviousAutoName = currentName;
			return true;
		}
		return false;
	}

	/**
	 * Builds a temporary instance of the currently-selected auto, collects all
	 * {@link Pose2d} samples from every trajectory it declares, and returns a
	 * subsampled (reduced) array suitable for logging.
	 *
	 * <p>Stride controls density: {@code stride = 5} keeps roughly every 5th
	 * sample (~100 ms resolution for a 20 ms trajectory loop).
	 *
	 * @param stride take 1 sample per every {@code stride} samples (min 1)
	 * @return reduced Pose2d array, or empty if the auto is unknown/has no paths
	 */
	public Pose2d[] getSelectedTrajectoryPreview(int stride) {
		Function<AutoFactory, AutoModeBase> ctor = mAutoMap.get(mPreviousAutoName);
		if (ctor == null) return new Pose2d[0];

		// Instantiate a fresh copy just to read trajectory sample data.
		// The constructor registers trajectories via AutoModeBase.trajectory().
		AutoModeBase tempAuto = ctor.apply(mFactory);

		// Collect all sample Pose2ds across every trajectory in the auto
		List<Pose2d> allPoses = new ArrayList<>();
		for (AutoTrajectory traj : tempAuto.getTrajectories()) {
			List<? extends TrajectorySample<?>> samples = traj.getRawTrajectory().samples();
			for (TrajectorySample<?> sample : samples) {
				Pose2d pose = RobotConstants.isRedAlliance
						? sample.flipped().getPose()
						: sample.getPose();
				allPoses.add(pose);
			}
		}

		if (allPoses.isEmpty()) return new Pose2d[0];

		// Subsample: take every stride-th pose, always include the final pose
		int s = Math.max(1, stride);
		List<Pose2d> reduced = new ArrayList<>();
		for (int i = 0; i < allPoses.size(); i += s) {
			reduced.add(allPoses.get(i));
		}
		Pose2d last = allPoses.get(allPoses.size() - 1);
		if (!reduced.get(reduced.size() - 1).equals(last)) {
			reduced.add(last);
		}

		return reduced.toArray(new Pose2d[0]);
	}

	// ── Utility kept for the TestFragment / Custom usage ─────────────────────
	public static Command[] multiCommand(Command[] first, Command[] second) {
		Command[] merged = new Command[first.length + second.length];
		System.arraycopy(first, 0, merged, 0, first.length);
		System.arraycopy(second, 0, merged, first.length, second.length);
		return merged;
	}
}
