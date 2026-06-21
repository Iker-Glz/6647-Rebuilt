package frc.robot.autos.Utils;

import java.util.function.Function;

import choreo.auto.AutoFactory;

/**
 * Utility for mirroring autonomous routines by swapping Left/Right
 * in trajectory and routine names during construction.
 *
 * Usage in AutoModeSelector:
 *   mAutoMap.put("RightBased", f -> AutoMirror.mirror(f, LeftBased::new));
 *   mAutoMap.put("LeftLaguna", f -> AutoMirror.mirror(f, RightLaguna::new));
 */
public class AutoMirror {

	private static boolean sMirroring = false;

	/**
	 * Constructs an auto with all Left/Right trajectory names swapped.
	 */
	public static AutoModeBase mirror(AutoFactory factory, Function<AutoFactory, AutoModeBase> ctor) {
		sMirroring = true;
		try {
			return ctor.apply(factory);
		} finally {
			sMirroring = false;
		}
	}
 
	/**
	 * Returns whether mirroring is currently active.
	 */
	public static boolean isMirroring() {
		return sMirroring;
	}

	/**
	 * Called by AutoModeBase to transform routine names.
	 * When mirroring is active, swaps Left↔Right in the name.
	 */
	public static String apply(String name) {
		if (!sMirroring) return name;
		if (name.contains("Right")) return name.replace("Right", "Left");
		if (name.contains("Left")) return name.replace("Left", "Right");
		return name;
	}
}
