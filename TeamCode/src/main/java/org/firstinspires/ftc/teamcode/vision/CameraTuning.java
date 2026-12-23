package org.firstinspires.ftc.teamcode.vision;

import com.bylazar.configurables.annotations.Configurable;

/** Panels settings for the Limelight's exposure and gain. */
@Configurable
public final class CameraTuning {
    private CameraTuning() { }

    /** Off uses the values saved by Camera Calibration exactly, with no adjustment in INIT. */
    public static boolean ADJUST_IN_INIT = true;
    /** The most INIT may multiply or divide the calibrated light by. It only adjusts in an auto
     *  where Y was pressed in normal light, to compare the same view. */
    public static double MAX_ADJUSTMENT = 1.5;
    /** Middle (median) brightness, 0-255, where Camera Calibration starts looking. On 12-22 the
     *  Limelight page's tag settings gave about 31, with tags missed, and pollen's about 95. */
    public static double START_BRIGHTNESS = 90;
    /** Calibration starts darker if the picture's brightest tenth is above this. */
    public static double MAX_HIGHLIGHT = 235;
}
