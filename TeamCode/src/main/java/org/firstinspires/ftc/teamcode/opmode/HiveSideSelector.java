package org.firstinspires.ftc.teamcode.opmode;

/** Selects the nearer of the alliance's two hive cells, which share the same field X. */
final class HiveSideSelector {
    private static final double SWITCH_MARGIN_INCHES = 2;
    private final double defaultY;
    private final double lowerY;
    private final double higherY;
    private final double midpoint;
    private double selectedY = Double.NaN;

    HiveSideSelector(double upY, double otherY) {
        defaultY = upY;
        lowerY = Math.min(upY, otherY);
        higherY = Math.max(upY, otherY);
        midpoint = (lowerY + higherY) / 2;
    }

    void reset() { selectedY = Double.NaN; }

    void update(double robotY) {
        if (!Double.isFinite(robotY)) return;
        // The first fix picks the nearer cell. Afterward keep the current cell near the boundary.
        double margin = Double.isNaN(selectedY) ? 0 : SWITCH_MARGIN_INCHES;
        if (robotY < midpoint - margin) selectedY = lowerY;
        else if (robotY > midpoint + margin) selectedY = higherY;
        else if (Double.isNaN(selectedY)) selectedY = defaultY;
    }

    double targetY() { return Double.isNaN(selectedY) ? defaultY : selectedY; }
}
