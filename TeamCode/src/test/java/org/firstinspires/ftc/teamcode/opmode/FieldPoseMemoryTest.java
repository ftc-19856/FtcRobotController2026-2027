package org.firstinspires.ftc.teamcode.opmode;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.opmode.FieldPoseMemory.Source;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import static org.junit.Assert.*;

public class FieldPoseMemoryTest {
    private final FieldPoseMemory.Store original = FieldPoseMemory.store;
    private final Pose[] disk = new Pose[2];
    private boolean ready = true;

    @Before public void setup() {
        FieldPoseMemory.store = new FieldPoseMemory.Store() {
            public Pose load(boolean blue) { return disk[blue ? 0 : 1]; }
            public void save(boolean blue, Pose pose) { disk[blue ? 0 : 1] = pose; }
        };
    }

    @After public void teardown() { FieldPoseMemory.store = original; }

    private static final class TestLocalizer implements Localizer {
        Pose current;
        Pose nextReading;

        @Override public void setPose(Pose pose) { current = pose; }
        @Override public MotionState state() { return MotionState.zero().withPose(current); }
        @Override public void update() { current = nextReading; }
        @Override public void reset() { fail("The handoff must not zero odometry"); }
    }

    @Test public void autoSeedsPinpointAndSavesAFreshReadingEvenBeforeFirstLoop() {
        FieldPoseMemory auto = new FieldPoseMemory(false, () -> ready);
        TestLocalizer pin = new TestLocalizer();
        Pose start = new Pose(53, 20, 1.46);
        auto.startAuto(pin, start);
        assertSame(start, pin.current);
        assertSame(start, auto.saved());

        pin.nextReading = new Pose(52.7, 21.2, 1.52);
        auto.finishAuto();
        assertSame(pin.nextReading, auto.saved());
        assertSame(pin.nextReading, pin.current);
        assertNull(disk[0]);
    }

    @Test public void resetOrUnavailablePinpointAtStopPreservesLastValidLoopPose() {
        FieldPoseMemory auto = new FieldPoseMemory(true, () -> ready);
        TestLocalizer pin = new TestLocalizer();
        auto.startAuto(pin, new Pose(132, 109, -Math.PI / 2));
        Pose last = new Pose(115, 92, -1.6);
        auto.record(last);
        pin.nextReading = new Pose(0, 0, 0);
        auto.finishAuto();
        assertSame(last, auto.saved());
        ready = false;
        pin.nextReading = new Pose(100, 75, 0);
        auto.finishAuto();
        assertSame(last, auto.saved());
    }

    @Test public void automaticUsesLiveMotionAndOnlyRestoresAValidBackupAfterReset() {
        Pose live = new Pose(112, 72, 1.1);
        Pose saved = new Pose(128, 44, 4.81);
        Pose reset = new Pose(0.01, 0.03, 0);
        assertEquals(Source.LIVE_PINPOINT, Source.AUTOMATIC.resolve(live, saved));
        assertEquals(Source.LIVE_PINPOINT, Source.AUTOMATIC.resolve(live, null));
        assertEquals(Source.SAVED, Source.AUTOMATIC.resolve(reset, saved));
        assertEquals(Source.SAVED, Source.AUTOMATIC.resolve(null, saved));
        assertEquals(Source.LIVE_PINPOINT, Source.AUTOMATIC.resolve(reset, null));
    }

    @Test public void initOverridesTakePrecedenceOverAutomaticSelection() {
        Pose live = new Pose(112, 72, 1.1);
        Pose saved = new Pose(128, 44, 4.81);
        assertEquals(Source.SAVED, Source.SAVED.resolve(live, saved));
        assertEquals(Source.AUTO_START, Source.AUTO_START.resolve(live, saved));
        assertEquals(Source.LIVE_PINPOINT, Source.LIVE_PINPOINT.resolve(null, saved));
    }

    @Test public void stopSavesLatestPositionAndHeadingForEachAlliance() {
        FieldPoseMemory auto = new FieldPoseMemory(true, () -> ready);
        Pose start = new Pose(87, 120, 4.60);
        Pose park = new Pose(128, 44, 4.81);
        auto.record(start);
        assertSame(start, disk[0]);
        auto.record(park);
        auto.save();
        Pose red = new Pose(11, 96, 1.67);
        new FieldPoseMemory(false, () -> ready).record(red);
        assertSame(park, new FieldPoseMemory(true, () -> ready).saved());
        assertSame(red, new FieldPoseMemory(false, () -> ready).saved());
    }

    @Test public void invalidReadingsAndCancelledInitPreserveThePreviousPose() {
        Pose saved = new Pose(105, 32, 0.9);
        disk[0] = saved;
        FieldPoseMemory tele = new FieldPoseMemory(true, () -> ready);
        tele.finishAuto();
        tele.save();
        assertSame(saved, tele.saved());
        ready = false;
        tele.record(new Pose(130, 100, 0));
        ready = true;
        tele.record(new Pose(0.01, 0.2, 0));
        tele.record(new Pose(98, Double.NaN, 0));
        tele.record(new Pose(161, 28, 0));
        tele.save();
        assertSame(saved, tele.saved());
    }

    @Test public void missingOrCorruptBackupCannotBeSelected() {
        FieldPoseMemory tele = new FieldPoseMemory(false, () -> ready);
        assertNull(tele.saved());
        disk[1] = new Pose(0, 0, 0);
        assertNull(tele.saved());
    }
}
