package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.opmode.FieldPoseCheck.State;
import org.junit.Test;

public class FieldPoseCheckTest {
    private static final double LOOP = 0.02;

    private static FieldPoseCheck startedAt(Pose start) {
        FieldPoseCheck check = new FieldPoseCheck();
        check.reset(start, 0);
        return check;
    }

    @Test public void nothingIsTrustedBeforeAKnownStart() {
        FieldPoseCheck check = new FieldPoseCheck();
        assertEquals(State.NONE, check.update(true, new Pose(100, 100, 0), 0));
        assertNull(check.usable(new Pose(100, 100, 0), 0));
        assertFalse(check.mayRecord());
    }

    @Test public void normalDrivingStaysTrusted() {
        FieldPoseCheck check = startedAt(new Pose(121, 124, Math.PI));
        Pose pose = new Pose(121, 124, Math.PI);
        for (int i = 1; i <= 50; i++) {
            // 60 in/s and 300 deg/s: hard driving, but possible.
            pose = new Pose(pose.x() - 60 * LOOP, pose.y(), pose.heading() + Math.toRadians(300 * LOOP));
            assertEquals(State.TRUSTED, check.update(true, pose, i * LOOP));
        }
        assertSame(pose, check.usable(pose, 1.0));
        assertTrue(check.mayRecord());
    }

    @Test public void leavingTheFieldLatchesLostAfterTheHoldTime() {
        // 12-19 1:45 PM: Y reached 145.1 in within two seconds, then 177.6 in.
        Pose last = new Pose(121, 139, Math.PI);
        FieldPoseCheck check = startedAt(last);
        Pose outside = new Pose(121, 145.1, Math.PI);
        assertEquals(State.SUSPECT, check.update(true, outside, LOOP));
        assertSame(last, check.usable(outside, LOOP));
        assertFalse(check.mayRecord());
        assertEquals(State.LOST, check.update(true, outside, 0.6));
        assertNull(check.usable(outside, 0.6));
        // Back inside, but the reference is gone: stay lost.
        assertEquals(State.LOST, check.update(true, new Pose(121, 130, Math.PI), 0.7));
        check.reset(new Pose(132, 109, -Math.PI / 2), 1.0);
        assertEquals(State.TRUSTED, check.update(true, new Pose(132, 109.5, -Math.PI / 2), 1.0 + LOOP));
    }

    @Test public void aPinpointResetToTheOriginIsLost() {
        // 12-19 1:01 PM: hive distance 36.4 -> 118.2 in; (0, 0) is 117 in from the hive.
        FieldPoseCheck check = startedAt(new Pose(110, 110, 0));
        check.update(false, null, 0.1);
        assertEquals(State.LOST, check.update(true, new Pose(0, 0, 0), 0.7));
        assertTrue(check.reason().startsWith("Outside the field"));
    }

    @Test public void aBriefDropoutHoldsTheLastPoseThenResumes() {
        Pose last = new Pose(100, 60, 0);
        FieldPoseCheck check = startedAt(last);
        assertEquals(State.PAUSED, check.update(false, new Pose(0, 0, 0), 0.1));
        assertSame(last, check.usable(null, 0.1));
        assertFalse(check.mayRecord());
        // Seven failed reads at 20 ms is 0.14 s; Pinpoint kept counting meanwhile.
        Pose moved = new Pose(105, 60, 0.2);
        assertEquals(State.TRUSTED, check.update(true, moved, 0.15));
        assertSame(moved, check.usable(moved, 0.15));
    }

    @Test public void aLongDropoutHasNoPoseButIsNotLost() {
        FieldPoseCheck check = startedAt(new Pose(100, 60, 0));
        check.update(false, null, 0.4);
        assertNotNull(check.usable(null, 0.4));
        check.update(false, null, 2.0);
        assertNull(check.usable(null, 2.0));
        assertEquals(State.PAUSED, check.state());
        // Two seconds allow a long drive, so a plausible in-field reading is taken back.
        assertEquals(State.TRUSTED, check.update(true, new Pose(60, 100, 1), 2.0));
    }

    @Test public void aOneLoopGlitchIsIgnoredAndTheNextGoodReadingResumes() {
        Pose last = new Pose(100, 60, 0);
        FieldPoseCheck check = startedAt(last);
        assertEquals(State.SUSPECT, check.update(true, new Pose(100, 100, 0), LOOP));
        assertEquals(State.TRUSTED, check.update(true, new Pose(100.5, 60, 0), 2 * LOOP));
    }

    @Test public void aStaleReadRightAfterSeedingIsRiddenOut() {
        // setPose may reach Pinpoint a loop late; the old reading must not mark the seed lost.
        Pose seed = new Pose(132, 109, -Math.PI / 2);
        FieldPoseCheck check = startedAt(seed);
        assertEquals(State.SUSPECT, check.update(true, new Pose(0.2, 12, 0), LOOP));
        assertSame(seed, check.usable(new Pose(0.2, 12, 0), LOOP));
        assertEquals(State.TRUSTED, check.update(true, seed, 2 * LOOP));
    }

    @Test public void impossibleJumpsAndSpinsAreRejected() {
        Pose last = new Pose(100, 60, 0);
        assertNull(FieldPoseCheck.problem(last, new Pose(101, 61, 0.1), LOOP));
        assertTrue(FieldPoseCheck.problem(last, new Pose(110, 60, 0), LOOP).startsWith("Jumped"));
        assertTrue(FieldPoseCheck.problem(last, new Pose(100, 60, Math.PI / 2), LOOP).startsWith("Turned"));
        // Heading wraps: 359 deg to 1 deg is a 2 degree turn.
        assertNull(FieldPoseCheck.problem(new Pose(100, 60, Math.toRadians(359)),
                new Pose(100, 60, Math.toRadians(1)), LOOP));
    }
}
