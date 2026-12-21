package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.opmode.SelectStrafeAuto.Direction;
import org.junit.Test;

public class SelectStrafeAutoTest {
    @Test public void withoutAllianceAndDirectionThereIsNoSeed() {
        assertNull(SelectStrafeAuto.seededStart(null, Direction.LEFT));
        assertNull(SelectStrafeAuto.seededStart(true, null));
    }

    @Test public void everyChoiceStartsAtTheWallAndStrafesIntoTheLoadingZone() {
        for (boolean blue : new boolean[] {true, false}) {
            for (Direction direction : Direction.values()) {
                Pose start = SelectStrafeAuto.seededStart(blue, direction);
                assertEquals(blue ? 135 : 9, start.x(), 1e-9);
                assertEquals(blue ? 48 : 120, start.y(), 1e-9);
                assertTrue(FieldPoseMemory.valid(start));
                Pose end = SelectStrafeAuto.strafeEnd(start, direction.sign * 12);
                assertEquals(start.x(), end.x(), 1e-9);
                assertEquals(blue ? 36 : 108, end.y(), 1e-9);
                assertEquals(start.heading(), end.heading(), 0);
            }
        }
    }

    @Test public void theFrontFacesTheFieldOrTheWallToSuitTheDirection() {
        assertTrue(SelectStrafeAuto.facesField(true, Direction.LEFT));
        assertFalse(SelectStrafeAuto.facesField(true, Direction.RIGHT));
        assertTrue(SelectStrafeAuto.facesField(false, Direction.RIGHT));
        assertFalse(SelectStrafeAuto.facesField(false, Direction.LEFT));
        for (boolean blue : new boolean[] {true, false}) {
            for (Direction direction : Direction.values()) {
                double towardMiddle = Math.cos(SelectStrafeAuto.seededStart(blue, direction).heading())
                        * (blue ? -1 : 1);
                assertEquals(SelectStrafeAuto.facesField(blue, direction), towardMiddle > 0);
            }
        }
    }
}
