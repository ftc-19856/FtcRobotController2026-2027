package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.pedro.AllianceAutonomousPaths;
import org.firstinspires.ftc.teamcode.pedro.BlueAlliancePaths;
import org.firstinspires.ftc.teamcode.pedro.RedAlliancePaths;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class HiveGardenAutoTest {
    private static final HiveSideMap BLUE = new HiveSideMap(true);
    private static final HiveSideMap RED = new HiveSideMap(false);

    private static Pose blueOther() {
        return HiveGardenAuto.otherSidePose(new BlueAlliancePaths().shooting, HiveGardenAuto.BLUE_HIVE_X,
                HiveGardenAuto.BLUE_UP_CELL_Y, HiveGardenAuto.BLUE_OTHER_CELL_Y);
    }

    private static Pose redOther() {
        return HiveGardenAuto.otherSidePose(new RedAlliancePaths().shooting, HiveGardenAuto.RED_HIVE_X,
                HiveGardenAuto.RED_UP_CELL_Y, HiveGardenAuto.RED_OTHER_CELL_Y);
    }

    @Test public void otherSideKeepsTheSameShotDistanceAndTurretAngle() {
        Pose blue = new BlueAlliancePaths().shooting;
        assertSameShot(blue, 83, 83, blueOther(), 83, 55);
        assertEquals(blue.x(), blueOther().x(), 1e-6);
        assertEquals(18, blueOther().y(), 1e-6);

        Pose red = new RedAlliancePaths().shooting;
        assertSameShot(red, 57, 57, redOther(), 57, 83);
        assertEquals(red.x(), redOther().x(), 1e-6);
        assertEquals(120, redOther().y(), 1e-6);
    }

    private static void assertSameShot(Pose from, double cellX, double cellY,
                                       Pose other, double otherX, double otherY) {
        assertEquals(Math.hypot(cellX - from.x(), cellY - from.y()),
                Math.hypot(otherX - other.x(), otherY - other.y()), 1e-6);
        double bearing = Math.atan2(cellY - from.y(), cellX - from.x()) - from.heading();
        double otherBearing = Math.atan2(otherY - other.y(), otherX - other.x()) - other.heading();
        assertEquals(0, HiveGardenAuto.normalize(bearing - otherBearing), 1e-6);
    }

    @Test public void anyOfOurTagsMeansShootHereAndNoneMeansGoAround() {
        assertEquals(HiveGardenAuto.HiveCheck.NOT_TIPPED, HiveGardenAuto.decide(10, 10));
        assertEquals(HiveGardenAuto.HiveCheck.NOT_TIPPED, HiveGardenAuto.decide(10, 2));
        assertEquals(HiveGardenAuto.HiveCheck.TIPPED, HiveGardenAuto.decide(10, 1));
        assertEquals(HiveGardenAuto.HiveCheck.TIPPED, HiveGardenAuto.decide(3, 0));
        assertEquals(HiveGardenAuto.HiveCheck.NO_DECISION, HiveGardenAuto.decide(2, 0));
        assertEquals(HiveGardenAuto.HiveCheck.NO_DECISION, HiveGardenAuto.decide(0, 0));
    }

    @Test public void eitherSideOfOurHiveCountsButNotTheOtherAlliances() {
        double big = HiveGardenTuning.MIN_TAG_AREA_PERCENT * 2;
        double small = HiveGardenTuning.MIN_TAG_AREA_PERCENT / 2;
        for (int tag = 28; tag <= 47; tag++) {
            assertEquals(tag >= 38 && tag <= 45,
                    HiveGardenAuto.showsOurHive(Arrays.asList(tag), Arrays.asList(big), true));
            assertEquals(tag >= 30 && tag <= 37,
                    HiveGardenAuto.showsOurHive(Arrays.asList(tag), Arrays.asList(big), false));
        }
        // The team's 12-22 picture.
        assertTrue(HiveGardenAuto.showsOurHive(Arrays.asList(38, 39), Arrays.asList(big, big), true));
        assertTrue(HiveGardenAuto.showsOurHive(Arrays.asList(34, 43), Arrays.asList(big, big), true));
        assertFalse(HiveGardenAuto.showsOurHive(Arrays.asList(43), Arrays.asList(small), true));
        assertFalse(HiveGardenAuto.showsOurHive(Collections.emptyList(), Collections.emptyList(), true));
    }

    // Every fixed leg the auto drives, for one alliance, written as blue then mirrored for red.
    private static List<Pose[]> fixedLegs(boolean blue) {
        AllianceAutonomousPaths paths = blue ? new BlueAlliancePaths() : new RedAlliancePaths();
        Pose[] blueWaypoints = {HiveGardenAuto.blueGardenApproach(), HiveGardenAuto.blueGardenWall(),
                HiveGardenAuto.blueGardenCorner(), HiveGardenAuto.blueGardenExit()};
        List<Pose> garden = new ArrayList<>();
        for (Pose p : blueWaypoints) garden.add(blue ? p : HiveGardenAuto.rotateAboutFieldCenter(p));
        Pose north = HiveGardenAuto.blueDetourNorth(), south = HiveGardenAuto.blueDetourSouth();
        if (!blue) {
            north = HiveGardenAuto.rotateAboutFieldCenter(north);
            south = HiveGardenAuto.rotateAboutFieldCenter(south);
        }
        List<Pose[]> legs = new ArrayList<>();
        legs.add(new Pose[] {paths.start, paths.shooting});
        legs.add(new Pose[] {paths.shooting, garden.get(0)});
        for (int i = 1; i < garden.size(); i++) legs.add(new Pose[] {garden.get(i - 1), garden.get(i)});
        legs.add(new Pose[] {garden.get(garden.size() - 1), paths.shooting});
        legs.add(new Pose[] {paths.shooting, north});
        legs.add(new Pose[] {north, south});
        legs.add(new Pose[] {south, blue ? blueOther() : redOther()});
        return legs;
    }

    @Test public void everyFixedLegStaysOnOurSideAndTwoInchesFromTheHiveLegs() {
        for (boolean blue : new boolean[] {true, false}) {
            HiveSideMap map = blue ? BLUE : RED;
            for (Pose[] leg : fixedLegs(blue)) {
                String name = (blue ? "blue " : "red ") + leg[0] + " -> " + leg[1];
                // The start pose is on the wall, where no FLOWER is; check side and frame.
                for (int i = 0; i <= 100; i++) {
                    double x = leg[0].x() + (leg[1].x() - leg[0].x()) * i / 100.0;
                    double y = leg[0].y() + (leg[1].y() - leg[0].y()) * i / 100.0;
                    assertTrue(name, map.onOurSide(x));
                    assertTrue(name, map.clearOfFrame(x, y));
                    assertTrue(name, x >= HiveGardenAuto.HALF_ROBOT - 2 && x <= 144 - HiveGardenAuto.HALF_ROBOT + 2);
                    assertTrue(name, y >= HiveGardenAuto.HALF_ROBOT - 2 && y <= 144 - HiveGardenAuto.HALF_ROBOT + 2);
                }
            }
        }
    }

    @Test public void frameClearanceIsTwoInchesFromAnyPartOfTheRobot() {
        double needed = HiveSideMap.ROBOT_RADIUS + 2;
        // Blue legs at X 96.73, Y 52.525 and 91.475 (manual 9.6.1: 49.46 x 38.95 base).
        assertTrue(BLUE.clearOfFrame(96.73 + needed + 1e-6, 72));
        assertFalse(BLUE.clearOfFrame(96.73 + needed - 0.1, 72));
        assertTrue(BLUE.clearOfFrame(95.5, 91.475 + needed + 1e-6));
        assertFalse(BLUE.clearOfFrame(95.5, 91.475 + needed - 0.1));
        assertFalse(BLUE.clearOfFrame(95.5, 52.525 - needed + 0.1));
        // Red is the mirror image.
        assertTrue(RED.clearOfFrame(144 - 96.73 - needed - 1e-6, 72));
        assertFalse(RED.clearOfFrame(144 - 96.73 - needed + 0.1, 72));
    }

    @Test public void staysOnOurSideOfTheMidline() {
        assertTrue(BLUE.onOurSide(72 + HiveSideMap.ROBOT_RADIUS + 1));
        assertFalse(BLUE.onOurSide(72 + HiveSideMap.ROBOT_RADIUS + 0.9));
        assertTrue(RED.onOurSide(72 - HiveSideMap.ROBOT_RADIUS - 1));
        assertFalse(RED.onOurSide(72 - HiveSideMap.ROBOT_RADIUS - 0.9));
        assertTrue(BLUE.pollenOnOurSide(new Pose(74, 30)));
        assertFalse(BLUE.pollenOnOurSide(new Pose(72.5, 30)));
        assertFalse(RED.pollenOnOurSide(new Pose(74, 30)));
    }

    @Test public void routesGoAroundTheHiveOnOurSideAndReachThePark() {
        Pose[][] trips = {
                {new Pose(110, 125, 0), new BlueAlliancePaths().park},
                {new Pose(90, 120, Math.PI), new Pose(90, 20, 0)},
                {new Pose(112, 24, 0), new Pose(112, 122, 0)}};
        for (boolean blue : new boolean[] {true, false}) {
            HiveSideMap map = blue ? BLUE : RED;
            for (Pose[] trip : trips) {
                Pose a = blue ? trip[0] : HiveGardenAuto.rotateAboutFieldCenter(trip[0]);
                Pose b = blue ? trip[1] : HiveGardenAuto.rotateAboutFieldCenter(trip[1]);
                List<Pose> route = map.route(a, b);
                assertNotNull(a + " -> " + b, route);
                assertEquals(a.x(), route.get(0).x(), 1e-9);
                assertEquals(b.x(), route.get(route.size() - 1).x(), 1e-9);
                assertEquals(b.heading(), route.get(route.size() - 1).heading(), 1e-9);
                for (int i = 1; i < route.size(); i++) {
                    assertTrue(map.segmentAllowed(route.get(i - 1), route.get(i)));
                }
            }
            // Red parks at its own park pose too.
            assertNotNull(RED.route(new Pose(40, 20, 0), new RedAlliancePaths().park));
        }
        // The straight line north-south would pass the legs, so it goes around the east side.
        List<Pose> around = BLUE.route(new Pose(90, 120, 0), new Pose(90, 20, 0));
        assertTrue(around.size() > 2);
        for (Pose p : around) assertTrue(p.x() >= 90);
    }

    @Test public void canLeaveTheOtherSideShootingSpotToSearchAndPark() {
        // The blue other-side pose is close to the audience-wall FLOWER: it must not trap the robot.
        Pose other = blueOther();
        assertTrue(BLUE.allowed(other));
        assertNotNull(BLUE.route(other, new BlueAlliancePaths().park));
        assertNotNull(BLUE.route(other, new Pose(112, 24, other.heading())));
        assertNotNull(RED.route(redOther(), new RedAlliancePaths().park));
    }

    @Test public void aSmallOvershootStillGetsARouteToParkAndSearch() {
        Pose park = new BlueAlliancePaths().park;
        // Half an inch past the midline limit (still 13in from the line).
        Pose pastSide = new Pose(BLUE.sideLimitX() - 0.5, 120, Math.PI);
        List<Pose> route = BLUE.route(pastSide, park);
        assertNotNull(route);
        assertEquals(pastSide.x(), route.get(0).x(), 1e-9);
        assertTrue(BLUE.allowed(route.get(1)));
        // Half an inch inside the leg clearance, beside the frame and above it.
        double needed = HiveSideMap.frameClearance();
        assertNotNull(BLUE.route(new Pose(96.73 + needed - 0.5, 72, 0), park));
        assertNotNull(BLUE.route(new Pose(110, 91.475 + needed - 0.5, 0), park));
        assertNotNull(RED.route(new Pose(RED.sideLimitX() + 0.5, 20, 0), new RedAlliancePaths().park));
        // Far inside a keep-out area means something is wrong: no route.
        assertNull(BLUE.route(new Pose(80, 72, 0), park));
    }

    @Test public void searchDoesNotTurnInPlaceRightOnALimit() {
        // The blue shooting pose is only 1.3in inside the midline limit, so the search drives to a
        // scan spot first instead of turning there; red's shooting pose has room.
        assertFalse(BLUE.canTurnAt(new BlueAlliancePaths().shooting));
        assertTrue(RED.canTurnAt(new RedAlliancePaths().shooting));
        assertNull(OwnSidePollenSearch.pickupGoal(new Pose(100, 20, Math.PI),
                new Pose(BLUE.sideLimitX() - 6 + 0.5, 20), BLUE));
    }

    @Test public void noRouteFromOrToAForbiddenSpot() {
        assertNull(BLUE.route(new Pose(120, 72, 0), new Pose(60, 72, 0)));
    }

    @Test public void pickupsOnlyOnOurSideAndClearOfTheLegs() {
        Pose robot = new Pose(118, 72, Math.PI);
        // Plain pickup in open field.
        Pose goal = OwnSidePollenSearch.pickupGoal(robot, new Pose(118, 40), BLUE);
        assertNotNull(goal);
        assertTrue(BLUE.segmentAllowed(robot, goal));
        // Under the HIVE, past the legs: refused.
        assertNull(OwnSidePollenSearch.pickupGoal(robot, new Pose(90, 72), BLUE));
        // On the red side: refused.
        assertNull(OwnSidePollenSearch.pickupGoal(new Pose(90, 20, Math.PI), new Pose(70, 20), BLUE));
        // Mirrored for red.
        assertNotNull(OwnSidePollenSearch.pickupGoal(new Pose(26, 72, 0), new Pose(26, 104), RED));
        assertNull(OwnSidePollenSearch.pickupGoal(new Pose(54, 20, 0), new Pose(74, 20), RED));
    }

    @Test public void scanSpotsLeaveRoomToTurnOnBothAlliances() {
        for (boolean blue : new boolean[] {true, false}) {
            for (Pose spot : OwnSidePollenSearch.scanSpots(blue)) {
                assertTrue(spot.toString(), (blue ? BLUE : RED).canTurnAt(spot));
            }
        }
    }

    @Test public void redGardenIsTheBlueGardenTurnedAroundTheFieldCenter() {
        Pose red = HiveGardenAuto.rotateAboutFieldCenter(HiveGardenAuto.blueGardenCorner());
        assertTrue(red.x() < 20 && red.y() < 20);
        assertEquals(Math.PI, Math.abs(red.heading()), 1e-6);
    }

    @Test public void detourStartsEarlyEnoughToShootBeforeParking() {
        // Leave 1s of slack so a detour that finishes just before its timeout still feeds fully.
        assertTrue(HiveGardenTuning.LAST_DETOUR_START_SECONDS + HiveGardenTuning.DETOUR_TIMEOUT_SECONDS
                + HiveGardenTuning.FEED_SECONDS + 1.0
                <= HiveGardenTuning.PARK_START_SECONDS);
        assertTrue(HiveGardenTuning.PARK_START_SECONDS <= HiveGardenAuto.AUTO_LIMIT_SECONDS - 4);
    }
}
