package org.firstinspires.ftc.teamcode.opmode;

import static org.firstinspires.ftc.teamcode.opmode.FlowerPickup.Result.*;
import static org.junit.Assert.*;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.RobotConfig;
import org.junit.Test;

import java.util.List;

public class TwoFlowerAutoTest {
    private static Pose forward(Pose from, double inches) {
        return new Pose(from.x() + inches * Math.cos(from.heading()),
                from.y() + inches * Math.sin(from.heading()), from.heading());
    }

    @Test public void backIsFlushWithEndWallAndFrontPointsAtStartingCell() {
        for (boolean blue : new boolean[]{true, false}) {
            Pose first = TwoFlowerAuto.wallStart(blue);
            Pose back = forward(first, -RobotConfig.ROBOT_LENGTH_INCHES / 2);
            assertEquals(blue ? 144 : 0, back.y(), 1e-6);
            assertEquals(first.x(), back.x(), 1e-6);
            assertEquals(blue ? 135 : 9, first.y(), 1e-6);
            assertTrue(FieldPoseMemory.valid(first));
            Pose target = forward(first, blue ? 52 : 48);
            assertEquals(blue ? 83 : 57, target.x(), 1e-6);
            assertEquals(blue ? 83 : 57, target.y(), 1e-6);
        }
    }

    @Test public void preloadAndFirstFlowerShootAtStartingCellThenLastBatchSwitches() {
        for (boolean blue : new boolean[]{true, false}) {
            for (int index = 0; index < 2; index++) {
                Pose shot = TwoFlowerAuto.shotPose(blue, index);
                assertEquals(blue ? 87 : 53, shot.x(), 1e-6);
                assertEquals(blue ? 120 : 20, shot.y(), 1e-6);
                Pose target = forward(shot, Math.hypot(37, 4));
                assertEquals(blue ? 83 : 57, target.x(), 1e-6);
                assertEquals(blue ? 83 : 57, target.y(), 1e-6);
            }
            Pose other = TwoFlowerAuto.shotPose(blue, 2);
            assertEquals(blue ? 87 : 53, other.x(), 1e-6);
            assertEquals(blue ? 18 : 120, other.y(), 1e-6);
            Pose tipped = forward(other, Math.hypot(37, 4));
            assertEquals(blue ? 83 : 57, tipped.x(), 1e-6);
            assertEquals(blue ? 55 : 83, tipped.y(), 1e-6);
        }
    }

    @Test public void wallExitKeepsHeadingAndClearsMidlineBeforeTurn() {
        for (boolean blue : new boolean[]{true, false}) {
            HiveSideMap map = new HiveSideMap(blue);
            Pose wall = TwoFlowerAuto.wallStart(blue);
            Pose exit = TwoFlowerAuto.wallExit(blue);
            Pose preload = TwoFlowerAuto.shotPose(blue, 0);
            assertEquals(blue ? 4 : -4, exit.x() - wall.x(), 1e-6);
            assertEquals(preload.x(), exit.x(), 1e-6);
            assertEquals(blue ? 15 : 11, Math.abs(wall.y() - preload.y()), 1e-6);
            assertEquals(wall.heading(), exit.heading(), 1e-6);
            assertTrue(map.allowed(exit));
            assertTrue(Math.min(exit.y(), HiveSideMap.FIELD - exit.y()) > HiveSideMap.ROBOT_RADIUS);
            for (int i = 0; i <= 16; i++) {
                double t = i / 16.0;
                Pose p = new Pose(wall.x() + (exit.x() - wall.x()) * t,
                        wall.y() + (exit.y() - wall.y()) * t, wall.heading());
                assertTrue(TwoFlowerAuto.clearAtWall(blue, p));
                assertTrue(map.clearOfFrame(p.x(), p.y()));
                assertTrue(map.clearOfFlowers(p.x(), p.y()));
            }
        }
        assertFalse(TwoFlowerAuto.clearAtWall(true, new Pose(83, 135, -Math.PI / 4)));
        assertFalse(TwoFlowerAuto.clearAtWall(true, new Pose(81, 135, -Math.PI / 2)));
        assertFalse(TwoFlowerAuto.clearAtWall(false, new Pose(63, 9, Math.PI / 2)));
        assertFalse(TwoFlowerAuto.clearAtWall(true, new Pose(83, 110, -Math.PI / 2)));
    }

    @Test public void routesClearTheHiveAndBothApproachesFaceTheFlowers() {
        for (boolean blue : new boolean[]{true, false}) {
            HiveSideMap map = new HiveSideMap(blue);
            Pose first = FlowerPickup.approach(blue, 0);
            Pose second = FlowerPickup.approach(blue, 1);
            Pose staging = FlowerPickup.staging(blue, 1);
            assertTrue(map.canTurnAt(first));
            assertTrue(map.canTurnAt(staging));
            Pose firstContact = forward(first, 8);
            Pose secondContact = forward(second, 8);
            assertEquals(blue ? 128 : 16, firstContact.x(), 1e-6);
            assertEquals(blue ? 96 : 48, firstContact.y(), 1e-6);
            assertEquals(blue ? 86 : 48, secondContact.x(), 1e-6);
            assertEquals(blue ? 16 : 128, secondContact.y(), 1e-6);
            Pose park = TwoFlowerAuto.parkPose(blue);
            Pose[] stops = {TwoFlowerAuto.wallExit(blue), TwoFlowerAuto.shotPose(blue, 0),
                    first, firstContact, first, TwoFlowerAuto.shotPose(blue, 1),
                    staging, TwoFlowerAuto.shotPose(blue, 2), park};
            for (int i = 1; i < stops.length; i++) {
                List<Pose> points = map.route(stops[i - 1], stops[i]);
                assertNotNull(points);
                for (int j = 1; j < points.size(); j++) {
                    assertTrue(map.segmentAllowed(points.get(j - 1), points.get(j)));
                }
            }
        }
    }

    @Test public void blueScansFromItsStartAndTheFlowerClearMirror() {
        HiveSideMap map = new HiveSideMap(true);
        Pose rear = TwoFlowerAuto.blueHiveView(false);
        Pose start = TwoFlowerAuto.wallStart(true);
        Pose audience = TwoFlowerAuto.blueHiveView(true);
        assertEquals(start.x(), rear.x(), 0);
        assertEquals(start.y(), rear.y(), 0);
        assertEquals(start.heading(), rear.heading(), 0);
        assertEquals(rear.x(), audience.x(), 0);
        assertEquals(90, Math.toDegrees(audience.heading()), 1e-6);
        assertEquals(3, forward(audience, -RobotConfig.ROBOT_LENGTH_INCHES / 2).y()
                - HiveSideMap.BLUE_FLOWERS[1][1] - HiveSideMap.FLOWER_RADIUS, 1e-6);
        for (boolean opposite : new boolean[] {false, true}) {
            Pose stage = TwoFlowerAuto.blueHiveViewStaging(opposite);
            Pose view = TwoFlowerAuto.blueHiveView(opposite);
            assertTrue(map.canTurnAt(stage));
            assertEquals(view.heading(), stage.heading(), 0);
            for (int i = 0; i <= 10; i++) {
                double t = i / 10.0;
                Pose sample = new Pose(stage.x() + (view.x() - stage.x()) * t,
                        stage.y() + (view.y() - stage.y()) * t, view.heading());
                assertTrue(TwoFlowerAuto.clearInBlueHiveLane(sample, opposite));
                assertTrue(map.clearOfFrame(sample.x(), sample.y()));
            }
            assertNotNull(map.route(TwoFlowerAuto.shotPose(true, opposite ? 2 : 0), stage));
            assertNotNull(map.route(stage, FlowerPickup.staging(true, 0)));
            assertNotNull(map.route(stage, FlowerPickup.staging(true, 1)));
            assertNotNull(map.route(stage, TwoFlowerAuto.parkPose(true)));
        }
    }

    @Test public void cameraLossAndASingleFlickeringTagDoNotCountAsZeroBlueTags() {
        int minFrames = HiveGardenTuning.MIN_HIVE_FRAMES;
        assertEquals(HiveGardenAuto.HiveCheck.NO_DECISION, TwoFlowerAuto.hiveViewDecision(0, 0));
        assertEquals(HiveGardenAuto.HiveCheck.NO_DECISION, TwoFlowerAuto.hiveViewDecision(minFrames, 1));
        assertEquals(HiveGardenAuto.HiveCheck.TIPPED, TwoFlowerAuto.hiveViewDecision(minFrames, 0));
        assertEquals(HiveGardenAuto.HiveCheck.NOT_TIPPED,
                TwoFlowerAuto.hiveViewDecision(minFrames, HiveGardenTuning.MIN_TAG_FRAMES));
    }

    @Test public void onlyBlueSecondPickupSlidesTowardMidlineAndMustStaySquare() {
        for (boolean blue : new boolean[] {true, false}) {
            for (int index = 0; index < 2; index++) {
                Pose staging = FlowerPickup.staging(blue, index);
                Pose approach = FlowerPickup.approach(blue, index);
                assertEquals(blue && index == 1 ? 10 : 0, staging.x() - approach.x(), 1e-6);
                assertEquals(staging.y(), approach.y(), 1e-6);
                assertEquals(staging.heading(), approach.heading(), 1e-6);
            }
        }
        Pose approach = FlowerPickup.approach(true, 1);
        for (int i = 0; i <= 10; i++) {
            assertTrue(TwoFlowerAuto.clearAtSecondFlower(forward(approach, i), approach));
        }
        assertFalse(TwoFlowerAuto.clearAtSecondFlower(new Pose(84, 24, -Math.PI / 4), approach));
        assertFalse(TwoFlowerAuto.clearAtSecondFlower(new Pose(81, 24, -Math.PI / 2), approach));
        assertFalse(TwoFlowerAuto.clearAtSecondFlower(new Pose(84, 28, -Math.PI / 2), approach));
    }

    @Test public void panelsShiftStaysWithinTheSquareApproachAndOnlyAffectsBlueFlowerTwo() {
        double savedShift = FlowerPickup.BLUE_SECOND_SHIFT_INCHES;
        try {
            for (int i = -1; i <= 25; i++) {
                FlowerPickup.BLUE_SECOND_SHIFT_INCHES = i / 2.0;
                Pose second = FlowerPickup.approach(true, 1);
                assertEquals(Math.max(84, Math.min(96, 96 - i / 2.0)), second.x(), 1e-6);
                assertTrue(TwoFlowerAuto.clearAtSecondFlower(second, second));
                assertTrue(TwoFlowerAuto.clearAtSecondFlower(forward(second, 8), second));
                assertEquals(120, FlowerPickup.approach(true, 0).x(), 1e-6);
                assertEquals(48, FlowerPickup.approach(false, 1).x(), 1e-6);
            }
        } finally {
            FlowerPickup.BLUE_SECOND_SHIFT_INCHES = savedShift;
        }
    }

    @Test public void blueTurnsAwayFromTheSecondFlowerBeforeBackingIntoTheShot() {
        HiveSideMap map = new HiveSideMap(true);
        Pose stage = FlowerPickup.staging(true, 1);
        Pose turn = TwoFlowerAuto.blueFinalTurn();
        Pose shot = TwoFlowerAuto.shotPose(true, 2);
        assertTrue(map.canTurnAt(turn));
        assertTrue(map.segmentAllowed(stage, turn));
        assertTrue(map.segmentAllowed(turn, shot));
        assertEquals(shot.heading(), turn.heading(), 1e-6);
        assertTrue(turn.y() > shot.y());
    }

    @Test public void parkPutsOnlyFrontRightWheelHalfwayIntoFarEndAndClearsWall() {
        for (boolean blue : new boolean[]{true, false}) {
            Pose park = TwoFlowerAuto.parkPose(blue);
            for (int dx : new int[]{-1, 0, 1}) {
                for (int dy : new int[]{-1, 0, 1}) {
                    for (int angle : new int[]{-4, 0, 4}) {
                        Pose p = new Pose(park.x() + dx * 1.5, park.y() + dy * 1.5,
                                park.heading() + Math.toRadians(angle));
                        double c = Math.cos(p.heading()), s = Math.sin(p.heading());
                        double halfSpan = (Math.abs(c) * RobotConfig.ROBOT_LENGTH_INCHES
                                + Math.abs(s) * RobotConfig.ROBOT_WIDTH_INCHES) / 2;
                        assertTrue((blue ? 144 - p.x() : p.x()) - halfSpan > 2.9);
                        for (double f : new double[]{5.72, -7.50}) {
                            for (double left : new double[]{8.17, -8.13}) {
                                double x = p.x() + c * f - s * left;
                                double y = p.y() + s * f + c * left;
                                double wallGap = blue ? 144 - x : x;
                                double fromFarEnd = blue ? y - 25 : 119 - y;
                                boolean frontRight = f > 0 && left < 0;
                                assertEquals(frontRight, wallGap < 12 && fromFarEnd > 0 && fromFarEnd < 23);
                                if (frontRight && dx == 0 && dy == 0 && angle == 0) {
                                    assertEquals(6, wallGap, 1e-6);
                                    assertEquals(5, fromFarEnd, 1e-6);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    @Test public void detectsSustainedStallWithSmallOdometryNoiseOnEveryApproach() {
        for (boolean blue : new boolean[]{true, false}) {
            for (int index = 0; index < 2; index++) {
                Pose start = FlowerPickup.approach(blue, index);
                FlowerPickup pickup = new FlowerPickup(start, start, 3);
                assertEquals(MOVING, pickup.update(start, 3.3));
                assertEquals(MOVING, pickup.update(forward(start, 5.5), 3.7));
                assertEquals(MOVING, pickup.update(forward(start, 6.8), 3.9));
                assertEquals(MOVING, pickup.update(forward(start, 6.82), 4.0));
                assertEquals(CONTACT, pickup.update(forward(start, 6.77), 4.1));
            }
        }
    }

    @Test public void startupDelayAndAnEarlyObstructionDoNotTriggerAWiggle() {
        Pose start = FlowerPickup.approach(true, 0);
        FlowerPickup pickup = new FlowerPickup(start, start, 0);
        assertEquals(MOVING, pickup.update(start, 0.5));
        assertEquals(MOVING, pickup.update(forward(start, 2), 0.8));
        assertEquals(MOVING, pickup.update(forward(start, 2), 1.4));
        assertEquals(TIMEOUT, pickup.update(forward(start, 2), 2.1));
    }

    @Test public void missedFlowerStopsAtTravelLimitEvenWhenStillMoving() {
        Pose start = FlowerPickup.approach(false, 1);
        FlowerPickup pickup = new FlowerPickup(start, start, 0);
        for (int i = 1; i <= 9; i++) {
            assertEquals(MOVING, pickup.update(forward(start, i), i * 0.1));
        }
        assertEquals(LIMIT, pickup.update(forward(start, 10.1), 1.1));
    }
}
