package org.firstinspires.ftc.teamcode.opmode;

import java.io.File;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import static org.junit.Assert.*;

public class PanelsShotTuningTest {
    @Rule public TemporaryFolder folder = new TemporaryFolder();

    @Test public void selectedProjectileKeepsItsOwnActualSpeedAndRespectsBounds() {
        PanelsShotSettings settings = new PanelsShotSettings(62, 77.5);
        settings.adjust(5);
        assertEquals(67, settings.speedPercent(), 0);
        settings.projectile = PanelsShotSettings.Projectile.NECTAR;
        assertEquals(77.5, settings.speedPercent(), 0);
        settings.setSpeedPercent(75.25);
        assertEquals(75.25, settings.speedPercent(), 0);
        settings.adjust(1);
        assertEquals(76.25, settings.speedPercent(), 0);
        settings.adjust(100);
        assertEquals(100, settings.speedPercent(), 0);
        settings.projectile = PanelsShotSettings.Projectile.POLLEN;
        assertEquals(67, settings.speedPercent(), 0);
        settings.adjust(-100);
        assertEquals(1, settings.speedPercent(), 0);
    }

    @Test public void fourResultsRetainOrderAndDistinguishUnfiredBalls() {
        PanelsShotTrial trial = trial(1, "NECTAR");
        trial.score(PanelsShotTrial.Result.HIT);
        assertTrue(trial.results.isEmpty());
        trial.finish(13);
        trial.score(PanelsShotTrial.Result.HIT);
        trial.score(PanelsShotTrial.Result.HIGH);
        trial.undo();
        trial.score(PanelsShotTrial.Result.LOW);
        trial.score(PanelsShotTrial.Result.HIT);
        trial.score(PanelsShotTrial.Result.NOT_FIRED);
        trial.score(PanelsShotTrial.Result.MISS);
        assertEquals(4, trial.results.size());
        assertTrue(trial.complete());
        assertEquals(2, trial.count(PanelsShotTrial.Result.HIT));
        assertEquals(0, trial.count(PanelsShotTrial.Result.MISS));
        assertEquals(1, trial.count(PanelsShotTrial.Result.NOT_FIRED));
        assertTrue(trial.csv().endsWith(",HIT,LOW,HIT,NOT_FIRED,2,0,0,1,1,4"));
    }

    @Test public void measurementWindowTracksDroopMovementAndHeadingWrap() {
        PanelsShotTrial trial = trial(1, "POLLEN");
        trial.sample(87, 120, -179, 1400, 10, 9, 11);
        trial.sample(90, 124, 178, 1200, Double.NaN, Double.NaN, 12);
        trial.finish(13);
        trial.sample(100, 120, 0, 0, 0, 0, 14);
        assertEquals(1200, trial.minSpeed, 0);
        assertEquals(1300, trial.averageSpeed(), 0);
        assertEquals(5, trial.movement, 0);
        assertEquals(2, trial.headingChange, 0);
        assertEquals(1, trial.aimError, 0);
        assertEquals(3, trial.duration, 0);
        assertTrue(trial.trackingLost);
    }

    @Test public void sessionFilesIncludeHeadersTypesPosesAndPartialTrials() throws Exception {
        File directory = folder.newFolder();
        ProjectileShotLog first = new ProjectileShotLog(directory);
        PanelsShotTrial pollen = trial(1, "POLLEN");
        pollen.finish(13);
        for (int i = 0; i < 4; i++) pollen.score(PanelsShotTrial.Result.HIT);
        first.append(pollen);
        ProjectileShotLog second = new ProjectileShotLog(directory);
        PanelsShotTrial nectar = trial(1, "NECTAR");
        nectar.finish(13);
        nectar.score(PanelsShotTrial.Result.HIT);
        second.append(nectar);
        String csv = ProjectileShotLog.export(directory, null);
        String[] lines = csv.trim().split("\n");
        assertEquals(3, lines.length);
        int columns = lines[0].split(",").length;
        for (int i = 1; i < lines.length; i++) assertEquals(columns, lines[i].split(",").length);
        assertTrue(csv.contains(",POLLEN,83.000,83.000,87.000,120.000,179.000,"));
        assertTrue(csv.contains(",NECTAR,83.000,83.000,87.000,120.000,179.000,"));
        assertTrue(csv.contains(",false,HIT,UNSCORED,UNSCORED,UNSCORED,"));
        assertEquals(2, ProjectileShotLog.export(directory, first.filename()).trim().split("\n").length);
        assertEquals(ProjectileShotLog.HEADER,
                ProjectileShotLog.export(directory, "../../outside.csv").trim());
    }

    @Test public void clearingCurrentCsvPreservesOtherSessionsAndCanRecordAgain() throws Exception {
        File directory = folder.newFolder();
        ProjectileShotLog old = new ProjectileShotLog(directory);
        ProjectileShotLog current = new ProjectileShotLog(directory);
        PanelsShotTrial trial = trial(1, "POLLEN");
        trial.finish(13);
        old.append(trial);
        current.append(trial);
        current.clear();
        assertEquals(ProjectileShotLog.HEADER, ProjectileShotLog.export(directory, current.filename()).trim());
        assertEquals(2, ProjectileShotLog.export(directory, old.filename()).trim().split("\n").length);
        current.append(trial);
        assertEquals(2, ProjectileShotLog.export(directory, current.filename()).trim().split("\n").length);
    }

    @Test public void networkCommandsAreQueuedDeduplicatedAndRejectedAfterStop() {
        PanelsShotTuningWeb.Channel channel = new PanelsShotTuningWeb.Channel();
        PanelsShotTuningWeb.Command command = new PanelsShotTuningWeb.Command(
                "one", PanelsShotTuningWeb.Action.START_BURST, 0);
        assertTrue(channel.enqueue(command));
        assertTrue(channel.enqueue(command));
        assertEquals(1, channel.drain().size());
        assertTrue(channel.drain().isEmpty());
        channel.close();
        assertFalse(channel.enqueue(command));
    }

    private PanelsShotTrial trial(int id, String projectile) {
        return new PanelsShotTrial(id, projectile, 62, 1426,
                83, 83, 87, 120, 179, 1420, 12.5, 10, true);
    }
}
