package org.firstinspires.ftc.teamcode.robot.helperClasses;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.List;

public class RunLogTest {
    @Rule
    public final TemporaryFolder folder = new TemporaryFolder();

    @Test
    public void savesEventsOnceSomethingHappens() throws IOException {
        File file = new File(folder.getRoot(), "ballvision/run.csv");
        RunLog log = new RunLog(file);
        assertFalse(file.exists());
        log.add("target", 30.04, 41, "first of 3");
        log.add("missed", 30, 41, "");
        log.close();
        List<String> lines = Files.readAllLines(file.toPath());
        assertEquals(3, lines.size());
        assertEquals("seconds,event,x,y,detail", lines.get(0));
        assertTrue(lines.get(1), lines.get(1).endsWith(",target,30.0,41.0,\"first of 3\""));
        assertNull(log.getProblem());
    }

    @Test
    public void quotesInDetailsDoNotBreakTheFile() {
        assertEquals("1.50,seen,0.0,0.0,\"a 'b', c\"\n", RunLog.line(1.5, "seen", 0, 0, "a \"b\", c"));
    }

    @Test
    public void reportsAFolderItCannotUseAndKeepsGoing() throws IOException {
        File notAFolder = folder.newFile("taken");
        RunLog log = new RunLog(new File(notAFolder, "run.csv"));
        log.add("seen", 0, 0, "");
        log.add("seen", 0, 0, "");
        assertNotNull(log.getProblem());
        log.close();
    }

    @Test
    public void noFileMeansNoLog() {
        RunLog log = new RunLog(null);
        log.add("seen", 0, 0, "");
        log.close();
        assertNull(log.getProblem());
    }
}
