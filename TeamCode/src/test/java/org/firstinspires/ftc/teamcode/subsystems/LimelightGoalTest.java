package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class LimelightGoalTest {
    @Test
    public void onlyOurAllianceCounts() {
        int[] ids = {30, 33, 42, 45};
        double[] tx = {-1, 1, 10, 12};
        assertEquals(30, Limelight.chooseFace(ids, tx, true));
        assertEquals(42, Limelight.chooseFace(ids, tx, false));
    }

    @Test
    public void picksTheMoreCenteredOfOurTwoFaces() {
        int[] ids = {38, 41, 42, 45};
        assertEquals(38, Limelight.chooseFace(ids, new double[]{-3, 1, 15, 19}, false));
        assertEquals(42, Limelight.chooseFace(ids, new double[]{-20, -16, 2, 6}, false));
    }

    @Test
    public void everyTagBelongsToItsFace() {
        for (int id = 30; id <= 45; id++) {
            int face = 30 + (id - 30) / 4 * 4;
            assertEquals(face, Limelight.chooseFace(new int[]{id}, new double[]{5}, id < 38));
            assertEquals(-1, Limelight.chooseFace(new int[]{id}, new double[]{5}, id >= 38));
        }
    }

    @Test
    public void noTagsOrUnknownTagsGiveNone() {
        assertEquals(-1, Limelight.chooseFace(new int[0], new double[0], true));
        assertEquals(-1, Limelight.chooseFace(new int[]{29, 46}, new double[]{0, 0}, true));
        assertEquals(-1, Limelight.chooseFace(new int[]{29, 46}, new double[]{0, 0}, false));
    }
}
