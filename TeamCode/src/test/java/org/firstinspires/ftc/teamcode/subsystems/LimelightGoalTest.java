package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class LimelightGoalTest {
    private static int choose(int[] ids, double[] tx, double[] area, boolean red) {
        return Limelight.chooseFace(ids, tx, area, red);
    }

    @Test
    public void onlyOurAllianceCounts() {
        int[] ids = {30, 33, 42, 45};
        double[] tx = {-1, 1, 10, 12};
        double[] area = {1, 1, 5, 5};
        assertEquals(30, choose(ids, tx, area, true));
        assertEquals(42, choose(ids, tx, area, false));
    }

    @Test
    public void basketsInLinePickTheNearerEvenIfLessCentered() {
        int[] ids = {30, 33, 34, 37};
        double[] tx = {2, 6, -1, 1};
        assertEquals(30, choose(ids, tx, new double[]{0.5, 0.5, 0.2, 0.2}, true));
        assertEquals(34, choose(ids, tx, new double[]{0.2, 0.2, 0.5, 0.5}, true));
    }

    @Test
    public void basketsApartPickTheMoreCentered() {
        int[] ids = {38, 41, 42, 45};
        double[] area = {0.2, 0.2, 0.5, 0.5};
        assertEquals(38, choose(ids, new double[]{-3, 1, 20, 24}, area, false));
        assertEquals(42, choose(ids, new double[]{-24, -20, 2, 6}, area, false));
    }

    @Test
    public void everyTagBelongsToItsFace() {
        for (int id = 30; id <= 45; id++) {
            int face = 30 + (id - 30) / 4 * 4;
            assertEquals(face, choose(new int[]{id}, new double[]{5}, new double[]{1}, id < 38));
            assertEquals(-1, choose(new int[]{id}, new double[]{5}, new double[]{1}, id >= 38));
        }
    }

    @Test
    public void noTagsOrUnknownTagsGiveNone() {
        assertEquals(-1, choose(new int[0], new double[0], new double[0], true));
        assertEquals(-1, choose(new int[]{29, 46}, new double[]{0, 0}, new double[]{1, 1}, true));
        assertEquals(-1, choose(new int[]{29, 46}, new double[]{0, 0}, new double[]{1, 1}, false));
    }
}
