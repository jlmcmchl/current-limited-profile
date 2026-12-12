package clprofile;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import org.junit.jupiter.api.Test;

/**
 * A Segment is one piece of the profile with acceleration affine in velocity,
 * a = alpha + beta * v. beta == 0 is the constant-acceleration (current-limited)
 * case; beta < 0 is the back-EMF (voltage-limited) case. Everything is checked
 * against an RK4 integration of the same ODE, which shares no code with the
 * closed form.
 */
class SegmentTest {

    /** RK4 of x' = v, v' = alpha + beta v. Returns {x, v}. */
    static double[] rk4(double x0, double v0, double alpha, double beta, double t) {
        int n = 20000;
        double h = t / n;
        double x = x0;
        double v = v0;
        for (int i = 0; i < n; i++) {
            double k1x = v, k1v = alpha + beta * v;
            double v2 = v + 0.5 * h * k1v;
            double k2x = v2, k2v = alpha + beta * v2;
            double v3 = v + 0.5 * h * k2v;
            double k3x = v3, k3v = alpha + beta * v3;
            double v4 = v + h * k3v;
            double k4x = v4, k4v = alpha + beta * v4;
            x += h / 6 * (k1x + 2 * k2x + 2 * k3x + k4x);
            v += h / 6 * (k1v + 2 * k2v + 2 * k3v + k4v);
        }
        return new double[] { x, v };
    }

    @Test
    void constantAccelerationMatchesKinematics() {
        Segment s = new Segment(0, 1.0, 2.0, 3.0, 0.0, 1.5);
        assertEquals(1.0 + 2.0 * 0.7 + 0.5 * 3.0 * 0.7 * 0.7, s.positionAt(0.7), 1e-12);
        assertEquals(2.0 + 3.0 * 0.7, s.velocityAt(0.7), 1e-12);
        assertEquals(3.0, s.accelerationAt(0.7), 1e-12);
    }

    @Test
    void affineAccelerationMatchesRk4() {
        // motor-like: stall accel 40, free speed 5 -> beta = -8
        double[] ref = rk4(-0.3, 3.125, 40.0, -8.0, 0.4);
        Segment s = new Segment(0, -0.3, 3.125, 40.0, -8.0, 0.4);
        assertEquals(ref[0], s.positionAt(0.4), 1e-10);
        assertEquals(ref[1], s.velocityAt(0.4), 1e-10);
        assertEquals(40.0 - 8.0 * ref[1], s.accelerationAt(0.4), 1e-9);
    }

    @Test
    void affineDecelerationMatchesRk4() {
        // plugging: a = -S_B - (S_B/v_B) v, decelerating from 4 m/s
        double[] ref = rk4(2.0, 4.0, -30.0, -6.0, 0.08);
        Segment s = new Segment(0, 2.0, 4.0, -30.0, -6.0, 0.08);
        assertEquals(ref[0], s.positionAt(0.08), 1e-10);
        assertEquals(ref[1], s.velocityAt(0.08), 1e-10);
    }

    @Test
    void tinyBetaIsContinuousWithConstantCase() {
        // expm1/log1p formulation must not lose precision as beta -> 0
        Segment affine = new Segment(0, 0.0, 1.0, 10.0, -1e-12, 0.5);
        Segment constant = new Segment(0, 0.0, 1.0, 10.0, 0.0, 0.5);
        assertEquals(constant.positionAt(0.5), affine.positionAt(0.5), 1e-9);
        assertEquals(constant.velocityAt(0.5), affine.velocityAt(0.5), 1e-9);
    }

    @Test
    void seriesBranchesAgreeWithClosedFormsAtTheirThresholds() {
        // e1, l1 switch to series below 1e-5; e2 below 1e-3. Both sides must agree.
        // Evaluate just inside each threshold (series branch) and compare with the
        // closed form at the same argument.
        for (double t : new double[] { 1e-5, -1e-5 }) {
            double z = t * (1 - 1e-9);
            assertEquals(Math.expm1(z) / z, Segment.e1(z), 1e-15, "e1 at " + z);
            assertEquals(Math.log1p(z) / z, Segment.l1(z), 1e-15, "l1 at " + z);
        }
        for (double t : new double[] { 1e-3, -1e-3 }) {
            double z = t * (1 - 1e-9);
            // closed form loses ~1e-13 to cancellation here; series truncation is ~1e-15
            assertEquals((Math.expm1(z) - z) / (z * z), Segment.e2(z), 1e-12, "e2 at " + z);
        }
    }

    @Test
    void timeToVelocityInvertsVelocityAt() {
        double t = Segment.timeToVelocity(3.125, 4.5, 40.0, -8.0);
        Segment s = new Segment(0, 0, 3.125, 40.0, -8.0, t);
        assertEquals(4.5, s.velocityAt(t), 1e-12);
        assertEquals((4.5 - 1.0) / 3.0, Segment.timeToVelocity(1.0, 4.5, 3.0, 0.0), 1e-12);
    }

    @Test
    void timeToVelocityRejectsUnreachableTargets() {
        // asymptote of a = 40 - 8v is v = 5; 5.1 is never reached
        assertThrows(IllegalArgumentException.class, () -> Segment.timeToVelocity(3.0, 5.1, 40.0, -8.0));
        // accelerating, can't go down
        assertThrows(IllegalArgumentException.class, () -> Segment.timeToVelocity(3.0, 2.0, 15.0, 0.0));
    }

    @Test
    void displacementToVelocityMatchesPositionAtThatTime() {
        double dx = Segment.displacementToVelocity(3.125, 4.5, 40.0, -8.0);
        double t = Segment.timeToVelocity(3.125, 4.5, 40.0, -8.0);
        assertEquals(new Segment(0, 0, 3.125, 40.0, -8.0, t).positionAt(t), dx, 1e-12);
        assertEquals((4.5 * 4.5 - 1.0) / (2 * 3.0), Segment.displacementToVelocity(1.0, 4.5, 3.0, 0.0), 1e-12);
    }

    @Test
    void timesAreRelativeToSegmentStartAndClamped() {
        Segment s = new Segment(10.0, 0.0, 1.0, 2.0, 0.0, 1.0);
        // local time: positionAt takes time since segment start, clamped to [0, duration]
        assertEquals(s.positionAt(1.0), s.positionAt(5.0), 0.0);
        assertEquals(0.0, s.positionAt(-1.0), 0.0);
        assertEquals(11.0, s.endTime(), 0.0);
    }
}
