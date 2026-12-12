package clprofile;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import java.util.List;
import java.util.Random;

import org.junit.jupiter.api.Test;

/**
 * Randomized properties over asymmetric constraints and arbitrary start/goal
 * states. Each case is seeded and its parameters are printed on failure, so a
 * failure can be replayed exactly.
 */
class ProfilePropertyTest {
    static final int CASES = 3000;
    static final double X_TOL = 1e-9;
    static final double V_TOL = 1e-9;
    static final double A_TOL = 1e-7;

    record Case(long seed, Constraints c, MotionState start, MotionState goal) {
        @Override
        public String toString() {
            return "seed=" + seed + " " + c + " start=" + start + " goal=" + goal;
        }
    }

    static DirectionLimits randomLimits(Random r) {
        double s = 5 + r.nextDouble() * 195;
        double vf = 0.5 + r.nextDouble() * 19.5;
        double aI = s * (0.2 + r.nextDouble() * 1.3); // sometimes >= S: current never binds
        double d = s * (0.2 + r.nextDouble() * 1.8);
        double sb = s * (0.5 + r.nextDouble() * 1.5);
        double vb = vf * (0.5 + r.nextDouble() * 1.5);
        double cap = vf * (0.3 + r.nextDouble() * 0.69);
        return new DirectionLimits(cap, aI, s, vf, d, sb, vb);
    }

    static Case randomCase(long seed) {
        Random r = new Random(seed);
        DirectionLimits pos = randomLimits(r);
        DirectionLimits neg = r.nextDouble() < 0.2 ? pos : randomLimits(r);
        Constraints c = new Constraints(pos, neg);
        double x0 = (r.nextDouble() - 0.5) * 10;
        double xg = r.nextDouble() < 0.05 ? x0 : (r.nextDouble() - 0.5) * 10;
        double v0 = r.nextDouble() < 0.3 ? 0 : velocityIn(r, c);
        double vg = r.nextDouble() < 0.5 ? 0 : velocityIn(r, c);
        return new Case(seed, c, new MotionState(x0, v0), new MotionState(xg, vg));
    }

    static double velocityIn(Random r, Constraints c) {
        return r.nextBoolean()
                ? r.nextDouble() * c.positive().maxVelocity()
                : -r.nextDouble() * c.negative().maxVelocity();
    }

    static Plan plan(Case k) {
        return new CurrentLimitedProfile(k.c()).plan(k.start(), k.goal());
    }

    interface CaseCheck {
        void check(Case k, Plan p);
    }

    static void forAll(int n, CaseCheck check) {
        for (long seed = 1; seed <= n; seed++) {
            Case k = randomCase(seed);
            Plan p;
            try {
                p = plan(k);
            } catch (RuntimeException e) {
                throw new AssertionError("planning threw for " + k, e);
            }
            try {
                check.check(k, p);
            } catch (AssertionError e) {
                throw new AssertionError(e.getMessage() + "\n  case: " + k, e);
            }
        }
    }

    // ---------------------------------------------------------------- properties

    @Test
    void startsAtStartAndEndsAtGoal() {
        forAll(CASES, (k, p) -> {
            Sample s0 = p.sample(0);
            assertEquals(k.start().position(), s0.position(), X_TOL, "start x");
            assertEquals(k.start().velocity(), s0.velocity(), V_TOL, "start v");
            Sample end = p.sample(p.duration());
            assertEquals(k.goal().position(), end.position(), X_TOL * Math.max(1, p.duration()), "end x");
            assertEquals(k.goal().velocity(), end.velocity(), V_TOL, "end v");
        });
    }

    @Test
    void segmentsTileTimeAndJoinContinuously() {
        forAll(CASES, (k, p) -> {
            List<Segment> segs = p.segments();
            double t = 0;
            for (int i = 0; i < segs.size(); i++) {
                Segment s = segs.get(i);
                assertEquals(t, s.startTime(), 1e-12, "segment " + i + " start time");
                assertTrue(s.duration() >= 0, "negative duration");
                if (i > 0) {
                    Segment prev = segs.get(i - 1);
                    assertEquals(prev.endPosition(), s.startPosition(), X_TOL, "x jump into segment " + i);
                    assertEquals(prev.endVelocity(), s.startVelocity(), V_TOL, "v jump into segment " + i);
                }
                t = s.endTime();
            }
            assertEquals(t, p.duration(), 1e-12, "duration is the sum of segments");
        });
    }

    @Test
    void accelerationNeverExceedsTheLimitsAtTheCurrentVelocity() {
        forAll(CASES, (k, p) -> {
            for (double t : sampleTimes(p)) {
                Sample s = p.sample(t);
                double[] b = Oracle.bounds(k.c(), s.velocity());
                assertTrue(s.acceleration() >= b[0] - A_TOL * scale(b),
                        String.format("a=%g below %g at t=%g v=%g", s.acceleration(), b[0], t, s.velocity()));
                assertTrue(s.acceleration() <= b[1] + A_TOL * scale(b),
                        String.format("a=%g above %g at t=%g v=%g", s.acceleration(), b[1], t, s.velocity()));
            }
        });
    }

    @Test
    void velocityStaysWithinTheCaps() {
        forAll(CASES, (k, p) -> {
            for (double t : sampleTimes(p)) {
                double v = p.sample(t).velocity();
                assertTrue(v <= k.c().positive().maxVelocity() + V_TOL, "v=" + v + " above cap");
                assertTrue(v >= -k.c().negative().maxVelocity() - V_TOL, "v=" + v + " below cap");
            }
        });
    }

    @Test
    void everySegmentIsSaturatedOrCruising() {
        // bang-bang: acceleration sits on a limit, except cruising at the cap
        forAll(CASES, (k, p) -> {
            for (Segment s : p.segments()) {
                if (s.duration() < 1e-9)
                    continue;
                double mid = 0.5 * s.duration();
                double v = s.velocityAt(mid);
                double a = s.accelerationAt(mid);
                double[] b = Oracle.bounds(k.c(), v);
                boolean cruising = Math.abs(a) < 1e-12
                        && (Math.abs(v - k.c().positive().maxVelocity()) < V_TOL
                                || Math.abs(v + k.c().negative().maxVelocity()) < V_TOL);
                boolean saturated = Math.abs(a - b[0]) < A_TOL * scale(b) || Math.abs(a - b[1]) < A_TOL * scale(b);
                assertTrue(cruising || saturated,
                        String.format("unsaturated segment: a=%g bounds=[%g, %g] v=%g", a, b[0], b[1], v));
            }
        });
    }

    @Test
    void replanningFromAnyPointOnThePlanFollowsTheSamePlan() {
        // time consistency: needed because robot code replans from the setpoint every loop
        forAll(CASES, (k, p) -> {
            if (p.duration() == 0)
                return;
            Random r = new Random(k.seed() * 31);
            CurrentLimitedProfile prof = new CurrentLimitedProfile(k.c());
            for (int i = 0; i < 3; i++) {
                double t1 = r.nextDouble() * p.duration();
                Sample mid = p.sample(t1);
                Plan q = prof.plan(mid.state(), k.goal());
                double tol = 1e-7 * Math.max(1, p.duration());
                assertEquals(p.duration() - t1, q.duration(), tol, "remaining time after replan at t=" + t1);
                for (double dt = 0; dt < q.duration(); dt += q.duration() / 20) {
                    assertEquals(p.sample(t1 + dt).position(), q.sample(dt).position(), 1e-6,
                            "replanned x at t=" + t1 + "+" + dt);
                    assertEquals(p.sample(t1 + dt).velocity(), q.sample(dt).velocity(), 1e-6,
                            "replanned v at t=" + t1 + "+" + dt);
                }
            }
        });
    }

    @Test
    void mirroringTheProblemMirrorsThePlan() {
        forAll(CASES, (k, p) -> {
            Plan m = new CurrentLimitedProfile(k.c().mirrored()).plan(
                    new MotionState(-k.start().position(), -k.start().velocity()),
                    new MotionState(-k.goal().position(), -k.goal().velocity()));
            assertEquals(p.duration(), m.duration(), 1e-9 * Math.max(1, p.duration()), "mirrored duration");
            for (double t : sampleTimes(p)) {
                assertEquals(-p.sample(t).position(), m.sample(t).position(), 1e-8, "mirrored x at t=" + t);
                assertEquals(-p.sample(t).velocity(), m.sample(t).velocity(), 1e-8, "mirrored v at t=" + t);
            }
        });
    }

    @Test
    void translatingStartAndGoalTranslatesThePlan() {
        forAll(CASES / 3, (k, p) -> {
            double dx = 123.456;
            Plan q = new CurrentLimitedProfile(k.c()).plan(
                    new MotionState(k.start().position() + dx, k.start().velocity()),
                    new MotionState(k.goal().position() + dx, k.goal().velocity()));
            assertEquals(p.duration(), q.duration(), 1e-8 * Math.max(1, p.duration()));
            for (double t : sampleTimes(p))
                assertEquals(p.sample(t).position() + dx, q.sample(t).position(), 1e-8);
        });
    }

    @Test
    void rootFindingIsAlwaysFast() {
        int[] worst = { 0 };
        forAll(CASES, (k, p) -> worst[0] = Math.max(worst[0], p.rootIterations()));
        assertTrue(worst[0] <= 8, "worst Newton iteration count over random cases: " + worst[0]);
    }

    @Test
    void durationEqualsIndependentMinimumTimeSearch() {
        // the oracle is slow (numerical quadrature + scan), so fewer cases
        forAll(150, (k, p) -> {
            double ref = Oracle.minimumTime(k.c(), k.start().position(), k.start().velocity(),
                    k.goal().position(), k.goal().velocity());
            if (Double.isInfinite(ref))
                fail("oracle found no bang-bang solution, plan duration " + p.duration());
            assertEquals(ref, p.duration(), 1e-6 * Math.max(1, ref), "duration vs minimum-time oracle");
        });
    }

    @Test
    void startsAboveTheCapStillLandOnTheGoal() {
        for (long seed = 1; seed <= 500; seed++) {
            Case k = randomCase(seed);
            Random r = new Random(seed + 99);
            double v0 = r.nextBoolean()
                    ? k.c().positive().maxVelocity() * (1 + 0.2 * r.nextDouble())
                    : -k.c().negative().maxVelocity() * (1 + 0.2 * r.nextDouble());
            Plan p = new CurrentLimitedProfile(k.c()).plan(new MotionState(k.start().position(), v0), k.goal());
            Sample end = p.sample(p.duration());
            assertEquals(k.goal().position(), end.position(), X_TOL * Math.max(1, p.duration()), "seed " + seed);
            assertEquals(k.goal().velocity(), end.velocity(), V_TOL, "seed " + seed);
            for (double t : sampleTimes(p)) {
                Sample s = p.sample(t);
                double[] b = Oracle.bounds(k.c(), s.velocity());
                assertTrue(s.acceleration() >= b[0] - A_TOL * scale(b) && s.acceleration() <= b[1] + A_TOL * scale(b),
                        "infeasible accel, seed " + seed);
            }
        }
    }

    // ---------------------------------------------------------------- helpers

    /** Dense times plus both sides of every segment boundary. */
    static double[] sampleTimes(Plan p) {
        int n = 200;
        List<Segment> segs = p.segments();
        double[] ts = new double[n + 1 + 3 * segs.size()];
        int i = 0;
        for (int j = 0; j <= n; j++)
            ts[i++] = p.duration() * j / n;
        for (Segment s : segs) {
            ts[i++] = s.startTime() + 1e-12;
            ts[i++] = s.startTime() + 0.5 * s.duration();
            ts[i++] = Math.max(s.startTime(), s.endTime() - 1e-12);
        }
        return ts;
    }

    static double scale(double[] b) {
        return Math.max(1, Math.max(Math.abs(b[0]), Math.abs(b[1])));
    }
}
