package clprofile;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.trajectory.ExponentialProfile;
import org.wpilib.math.trajectory.TrapezoidProfile;

class ProfileTest {
    /** S = 40, v_f = 5, a_I = 15, d = 20, cruise 4.9: the motor from the design notes. */
    static final Constraints MOTOR = Constraints.symmetric(DirectionLimits.motor(4.9, 40, 5, 15, 20));

    static Plan plan(Constraints c, double x0, double v0, double xg, double vg) {
        return new CurrentLimitedProfile(c).plan(new MotionState(x0, v0), new MotionState(xg, vg));
    }

    // ---------------------------------------------------------------- rest to rest

    @Test
    void shortMoveIsAnAsymmetricTrapezoid() {
        // peak below v* = 3.125, so both sides are constant-acceleration
        Plan p = plan(MOTOR, 0, 0, 0.3, 0);
        double vp = Math.sqrt(2 * 0.3 / (1 / 15.0 + 1 / 20.0));
        assertEquals(vp, p.peakVelocity(), 1e-12);
        assertEquals(vp / 15 + vp / 20, p.duration(), 1e-12);
    }

    @Test
    void mediumMoveMatchesTheVerifiedDesignNumbers() {
        // values from the brute-force simulation in the design notes
        Plan p = plan(MOTOR, 0, 0, 1.0, 0);
        assertEquals(3.98702, p.peakVelocity(), 1e-5);
        assertEquals(0.48465, p.duration(), 1e-5);
        Plan q = plan(MOTOR, 0, 0, 0.5, 0);
        assertEquals(2.92770, q.peakVelocity(), 1e-5);
        assertEquals(0.34157, q.duration(), 1e-5);
    }

    @Test
    void longMoveCruisesAtTheCap() {
        Plan p = plan(MOTOR, 0, 0, 10, 0);
        assertEquals(4.9, p.peakVelocity(), 1e-12);
        assertTrue(p.segments().stream().anyMatch(s -> s.alpha() == 0 && s.beta() == 0 && s.duration() > 1),
                "expected a long cruise segment");
    }

    @Test
    void asymmetricElevatorUpMatchesBisectionReference() {
        // design-notes asym.py, "elevator up": gravity folded in, cap 0.98 v_f'
        double g = 9.8;
        double vf = 5 * (40 - g) / 40;
        DirectionLimits up = new DirectionLimits(0.98 * vf, 15 - g, 40 - g, vf, 20 + g, 40 + g, 5 * (40 + g) / 40);
        Plan p = plan(new Constraints(up, up), 0, 0, 0.8, 0);
        assertEquals(2.66156, p.peakVelocity(), 1e-5);
    }

    @Test
    void brakingLimitAbovePluggingCapacityMatchesBisectionReference() {
        // design-notes asym.py, third case: braking voltage-limited everywhere
        DirectionLimits strong = new DirectionLimits(0.98 * 5, 15, 40, 5, 60, 30, 5);
        Plan p = plan(Constraints.symmetric(strong), 0, 0, 0.8, 0);
        assertEquals(4.02428, p.peakVelocity(), 1e-5);
    }

    // ---------------------------------------------------------------- WPILib oracles

    @Test
    void negligibleBackEmfMatchesWpilibTrapezoid() {
        // S and v_f enormous: back-EMF never binds, a_I == d: a symmetric trapezoid
        DirectionLimits trap = new DirectionLimits(3.0, 8.0, 1e7, 1e4, 8.0, 1e7, 1e4);
        CurrentLimitedProfile ours = new CurrentLimitedProfile(Constraints.symmetric(trap));
        TrapezoidProfile wpi = new TrapezoidProfile(new TrapezoidProfile.Constraints(3.0, 8.0));
        double[][] cases = {
                { 0, 0, 4, 0 }, { 0, 0, 0.5, 0 }, { 1, 2, -3, 0 }, { 0, -2.5, 2, 0 },
                { 0, 2.9, 0.2, 0 }, { -1, 1, 3, 0 }, { 0, 0, -6, 0 } };
        for (double[] k : cases) {
            var cur = new TrapezoidProfile.State(k[0], k[1]);
            var goal = new TrapezoidProfile.State(k[2], k[3]);
            MotionState c = new MotionState(k[0], k[1]);
            MotionState g = new MotionState(k[2], k[3]);
            assertEquals(wpi.timeLeftUntil(cur, goal), ours.timeLeftUntil(c, g), 1e-6, "duration " + str(k));
            for (double t = 0; t < 3; t += 0.01) {
                var w = wpi.calculate(t, cur, goal);
                Sample s = ours.calculate(t, c, g);
                assertEquals(w.position, s.position(), 1e-6, "x at t=" + t + " " + str(k));
                assertEquals(w.velocity, s.velocity(), 1e-6, "v at t=" + t + " " + str(k));
            }
        }
    }

    @Test
    void currentLimitThatNeverBindsMatchesWpilibExponential() {
        // a_I > S and d huge: voltage-limited everywhere, plugging line = motor line.
        // WPILib: a = A v + B u, A = -S/v_f, B u = +-S. Cap just under v_f; moves
        // chosen so the peak stays below it.
        double s = 40, vf = 5;
        DirectionLimits expo = new DirectionLimits(vf * (1 - 1e-9), 1.01 * s, s, vf, 1e9, s, vf);
        CurrentLimitedProfile ours = new CurrentLimitedProfile(Constraints.symmetric(expo));
        ExponentialProfile wpi = new ExponentialProfile(
                ExponentialProfile.Constraints.fromStateSpace(1.0, -s / vf, s));
        double[][] cases = { { 0, 0, 1, 0 }, { 0, 0, -0.4, 0 }, { 0.5, 2, 2, 0 }, { 0, -3, 1, 0 }, { 0, 3, 0.1, 0 } };
        for (double[] k : cases) {
            var cur = new ExponentialProfile.State(k[0], k[1]);
            var goal = new ExponentialProfile.State(k[2], k[3]);
            MotionState c = new MotionState(k[0], k[1]);
            MotionState g = new MotionState(k[2], k[3]);
            assertEquals(wpi.timeLeftUntil(cur, goal), ours.timeLeftUntil(c, g), 1e-6, "duration " + str(k));
            for (double t = 0; t < 1.5; t += 0.01) {
                var w = wpi.calculate(t, cur, goal);
                Sample smp = ours.calculate(t, c, g);
                assertEquals(w.position, smp.position(), 1e-6, "x at t=" + t + " " + str(k));
                assertEquals(w.velocity, smp.velocity(), 1e-6, "v at t=" + t + " " + str(k));
            }
        }
    }

    // ---------------------------------------------------------------- root finding

    @Test
    void newtonInTimeConvergesQuicklyAcrossDistances() {
        int worst = 0;
        for (double d = 0.31; d < 3.5; d += 0.01) {
            Plan p = plan(MOTOR, 0, 0, d, 0);
            worst = Math.max(worst, p.rootIterations());
        }
        assertTrue(worst <= 6, "worst Newton iteration count " + worst);
    }

    // ---------------------------------------------------------------- edge cases

    @Test
    void startAtGoalIsAnEmptyPlan() {
        Plan p = plan(MOTOR, 1.5, 0, 1.5, 0);
        assertEquals(0, p.duration(), 0);
        Sample s = p.sample(0.3);
        assertEquals(1.5, s.position(), 0);
        assertEquals(0, s.velocity(), 0);
        assertEquals(0, s.acceleration(), 0);
    }

    @Test
    void startMovingAwayFromGoalBrakesThenReturns() {
        Plan p = plan(MOTOR, 0, -3, 1, 0);
        assertTrue(p.sample(0).acceleration() > 0, "first push must be toward the goal");
        assertTrue(p.duration() > 3 / 20.0, "must at least stop first");
        assertEquals(1, p.sample(p.duration()).position(), 1e-9);
    }

    @Test
    void tooFastToStopOvershootsAndComesBack() {
        // 4 m/s needs 0.4 m to stop at 20 m/s^2; goal is only 0.1 m ahead
        Plan p = plan(MOTOR, 0, 4, 0.1, 0);
        double maxX = 0;
        for (double t = 0; t <= p.duration(); t += 1e-3)
            maxX = Math.max(maxX, p.sample(t).position());
        assertTrue(maxX > 0.1 + 0.2, "should overshoot, max x " + maxX);
        assertEquals(0.1, p.sample(p.duration()).position(), 1e-9);
    }

    @Test
    void startAboveCapBrakesDownToIt() {
        Plan p = plan(MOTOR, 0, 4.95, 20, 0);
        assertTrue(p.sample(0).acceleration() < 0);
        Sample later = p.sample(0.01);
        assertTrue(later.velocity() < 4.95);
        assertEquals(20, p.sample(p.duration()).position(), 1e-9);
    }

    @Test
    void goalVelocityBeyondCapIsClamped() {
        Plan p = plan(MOTOR, 0, 0, 5, 7);
        assertEquals(4.9, p.sample(p.duration()).velocity(), 1e-12);
    }

    @Test
    void movingGoalArrivesAtGoalVelocity() {
        Plan p = plan(MOTOR, 0, 0, 2, 1.5);
        Sample end = p.sample(p.duration());
        assertEquals(2, end.position(), 1e-9);
        assertEquals(1.5, end.velocity(), 1e-9);
    }

    @Test
    void replanningOnTheFinalArcIntoAMovingGoalDoesNotLoopAround() {
        // Regression (property seed 10): on the final arc accelerating toward a
        // fast goal velocity, time-to-go is discontinuous across the switching
        // curve. A replan from a point on the plan must follow the arc, not flip
        // to a loop-around because of rounding.
        CurrentLimitedProfile prof = new CurrentLimitedProfile(MOTOR);
        MotionState goal = new MotionState(0.5, -4.0);
        Plan p = prof.plan(new MotionState(0, 0), goal);
        for (double t = 0.05; t < p.duration(); t += 0.0137) {
            Sample mid = p.sample(t);
            double remaining = prof.plan(mid.state(), goal).duration();
            assertEquals(p.duration() - t, remaining, 1e-7, "replan at t=" + t);
        }
    }

    @Test
    void calculateIsSampleOfPlanAndHoldsGoalAfterTheEnd() {
        CurrentLimitedProfile prof = new CurrentLimitedProfile(MOTOR);
        MotionState c = new MotionState(0, 0);
        MotionState g = new MotionState(1, 0);
        Plan p = prof.plan(c, g);
        assertEquals(p.sample(0.02), prof.calculate(0.02, c, g));
        Sample after = prof.calculate(p.duration() + 1, c, g);
        assertEquals(1, after.position(), 0);
        assertEquals(0, after.velocity(), 0);
        assertEquals(0, after.acceleration(), 0);
        assertEquals(p.duration(), prof.timeLeftUntil(c, g), 0);
    }

    private static String str(double[] k) {
        return java.util.Arrays.toString(k);
    }
}
