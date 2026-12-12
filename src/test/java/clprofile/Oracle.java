package clprofile;

/**
 * Independent reference implementation, for tests only. It shares no code with
 * the profile: limits are evaluated straight from the raw record fields, and
 * times and distances come from numerical quadrature, not closed forms.
 *
 * <p>
 * Minimum-time search: by Pontryagin the optimal control is bang-(cruise)-bang.
 * For each initial push direction sigma, scan every switch velocity for one
 * where the trajectory lands exactly on the goal, refine by bisection, and keep
 * the fastest. This does not use the profile's switching-curve rule to choose
 * the direction.
 */
final class Oracle {
    private Oracle() {
    }

    /** Max acceleration in +x while moving at signed velocity v, pushing toward +x. */
    static double pushPositive(Constraints c, double v) {
        if (v >= 0) {
            DirectionLimits p = c.positive();
            return Math.min(p.currentAccel(), p.stallAccel() * (1 - v / p.freeSpeed()));
        }
        DirectionLimits n = c.negative(); // moving -x, pushing +x: braking with the negative set
        return Math.min(n.currentDecel(), n.plugDecel() * (1 + (-v) / n.plugSpeed()));
    }

    /** Max acceleration magnitude in -x while moving at signed velocity v, pushing toward -x. */
    static double pushNegative(Constraints c, double v) {
        if (v <= 0) {
            DirectionLimits n = c.negative();
            return Math.min(n.currentAccel(), n.stallAccel() * (1 - (-v) / n.freeSpeed()));
        }
        DirectionLimits p = c.positive(); // moving +x, pushing -x: braking with the positive set
        return Math.min(p.currentDecel(), p.plugDecel() * (1 + v / p.plugSpeed()));
    }

    /** Signed acceleration bounds [lo, hi] at velocity v. */
    static double[] bounds(Constraints c, double v) {
        return new double[] { -pushNegative(c, v), pushPositive(c, v) };
    }

    /**
     * Integral over velocity of f(v)/a(v) from v1 to v2 (v1 <= v2), where a(v) is
     * the magnitude of the acceleration along the arc. 16-point composite
     * Gauss-Legendre on many panels.
     */
    private static double integrate(java.util.function.DoubleUnaryOperator f, double v1, double v2) {
        if (v2 <= v1)
            return 0;
        // The limit set changes at v = 0 (moving one way vs the other), so the
        // integrand jumps there; Gauss-Legendre across a jump only converges O(h).
        if (v1 < 0 && v2 > 0)
            return integrateSmooth(f, v1, 0) + integrateSmooth(f, 0, v2);
        return integrateSmooth(f, v1, v2);
    }

    private static double integrateSmooth(java.util.function.DoubleUnaryOperator f, double v1, double v2) {
        final int panels = 400;
        double h = (v2 - v1) / panels;
        double sum = 0;
        for (int i = 0; i < panels; i++) {
            double lo = v1 + i * h;
            for (int k = 0; k < GL_X.length; k++) {
                double v = lo + 0.5 * h * (GL_X[k] + 1);
                sum += GL_W[k] * 0.5 * h * f.applyAsDouble(v);
            }
        }
        return sum;
    }

    /** {time, displacement} pushing +x from v1 up to v2. */
    private static double[] arcUp(Constraints c, double v1, double v2) {
        return new double[] {
                integrate(v -> 1 / pushPositive(c, v), v1, v2),
                integrate(v -> v / pushPositive(c, v), v1, v2) };
    }

    /** {time, displacement} pushing -x from v1 down to v2 (v1 >= v2). */
    private static double[] arcDown(Constraints c, double v1, double v2) {
        return new double[] {
                integrate(v -> 1 / pushNegative(c, v), v2, v1),
                integrate(v -> v / pushNegative(c, v), v2, v1) };
    }

    /**
     * Fastest bang-(cruise)-bang time with the first push toward +x, or +inf if
     * none lands on the goal.
     */
    private static double fastestPushingPositive(Constraints c, double x0, double v0, double xg, double vg) {
        double cap = c.positive().maxVelocity();
        double lo = Math.max(v0, vg);
        if (lo > cap)
            return Double.POSITIVE_INFINITY;
        java.util.function.DoubleUnaryOperator miss = vs -> {
            double[] up = arcUp(c, v0, vs);
            double[] down = arcDown(c, vs, vg);
            return x0 + up[1] + down[1] - xg;
        };
        double best = Double.POSITIVE_INFINITY;
        // cruise: land short at the cap, close the gap at constant speed
        double atCap = miss.applyAsDouble(cap);
        if (atCap <= 0) {
            double[] up = arcUp(c, v0, cap);
            double[] down = arcDown(c, cap, vg);
            best = up[0] + down[0] + (-atCap) / cap;
        }
        // switch below the cap: scan for sign changes of the miss distance
        final int n = 300;
        double prevV = lo;
        double prevM = miss.applyAsDouble(lo);
        if (Math.abs(prevM) < 1e-12)
            best = Math.min(best, time(c, v0, lo, vg));
        for (int i = 1; i <= n; i++) {
            double v = lo + (cap - lo) * i / n;
            double m = miss.applyAsDouble(v);
            if (Math.signum(m) != Math.signum(prevM) && prevM != 0) {
                double a = prevV, b = v, ma = prevM;
                for (int k = 0; k < 80; k++) {
                    double mid = 0.5 * (a + b);
                    double mm = miss.applyAsDouble(mid);
                    if (Math.signum(mm) == Math.signum(ma)) {
                        a = mid;
                        ma = mm;
                    } else {
                        b = mid;
                    }
                }
                best = Math.min(best, time(c, v0, 0.5 * (a + b), vg));
            }
            prevV = v;
            prevM = m;
        }
        return best;
    }

    private static double time(Constraints c, double v0, double vs, double vg) {
        return arcUp(c, v0, vs)[0] + arcDown(c, vs, vg)[0];
    }

    /** Minimum time from (x0, v0) to (xg, vg), over both initial push directions. */
    static double minimumTime(Constraints c, double x0, double v0, double xg, double vg) {
        double pos = fastestPushingPositive(c, x0, v0, xg, vg);
        double neg = fastestPushingPositive(c.mirrored(), -x0, -v0, -xg, -vg);
        return Math.min(pos, neg);
    }

    // 16-point Gauss-Legendre nodes and weights on [-1, 1].
    private static final double[] GL_X = {
            -0.9894009349916499, -0.9445750230732326, -0.8656312023878318, -0.7554044083550030,
            -0.6178762444026438, -0.4580167776572274, -0.2816035507792589, -0.0950125098376374,
            0.0950125098376374, 0.2816035507792589, 0.4580167776572274, 0.6178762444026438,
            0.7554044083550030, 0.8656312023878318, 0.9445750230732326, 0.9894009349916499 };
    private static final double[] GL_W = {
            0.0271524594117541, 0.0622535239386479, 0.0951585116824928, 0.1246289712555339,
            0.1495959888165767, 0.1691565193950025, 0.1826034150449236, 0.1894506104550685,
            0.1894506104550685, 0.1826034150449236, 0.1691565193950025, 0.1495959888165767,
            0.1246289712555339, 0.0951585116824928, 0.0622535239386479, 0.0271524594117541 };
}
