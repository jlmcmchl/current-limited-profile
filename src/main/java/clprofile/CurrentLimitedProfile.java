package clprofile;

import java.util.ArrayList;
import java.util.List;

/**
 * Time-optimal 1-D motion profile for a current-limited DC motor.
 *
 * <p>
 * At every speed the acceleration available is the lesser of a current limit
 * (constant: the trapezoid part) and a voltage limit (affine in speed: the
 * exponential part); see {@link DirectionLimits}. Each direction of travel has
 * its own limits, so constant loads like gravity are handled by
 * {@link Constraints#withConstantAccel}.
 *
 * <p>
 * The plan is bang-(cruise)-bang: push toward the goal at full effort, cruise
 * at the cap if it is reached, then push the other way along the curve that
 * lands exactly on the goal. Every piece is closed form, so the duration is
 * known exactly and sampling is cheap. The only iterative step is finding the
 * switch point when it falls in an exponential regime: Newton's method in the
 * time variable of that regime, bracketed and safeguarded.
 *
 * <p>
 * Plans are time-consistent: replanning from any point on a plan reproduces the
 * rest of it, so it is safe to replan from the current setpoint every loop.
 */
public final class CurrentLimitedProfile {
    /** Hybrid Newton/bisection converges in about 2 log2(1/eps) ~ 100 iterations worst case. */
    private static final int MAX_ITERATIONS = 200;

    private final Constraints constraints;

    public CurrentLimitedProfile(Constraints constraints) {
        this.constraints = constraints;
    }

    public Constraints constraints() {
        return constraints;
    }

    /** The profile state dt seconds after current, heading for goal. */
    public Sample calculate(double dt, MotionState current, MotionState goal) {
        return plan(current, goal).sample(dt);
    }

    /** Time from current to goal, s. */
    public double timeLeftUntil(MotionState current, MotionState goal) {
        return plan(current, goal).duration();
    }

    /** Plan the whole move from current to goal. */
    public Plan plan(MotionState current, MotionState goal) {
        double posCap = constraints.positive().maxVelocity();
        double negCap = constraints.negative().maxVelocity();
        MotionState g = new MotionState(goal.position(), clamp(goal.velocity(), -negCap, posCap));

        List<Segment> out = new ArrayList<>();
        double x0 = current.position();
        double v0 = current.velocity();

        // Faster than a cap: brake down to it first, then plan from there.
        if (v0 > posCap || v0 < -negCap) {
            double target = v0 > posCap ? posCap : -negCap;
            double effort = v0 > posCap ? -1 : 1;
            appendArc(out, constraints, effort, 0, x0, v0, target);
            Segment last = out.get(out.size() - 1);
            x0 = last.endPosition();
            v0 = target;
        }

        if (x0 == g.position() && v0 == g.velocity()) {
            return new Plan(current, g, out, v0, 0);
        }

        // Which way to push first: left of the switching curve through the goal
        // means +. States within ON_CURVE of the curve count as on it, and follow
        // it. This matters for moving goals: where the final arc accelerates
        // toward the goal velocity, time-to-go is discontinuous across the curve
        // (just past it, the only way in is to loop around), so without the
        // tolerance a replan from a point on the plan could flip on rounding.
        double tol = onCurveTolerance(x0, g.position());
        double sigma = x0 <= switchingCurve(constraints, v0, g) + tol ? 1 : -1;

        // Solve in a frame where the first push is +.
        Constraints c = sigma > 0 ? constraints : constraints.mirrored();
        Frame f = new Frame(c, sigma * x0, sigma * v0, sigma * g.position(), sigma * g.velocity(), tol);
        double t0 = out.isEmpty() ? 0 : out.get(out.size() - 1).endTime();
        List<Segment> main = f.build(t0);
        for (Segment s : main) {
            out.add(sigma > 0 ? s
                    : new Segment(s.startTime(), -s.startPosition(), -s.startVelocity(), -s.alpha(), s.beta(),
                            s.duration()));
        }
        return new Plan(current, g, out, sigma * f.peak, f.iterations);
    }

    /** Distance from the switching curve that counts as being on it. */
    private static double onCurveTolerance(double x0, double xg) {
        return 1e-10 * Math.max(1, Math.max(Math.abs(x0), Math.abs(xg)));
    }

    /**
     * Position of the switching curve at velocity v: the state from which a
     * single full push (toward -x if v is above the goal velocity, +x if below)
     * lands exactly on the goal.
     */
    private static double switchingCurve(Constraints c, double v, MotionState goal) {
        double vg = goal.velocity();
        if (v >= vg)
            return goal.position() - arcDisplacement(c, -1, v, vg);
        return goal.position() - arcDisplacement(c, 1, v, vg);
    }

    /** The planning problem in the frame where the first push is toward +x. */
    private static final class Frame {
        final Constraints c;
        final double x0, v0, xg, vg, cap, tol;
        double peak;
        int iterations;

        Frame(Constraints c, double x0, double v0, double xg, double vg, double tol) {
            this.tol = tol;
            this.c = c;
            this.x0 = x0;
            this.v0 = v0;
            this.xg = xg;
            this.vg = vg;
            this.cap = c.positive().maxVelocity();
        }

        /** Position reached by pushing + from (x0, v0) until velocity v (v >= v0). */
        double forward(double v) {
            return x0 + arcDisplacement(c, 1, v0, v);
        }

        /** Position from which pushing - at velocity v lands on (xg, vg) (v >= vg). */
        double backward(double v) {
            return xg - arcDisplacement(c, -1, v, vg);
        }

        /** Gap between the curves; decreasing in v for v > 0. */
        double gap(double v) {
            return backward(v) - forward(v);
        }

        List<Segment> build(double t0) {
            double vLow = Math.max(v0, vg);
            double cruise = 0;
            if (gap(vLow) <= tol) {
                // Already on a curve into the goal: a single push, no switch.
                peak = vLow;
            } else if (gap(cap) >= 0) {
                peak = cap;
                cruise = gap(cap);
            } else {
                // gap(vLow) > 0, and gap increases with v up to v = 0, so the root
                // is in (max(vLow, 0), cap), where gap is strictly decreasing.
                peak = solve(Math.max(vLow, 0));
            }

            List<Segment> segs = new ArrayList<>();
            double t = appendArc(segs, c, 1, t0, x0, v0, peak);
            double x = segs.isEmpty() ? x0 : segs.get(segs.size() - 1).endPosition();
            if (cruise > 0) {
                Segment s = new Segment(t, x, peak, 0, 0, cruise / peak);
                segs.add(s);
                t = s.endTime();
                x = s.endPosition();
            }
            appendArc(segs, c, -1, t, x, peak, vg);
            return segs;
        }

        /** Root of gap(v) in (lo, cap), where gap(lo) > 0 > gap(cap). */
        double solve(double lo) {
            // breakpoints where either curve changes regime
            double[] pts = sortedWithin(lo, cap,
                    c.positive().accelCrossover(), c.positive().brakeCrossover());
            double a = pts[0];
            double ga = gap(a);
            for (int i = 1; i < pts.length; i++) {
                double b = pts[i];
                double gb = gap(b);
                if (gb <= 0)
                    return solvePiece(a, b, ga);
                a = b;
                ga = gb;
            }
            throw new IllegalStateException("no sign change in gap; this is a bug");
        }

        /** Solve within one piece where both curves have a single regime. */
        double solvePiece(double a, double b, double ga) {
            double mid = 0.5 * (a + b);
            Regime rf = regimeAt(c, 1, mid);
            Regime rb = regimeAt(c, -1, mid);
            if (rf.beta == 0 && rb.beta == 0) {
                // both constant: gap(v) = ga - (v^2 - a^2)(1/2a_f + 1/2|a_b|)
                double k = 0.5 / rf.alpha + 0.5 / -rb.alpha;
                iterations = 0;
                return Math.min(b, Math.sqrt(a * a + ga / k));
            }
            // Newton in s, the time spent on the forward regime past velocity a.
            double sHi = Segment.timeToVelocity(a, b, rf.alpha, rf.beta);
            double sLo = 0;
            double xa = forward(a);
            double xbA = backward(a);
            Segment probe = new Segment(0, xa, a, rf.alpha, rf.beta, sHi);
            // Start from the local trapezoid: treat both accelerations as constant at
            // their values at v = a. Exact when both regimes are constant, close
            // otherwise, and well-behaved near v = 0 where gap'(v) vanishes.
            double k = 0.5 / (rf.alpha + rf.beta * a) + 0.5 / -(rb.alpha + rb.beta * a);
            double vGuess = Math.min(b, Math.sqrt(a * a + ga / k));
            double s = Math.min(sHi, Segment.timeToVelocity(a, vGuess, rf.alpha, rf.beta));
            // Converged when the gap is at rounding level for these positions. A
            // small step alone is not proof: slow convergence also takes small steps.
            double gTol = 1e-13 * Math.max(1, Math.max(Math.abs(xa), Math.abs(xbA)));
            double prevG = Double.POSITIVE_INFINITY;
            for (int i = 1; i <= MAX_ITERATIONS; i++) {
                double v = probe.velocityAt(s);
                double xb = xbA - Segment.displacementToVelocity(v, a, rb.alpha, rb.beta);
                double g = xb - probe.positionAt(s);
                if (Math.abs(g) <= gTol) {
                    iterations = i;
                    return v;
                }
                if (g > 0)
                    sLo = s;
                else
                    sHi = s;
                double af = rf.alpha + rf.beta * v;
                double ab = -(rb.alpha + rb.beta * v);
                double dg = -v * (1 + af / ab);
                // Newton, unless it leaves the bracket or the last step failed to
                // halve |g|; then bisect. Guarantees convergence whatever the slope.
                double next = dg < 0 && Math.abs(g) <= 0.5 * prevG ? s - g / dg : Double.NaN;
                if (!(next >= sLo && next <= sHi))
                    next = 0.5 * (sLo + sHi);
                prevG = Math.abs(g);
                s = next;
                if (sHi - sLo <= 1e-15 * Math.max(1, s)) {
                    iterations = i;
                    return probe.velocityAt(s);
                }
            }
            throw new IllegalStateException("switch point did not converge; this is a bug");
        }
    }

    // ---------------------------------------------------------------- regimes

    /** a = alpha + beta v. */
    record Regime(double alpha, double beta) {
    }

    /**
     * The acceleration regime when pushing with the given effort (+1 toward +x,
     * -1 toward -x) at velocity v. Call with a velocity strictly inside a piece.
     */
    static Regime regimeAt(Constraints c, double effort, double v) {
        DirectionLimits p = c.positive();
        DirectionLimits n = c.negative();
        if (effort > 0) {
            if (v >= 0) {
                // moving +, pushing +: accelerating with the positive set
                return v >= p.accelCrossover()
                        ? new Regime(p.stallAccel(), -p.stallAccel() / p.freeSpeed())
                        : new Regime(p.currentAccel(), 0);
            }
            // moving -, pushing +: braking with the negative set
            return -v < n.brakeCrossover()
                    ? new Regime(n.plugDecel(), -n.plugDecel() / n.plugSpeed())
                    : new Regime(n.currentDecel(), 0);
        }
        if (v <= 0) {
            // moving -, pushing -: accelerating with the negative set
            return -v >= n.accelCrossover()
                    ? new Regime(-n.stallAccel(), -n.stallAccel() / n.freeSpeed())
                    : new Regime(-n.currentAccel(), 0);
        }
        // moving +, pushing -: braking with the positive set
        return v < p.brakeCrossover()
                ? new Regime(-p.plugDecel(), -p.plugDecel() / p.plugSpeed())
                : new Regime(-p.currentDecel(), 0);
    }

    /** Velocities where regimes change along an arc of the given effort. */
    private static double[] breakpoints(Constraints c, double effort) {
        if (effort > 0)
            return new double[] { -c.negative().brakeCrossover(), 0, c.positive().accelCrossover() };
        return new double[] { c.positive().brakeCrossover(), 0, -c.negative().accelCrossover() };
    }

    /** Displacement pushing with effort from velocity v1 to v2 (v2 >= v1 for +, v2 <= v1 for -). */
    static double arcDisplacement(Constraints c, double effort, double v1, double v2) {
        double sum = 0;
        double[] pts = arcPoints(c, effort, v1, v2);
        for (int i = 1; i < pts.length; i++) {
            Regime r = regimeAt(c, effort, 0.5 * (pts[i - 1] + pts[i]));
            sum += Segment.displacementToVelocity(pts[i - 1], pts[i], r.alpha, r.beta);
        }
        return sum;
    }

    /** Append the arc as segments; returns the end time. */
    private static double appendArc(
            List<Segment> out, Constraints c, double effort, double t, double x, double v1, double v2) {
        double[] pts = arcPoints(c, effort, v1, v2);
        for (int i = 1; i < pts.length; i++) {
            Regime r = regimeAt(c, effort, 0.5 * (pts[i - 1] + pts[i]));
            double dt = Segment.timeToVelocity(pts[i - 1], pts[i], r.alpha, r.beta);
            if (dt <= 0)
                continue;
            Segment s = new Segment(t, x, pts[i - 1], r.alpha, r.beta, dt);
            out.add(s);
            t = s.endTime();
            x = s.endPosition();
        }
        return t;
    }

    /** v1, the breakpoints strictly between v1 and v2 in travel order, and v2. */
    private static double[] arcPoints(Constraints c, double effort, double v1, double v2) {
        if (v1 == v2)
            return new double[] { v1 };
        double lo = Math.min(v1, v2);
        double hi = Math.max(v1, v2);
        double[] inner = sortedWithin(lo, hi, breakpoints(c, effort));
        if (v1 > v2) {
            for (int i = 0, j = inner.length - 1; i < j; i++, j--) {
                double tmp = inner[i];
                inner[i] = inner[j];
                inner[j] = tmp;
            }
        }
        return inner;
    }

    /** lo, the given points strictly inside (lo, hi) ascending, hi. */
    private static double[] sortedWithin(double lo, double hi, double... pts) {
        double[] inside = java.util.Arrays.stream(pts).filter(p -> p > lo && p < hi).sorted().distinct().toArray();
        double[] out = new double[inside.length + 2];
        out[0] = lo;
        System.arraycopy(inside, 0, out, 1, inside.length);
        out[out.length - 1] = hi;
        return out;
    }

    private static double clamp(double x, double lo, double hi) {
        return Math.max(lo, Math.min(hi, x));
    }
}
