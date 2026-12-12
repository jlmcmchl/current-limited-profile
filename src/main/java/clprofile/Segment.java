package clprofile;

/**
 * One piece of a profile, with acceleration affine in velocity:
 *
 * <pre>
 *   a(v) = alpha + beta * v
 * </pre>
 *
 * <ul>
 * <li>beta == 0: constant acceleration (current-limited, or cruise with alpha == 0).
 * <li>beta &lt; 0: voltage-limited (back-EMF), the exponential part.
 * </ul>
 *
 * Every quantity has a closed form. They are written as
 * {@code v0 t + a0 t^2 E2(beta t)} etc., so precision holds as beta goes to zero.
 *
 * @param startTime     profile time at which this segment starts, s
 * @param startPosition position at the start of the segment
 * @param startVelocity velocity at the start of the segment
 * @param alpha         constant term of the acceleration
 * @param beta          velocity coefficient of the acceleration, 1/s
 * @param duration      length of the segment, s
 */
public record Segment(
        double startTime,
        double startPosition,
        double startVelocity,
        double alpha,
        double beta,
        double duration) {

    public Segment {
        if (!(duration >= 0) || !Double.isFinite(duration))
            throw new IllegalArgumentException("duration must be finite and non-negative: " + duration);
    }

    public double endTime() {
        return startTime + duration;
    }

    public double endPosition() {
        return positionAt(duration);
    }

    public double endVelocity() {
        return velocityAt(duration);
    }

    /** Position at local time tau (seconds since segment start), clamped to the segment. */
    public double positionAt(double tau) {
        double t = clamp(tau);
        double a0 = alpha + beta * startVelocity;
        return startPosition + startVelocity * t + a0 * t * t * e2(beta * t);
    }

    /** Velocity at local time tau, clamped to the segment. */
    public double velocityAt(double tau) {
        double t = clamp(tau);
        double a0 = alpha + beta * startVelocity;
        return startVelocity + a0 * t * e1(beta * t);
    }

    /** Acceleration at local time tau, clamped to the segment. */
    public double accelerationAt(double tau) {
        return alpha + beta * velocityAt(tau);
    }

    private double clamp(double tau) {
        return Math.max(0, Math.min(duration, tau));
    }

    /**
     * Time for a(v) = alpha + beta v to carry velocity from v0 to v1.
     *
     * @throws IllegalArgumentException if v1 is not reachable from v0 (wrong
     *                                  direction, or beyond the asymptote)
     */
    public static double timeToVelocity(double v0, double v1, double alpha, double beta) {
        double dv = v1 - v0;
        if (dv == 0)
            return 0;
        double a0 = alpha + beta * v0;
        if (a0 == 0 || Math.signum(a0) != Math.signum(dv))
            throw new IllegalArgumentException(
                    String.format("v=%g is not reachable from v=%g with a=%g%+gv", v1, v0, alpha, beta));
        double y = beta * dv / a0;
        if (y <= -1)
            throw new IllegalArgumentException(
                    String.format("v=%g is beyond the asymptote of a=%g%+gv from v=%g", v1, alpha, beta, v0));
        return dv / a0 * l1(y);
    }

    /** Displacement while a(v) = alpha + beta v carries velocity from v0 to v1. */
    public static double displacementToVelocity(double v0, double v1, double alpha, double beta) {
        double t = timeToVelocity(v0, v1, alpha, beta);
        double a0 = alpha + beta * v0;
        return v0 * t + a0 * t * t * e2(beta * t);
    }

    /** expm1(z)/z, continuous at 0. */
    static double e1(double z) {
        if (Math.abs(z) < 1e-5)
            return 1 + z / 2 + z * z / 6;
        return Math.expm1(z) / z;
    }

    /** (expm1(z) - z)/z^2, continuous at 0. */
    static double e2(double z) {
        if (Math.abs(z) < 1e-3)
            return 0.5 + z / 6 + z * z / 24 + z * z * z / 120;
        return (Math.expm1(z) - z) / (z * z);
    }

    /** log1p(y)/y, continuous at 0. */
    static double l1(double y) {
        if (Math.abs(y) < 1e-5)
            return 1 - y / 2 + y * y / 3;
        return Math.log1p(y) / y;
    }
}
