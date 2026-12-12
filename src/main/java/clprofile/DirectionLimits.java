package clprofile;

/**
 * Motion limits for travel in one direction. All values are positive
 * magnitudes along that direction of travel.
 *
 * <p>
 * Accelerating at speed v (pushing in the direction of travel):
 *
 * <pre>
 *   a_max(v) = min(currentAccel, stallAccel * (1 - v / freeSpeed))
 * </pre>
 *
 * Braking at speed v (pushing against the direction of travel). Plugging gets
 * stronger with speed because back-EMF adds to the applied voltage:
 *
 * <pre>
 *   d_max(v) = min(currentDecel, plugDecel * (1 + v / plugSpeed))
 * </pre>
 *
 * For a bare motor, {@code plugDecel == stallAccel} and
 * {@code plugSpeed == freeSpeed}; use {@link #motor}. They differ once a
 * constant load is folded in with {@link #withConstantAccel}.
 *
 * @param maxVelocity  cruise cap; must be below freeSpeed, which is only
 *                     approached asymptotically
 * @param currentAccel acceleration when the current limit binds (a_I)
 * @param stallAccel   acceleration at zero speed from voltage alone (S)
 * @param freeSpeed    speed where voltage-limited acceleration reaches zero (v_f)
 * @param currentDecel deceleration when the current limit binds (d)
 * @param plugDecel    plugging deceleration at zero speed from voltage alone (S_B)
 * @param plugSpeed    back-EMF speed of the plugging line (v_B)
 */
public record DirectionLimits(
        double maxVelocity,
        double currentAccel,
        double stallAccel,
        double freeSpeed,
        double currentDecel,
        double plugDecel,
        double plugSpeed) {

    public DirectionLimits {
        positive("maxVelocity", maxVelocity);
        positive("currentAccel", currentAccel);
        positive("stallAccel", stallAccel);
        positive("freeSpeed", freeSpeed);
        positive("currentDecel", currentDecel);
        positive("plugDecel", plugDecel);
        positive("plugSpeed", plugSpeed);
        if (!(maxVelocity < freeSpeed))
            throw new IllegalArgumentException(String.format(
                    "maxVelocity %g must be below freeSpeed %g (free speed is only approached asymptotically)",
                    maxVelocity, freeSpeed));
    }

    /**
     * Limits for a bare motor: the plugging line is the same torque-speed line as
     * acceleration.
     */
    public static DirectionLimits motor(
            double maxVelocity, double stallAccel, double freeSpeed, double currentAccel, double currentDecel) {
        return new DirectionLimits(
                maxVelocity, currentAccel, stallAccel, freeSpeed, currentDecel, stallAccel, freeSpeed);
    }

    /**
     * Fold in a constant acceleration c acting along this direction of travel
     * (negative opposes travel, e.g. gravity on an elevator going up).
     *
     * <p>
     * Acceleration gains c, braking loses c. The current-limited values shift
     * by c; the voltage lines keep their slope, so their intercepts shift by c and
     * their zero-crossings move accordingly. The accel crossover speed is
     * unchanged.
     *
     * @throws IllegalArgumentException if the load leaves no authority in some
     *                                  regime, or pulls free speed below the cap
     */
    public DirectionLimits withConstantAccel(double c) {
        double s = stallAccel + c;
        double sb = plugDecel - c;
        try {
            return new DirectionLimits(
                    maxVelocity,
                    currentAccel + c,
                    s,
                    freeSpeed * s / stallAccel,
                    currentDecel - c,
                    sb,
                    plugSpeed * sb / plugDecel);
        } catch (IllegalArgumentException e) {
            throw new IllegalArgumentException("constant acceleration " + c + " is infeasible: " + e.getMessage(), e);
        }
    }

    /** Maximum acceleration in the direction of travel at the given speed (speed >= 0). */
    public double maxAccel(double speed) {
        return Math.min(currentAccel, stallAccel * (1 - speed / freeSpeed));
    }

    /** Maximum braking deceleration (magnitude) at the given speed (speed >= 0). */
    public double maxDecel(double speed) {
        return Math.min(currentDecel, plugDecel * (1 + speed / plugSpeed));
    }

    /** v*_A: below this speed the current limit binds; above it, back-EMF. */
    public double accelCrossover() {
        return Math.max(0, freeSpeed * (1 - currentAccel / stallAccel));
    }

    /** v*_B: below this speed braking is voltage-limited; above it, current-limited. */
    public double brakeCrossover() {
        return Math.max(0, plugSpeed * (currentDecel / plugDecel - 1));
    }

    private static void positive(String name, double x) {
        if (!(x > 0) || !Double.isFinite(x))
            throw new IllegalArgumentException(name + " must be positive and finite: " + x);
    }
}
