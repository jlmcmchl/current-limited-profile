package clprofile;

import java.util.Objects;

/**
 * Limits for both directions of travel. Each set is used while moving in its
 * direction, for both accelerating and braking.
 *
 * @param positive limits while moving toward +x
 * @param negative limits while moving toward -x
 */
public record Constraints(DirectionLimits positive, DirectionLimits negative) {

    public Constraints {
        Objects.requireNonNull(positive, "positive");
        Objects.requireNonNull(negative, "negative");
    }

    public static Constraints symmetric(DirectionLimits limits) {
        return new Constraints(limits, limits);
    }

    /**
     * Fold in a constant acceleration c along +x (e.g. -9.81 for gravity on an
     * elevator whose +x is up). It acts with sign +c on positive travel and -c on
     * negative travel.
     */
    public Constraints withConstantAccel(double c) {
        return new Constraints(positive.withConstantAccel(c), negative.withConstantAccel(-c));
    }

    /** Limits for travel in the direction of sign(direction); +1 or -1. */
    DirectionLimits forDirection(double direction) {
        return direction >= 0 ? positive : negative;
    }

    /** The same constraints with +x and -x swapped. */
    Constraints mirrored() {
        return new Constraints(negative, positive);
    }
}
