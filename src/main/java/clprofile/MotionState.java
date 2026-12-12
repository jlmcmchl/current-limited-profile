package clprofile;

/** Position and velocity. */
public record MotionState(double position, double velocity) {
    public MotionState {
        if (!Double.isFinite(position) || !Double.isFinite(velocity))
            throw new IllegalArgumentException("state must be finite: " + position + ", " + velocity);
    }
}
