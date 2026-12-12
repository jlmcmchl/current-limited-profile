package clprofile;

/** A point on a profile: position, velocity, and the acceleration being applied there. */
public record Sample(double position, double velocity, double acceleration) {
    public MotionState state() {
        return new MotionState(position, velocity);
    }
}
