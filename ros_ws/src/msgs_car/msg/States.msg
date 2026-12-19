# Highway coordinates. Index 0 is the ego vehicle, followed by the five
# ranked traffic vehicles. Positions are in metres and velocities in m/s.
float64[] x
float64[] y
float64[] vx
float64[] vy

# The planner reads the ego heading from psi[0] (rad). The remaining
# entries repeat that heading for compatibility with earlier recordings.
float64[] psi
# Ego yaw rate (rad/s).
float64 psidot
