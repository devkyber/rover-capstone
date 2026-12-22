# Constant-velocity Kalman estimate at the enclosing snapshot stamp, in its frame.
float32 x
float32 y
float32 vx
float32 vy
float32 radius_m      # Observed cluster radius, in metres
float32 valid_for_s   # Remaining observation lifetime at the snapshot stamp
bool confirmed        # Recent matched camera classification
