# One wheel module (drive + steering servo), chassis_link convention.
string name               # FL, FR, RL, RR
float64 steer             # rad, Present Position of the steering servo
float64 steer_rate        # rad/s, Present Velocity of the steering servo
float64 wheel_rate        # rad/s, Present Velocity of the drive servo
float32 drive_current     # A, Present Current of the drive servo
float32 steer_current     # A
uint8 hardware_error      # Hardware Error Status bits (0 = ok)
