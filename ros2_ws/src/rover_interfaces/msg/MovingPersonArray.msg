# A complete snapshot of verified movers. An empty array withdraws all tracks.
std_msgs/Header header
float32 horizon_s     # Prediction horizon from the control cycle
MovingPerson[] people
