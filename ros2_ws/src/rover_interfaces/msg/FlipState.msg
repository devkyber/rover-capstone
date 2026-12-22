# Which face of the symmetric chassis is down. Selects frames and signs only;
# it never stops the wheels. Published by rover_estimation (/rover/flip_state).
std_msgs/Header header

uint8 UPRIGHT=0
uint8 INVERTED=1
uint8 ON_SIDE=2
uint8 TRANSITION=3
uint8 state

# Mapping in use: true -> base_link <- chassis_link is a 180 deg rotation
# about the flip axis and drive contact sign is -1. Holds the last settled
# selected face during ON_SIDE and TRANSITION (including startup alignment).
bool inverted

# Evidence for the retained face, independent of the current classification.
# face_stamp_ns is host CLOCK_MONOTONIC time at selection/confirmation,
# including alignment on a slope. Retained reports never refresh it.
# Epoch is the host boot_id; ROS /clock rewinds cannot reorder evidence.
# Zero is a valid timestamp; face_confirmed distinguishes an unknown face.
bool face_confirmed
int64 face_stamp_ns
string face_clock_epoch

# Gravity "up" z component in chassis_link (+1 upright, -1 inverted).
float32 up_z
