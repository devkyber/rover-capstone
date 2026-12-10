# One assessor's judgement of a region. Assessors are pluggable nodes; the
# decision layer combines them. Baseline assessor: geometry (slope, step).
std_msgs/Header header
string id                          # unique, referenced by decisions
string assessor                   # node that produced it, e.g. "geometry_v1"
geometry_msgs/Pose center          # in header.frame_id
float32 radius                     # m
float32 traversability             # 0 = impassable, 1 = easy
float32 confidence                 # 0..1
float32 flip_risk                  # 0..1, chance of ending on a side or face
string reason                      # short human-readable cause
string[] observation_ids           # inputs it used, for replay
