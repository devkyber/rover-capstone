# Something seen about the world, from any source (Rover sensors, a Scout
# image, an operator mark). Layer 3 (world model) consumes these.
std_msgs/Header header             # frame_id + stamp of the observation
string id                          # unique, referenced by assessments/decisions
string source                      # e.g. "d455", "lidar", "scout/03", "operator"
string kind                        # e.g. "obstacle", "image", "terrain_patch"
geometry_msgs/PoseWithCovariance pose   # where it applies, in header.frame_id
float32 radius                     # m, area it covers (0 = point)
string data_uri                    # raw data reference (bag topic, file path)
string attributes_json             # source-specific fields, JSON object
