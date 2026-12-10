# A mission-layer decision with its inputs, logged for offline replay.
std_msgs/Header header
string decider                     # behaviour tree node or policy name
string action                      # e.g. "go", "detour", "stop", "recover", "ask_operator"
geometry_msgs/PoseStamped goal     # target, when the action has one
string reason
string[] input_ids                 # Observation / TerrainAssessment ids used
string inputs_json                 # snapshot of the values that drove it
