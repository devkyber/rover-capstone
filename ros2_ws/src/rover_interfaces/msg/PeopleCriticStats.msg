std_msgs/Header header
uint32 tracks             # Tracks scored after freshness checks and ranking
uint32 trajectories       # MPPI batch size
uint32 prediction_steps   # Number of time-indexed comparisons per track and trajectory
float32 elapsed_us        # CPU-side evaluation time before publication, in microseconds
float32 mean_cost         # Mean additive cost across the batch
float32 max_cost          # Largest additive cost in the batch
