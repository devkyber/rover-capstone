# Explicit operator correction. Stamp at the click, never at latched delivery.
std_msgs/Header header
bool inverted
bool face_confirmed
int64 face_stamp_ns
string face_clock_epoch
# Same steady clock and boot epoch as FlipState; stamped by Station at click.
# Header is report metadata only. Missing source evidence is never restamped.
