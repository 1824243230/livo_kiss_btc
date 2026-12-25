# Independent processing evidence. header.stamp is the last consumed LiDAR
# packet end or completed tracking-quality time, never the newest queued input.
std_msgs/Header header
uint64 epoch
uint8 state
string state_name
bool valid
uint64 attempt_id
