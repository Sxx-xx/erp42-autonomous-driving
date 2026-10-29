# Leader (preceding vehicle) state relative to the stop line, produced by leader_tracker.py at ~10 Hz.
# header.stamp is the time the kinematic sample refers to (LiDAR stamp at the centre of the central
# difference, i.e. about 0.2 s behind the newest LiDAR frame), not the publish time.
std_msgs/Header header
bool    valid        # a leader is tracked and its last observation is <= max_gap_s old
bool    observed     # true: measured in this frame, false: coasting through a detection gap
int32   leader_id    # track id (changes when the track is lost for > max_gap_s or a cut-in is accepted)
float32 d            # leader front bumper -> stop line, along the approach direction [m]; < 0 = crossed
float32 v            # leader speed [m/s], moving average (v_ma_window_s)
float32 v_raw        # leader speed from the raw central difference [m/s]
float32 a            # leader longitudinal acceleration [m/s^2], moving average (a_ma_window_s)
float32 a_raw        # raw central difference of v_raw [m/s^2]
float32 g            # ego front bumper -> leader cluster centroid (rear face) [m]
float32 lat          # lateral offset of the leader centroid, + = left [m]
float32 d_ego        # ego front bumper -> stop line [m]
float32 v_ego        # ego speed [m/s]
float32 age          # seconds since the last observation of this leader
uint32  n_objects    # objects in the /object_info frame
