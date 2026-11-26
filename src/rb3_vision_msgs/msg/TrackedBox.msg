# One box on the conveyor, followed from frame to frame while it is visible.
uint32 track_id                       # stays the same while the box is followed; never reused while the node runs
vision_msgs/Detection3D detection     # current measurement: bbox centre / yaw / size, class in results[0], id = track_id
geometry_msgs/Vector3 velocity        # m/s in the header frame, fitted over a short time window; zero if not valid
bool velocity_valid                   # false until the box has been followed long enough
float64 age                           # s since this track began (camera time stamps)
bool in_pick_zone                     # the whole box lies inside the pick zone
