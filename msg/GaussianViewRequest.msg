# Request IDs increase for a single camera stream during a node session.
uint64 request_id
# Logical map parent, either odom or map.
string parent_frame
uint32 width
uint32 height
# Row-major pinhole intrinsics with OpenCV pixel centers.
float64[9] k
geometry_msgs/Pose parent_from_camera
