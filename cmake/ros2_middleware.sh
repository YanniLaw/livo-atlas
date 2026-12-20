# Keep ROS CLI tools, bag playback and the node on the same middleware.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
