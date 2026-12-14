# The whole fleet's plan, published once per (re)plan by the planner node.
std_msgs/Header header
string site_name
string algorithm            # "cbs" or "prioritized"
bool solved
int32 sum_of_costs          # total time steps of all robots
float64 planning_time_ms
uint32 width                # site size in cells
uint32 height
float64 resolution          # metres per cell, to place cells in the map frame
RobotPlan[] robots
