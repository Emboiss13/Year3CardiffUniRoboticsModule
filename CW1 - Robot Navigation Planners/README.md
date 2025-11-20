# CM3118 – Motion Planning Coursework 

This ZIP archive contains my modified files for the two parts of the coursework:

- `navigator_astar.py`            (Part 1 – Online A* in Python)
- `navigator_rtt_star.py`.        (Part 2 – Online RRT* in Python)
- `planning_framework_main.cpp`   (Part 2 – Online RRT* in C++)
- `slam_examples`                 (unmodified, not provided)

No additional world files were created. The default house-like environment supplied in the module was used for all tests.


--------------------------------------------------------

## Video evidence

Videos were recorded for each part of the assignment, including 2 videos for part 1 & 5 videos for part 2. 
They all show the robot successfully navigating toward different goals using RViz's “2D Nav Goal” tool.

### Part 1 (A*)

- [video 1](https://www.youtube.com/watch?v=hz_j-uY8J1o)
- [video 2](https://www.youtube.com/watch?v=NXFQlMdayYY)

### Part 2 (RRT*)

Python implementation:
 - [video 1](https://youtu.be/3w2ilaAFa74)
 - [video 2](https://youtu.be/8NLKlSp5oSM)

C++ implementation:

 - [video 1](https://www.youtube.com/watch?v=a4ihQWvotzI)
 - [video 2](https://www.youtube.com/watch?v=HxgBIpoMIGA)
 - [video 3](https://www.youtube.com/watch?v=ziDcwv4ykxk)



--------------------------------------------------------

## How to Run the Code

Each part must be ran in two terminals. Ensure your workspace has been built with `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo` and sourced with:

 `source install/setup.bash` or `exec bash`


--------------------------------------------------------


## PART 1 — Online A* Motion Planning (Python)


### Terminal 1 – Start simulation + online OctoMap:

`ros2 launch slam_examples turtlebot_octomap_online_demo.launch.py rviz_ver:=nav octomap_res:=0.1`

This starts:
• TurtleBot3 Burger simulation
• SLAM / online OctoMap mapping
• RViz with navigation configuration

***Parameters:*** 

```
navigator_node:
  ros__parameters:
    robot_radius: 0.25 # radius considered of the robot to check collisions with environment.
    goal_tolerance: 0.1 # error tolerated by the finish point of the path to the goal
    use_path_smoother: False # if it is desired to make the path smooth
    max_planning_bounds: [20, 20] # bounds in which the algorithm will try to find a solution, values in meters
    map_topic: /projected_map # topic to which the node subscribed to obtain the map
```

### Terminal 2 – Launch online A* navigator:

`ros2 launch grid_planners_demo goto_astar_demo.launch.py`

This launches:
 - `path_follower.py`
 - `navigator_astar.py` (modified)
    - Performs online A* planning
    - Replans when the path becomes invalid
    - Uses `stop_motion_pub` when needed

***Sending Goals:***
 - Use RViz’s “2D Nav Goal” tool to select goals.
 - These were also used when recording the assessment videos.



--------------------------------------------------------


## PART 2 — Online RRT* Motion Planning (Python & C++)

### Terminal 1 – Start simulation + online OctoMap:
`ros2 launch slam_examples turtlebot_octomap_online_demo.launch.py rviz_ver:=nav octomap_res:=0.1`

As in Part 1, this launches mapping and RViz.

***Choice of Implementations:***
You may run either the Python RRT* implementation or the C++ OMPL implementation. Both were implemented and tested.


---

### Python RRT* Navigator:

`ros2 launch sampling_planners_demo goto_rrt_star_demo.launch.py`

***Parameters:*** 
```
navigator_node:
  ros__parameters:
    step_size: 0.05 # distance step to check connection between nodes
    expansion_size: 0.5 # max distance of tree expansion
    bias: 0.5 # bias to expand towards goal
    solve_time: 5.0 # available time to find solution
    robot_radius: 0.15 # robot’s radius for collision checking with the environment
    use_path_smoother: True # if it is desired to make the path smooth
    goal_tolerance: 0.1 # error tolerated by the end point of the path to the goal
    max_planning_bounds: [20, 20] # X Y bounds in which the algorithm will try to find a solution, values in meters
    map_topic: /projected_map # topic from which the map is obtained
```

---

### C++ OMPL RRT* Planning Framework:

`ros2 launch sampling_planners_demo goto_ompl_demo.launch.py`

***Parameters:*** 
```
ompl_planning_demo_node:
  ros__parameters:
    # Path planning parameters
    world_frame: map # frame taken as reference
    planner_name: RRT # RRT, PRM, RRTstar, PRMstar
    planning_bounds_x: [-8.0, 8.0] # [x_min, x_max] bounds in which the algorithm will try to find a solution, values in meters
    planning_bounds_y: [-6.0, 6.0] # [y_min, y_max] bounds in which the algorithm will try to find a solution, values in meters
    start_state: [0.0, 0.0, 0.0] # [X, Y, Yaw] an start state given in case a predefined planning problem wants to be solved
    goal_state: [5.0, -1.0, 0.0] # [X, Y, Yaw] a goal state given in case a predefined planning problem wants to be solved
    timer_period: 1.0 # TIMER PERIOD HAS TO BE HIGHER THAN SOLVING TIME
    solving_time: 0.8 # time in seconds given to the planner to solve the problem

    goal_tolerance: 0.1 # tolerance to consider the goal as reached
    visualize_tree: True # defines whether the tree grown by the planner should be published

    # Collision checking
    octomap_service: /octomap_full # service to obtain octomap
    global_map_topic: /map # topic that is used to obtain the map
    robot_base_radius: 0.15 # robot radius considered for the collision checking

    odometry_topic: /odom # topic to obtain the robot's odometry
    query_goal_topic: /goal_pose # topic to obtain the goal query
    solution_path_topic: /path # topic to obtain the solution path
```

***Sending Goals:***
As with Part 1, goals were sent using RViz’s “2D Nav Goal” tool.
Two goals were tested during the video demonstration.

