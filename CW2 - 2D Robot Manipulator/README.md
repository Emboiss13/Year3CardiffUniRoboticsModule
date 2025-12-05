# Lazy PRM for 2D Manipulator

`lazy_prm.py` implements a LazyPRM motion planner for a 2-DOF robotic manipulator, extending the PRM implementation in `prm.py`. Unlike the original implementation, the LazyPRM planner creates the roadmap without collision checking in the learning phase and validates nodes and edges only when a potential path is being found in the query phase (changes in `solve()` function). This in theory should allow for a more efficient planning method to take place.

<br>

---

### Video Evidence

 - [Video 1](https://youtu.be/z5wO7kT0fDg)
 - [Video 2](https://youtu.be/TU4mVy3i_Jk)
 - [Video 3](https://youtu.be/gprhznP2Iig)


---

<br>

## How to Run the Code?

Each part must be ran in two terminals. Ensure your workspace has been built with `colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo` and sourced with:

 `source install/setup.bash` or `exec bash`

Then run the planner with:

`ros2 launch simple_arm_demo arm_prm_demo.launch.py`

<br>

## How is lazyPRM different from PRM?

- Roadmap construction is unchanged: sample nodes, connect neighbors within neighbor_distance.

- During search, each edge is assumed free until expansion time. The edge is validated with `collision_checker.is_connection_free`; if it collides, it is removed from both nodes’ adjacency lists and from the global connection set, then skipped.

- This moves collision-checking cost from build time to query time, often reducing total work because only edges relevant to the active path are checked.

<br>

## Parameters

```bash
arm_demo_node:
  ros__parameters:
    step_size: 0.05 # distance step to check connection between nodes
    neighbor_distance: 0.7 # max distance to connect a node with others
    samples_number: 800 # number of samples to generate
    collision_radius: 0.01 # radius for collision checking with the environment
```



