#!/usr/bin/env python3

"""
Created on August 26, 2025

@author: Juan D. Hernandez Vega (HernandezVegaJ@cardiff.ac.uk)
@author: Steven Silva (SilvaS1@cardiff.ac.uk)

Modified by Giuliana Emberson November 12, 2025

Purpose: Implementation of navigator class that uses the RRT* algorithm to solve
a path planning problem
"""

import time
import rclpy
import rclpy.node
from collision_checker import CollisionChecker
from node import Node
from planners.rrt_star import RRTstar
from geometry_msgs.msg import PoseStamped, Point
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker
from tf2_msgs.msg import TFMessage
from tf2_ros import TransformListener, Buffer, TransformException
import math
from tf_transformations import euler_from_quaternion
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup


class Navigator(rclpy.node.Node):
    """Navigator class

    Manages the incoming start-to-goal query, solves it by requesting a map and sends the path
    to the controller to follow
    """

    def __init__(self):
        """Navigator constructor"""

        super().__init__("navigator_node")

        # ===============================================================================
        # ! Initial values
        # ===============================================================================

        # ! Planner parameters and topic names
        self.step_size = (
            self.declare_parameter("step_size", 0.05)
            .get_parameter_value()
            .double_value
        )

        self.expansion_size = (
            self.declare_parameter("expansion_size", 0.5)
            .get_parameter_value()
            .double_value
        )

        self.solve_time = (
            self.declare_parameter("solve_time", 5.0).get_parameter_value().double_value
        )

        self.bias = (
            self.declare_parameter("bias", 0.5).get_parameter_value().double_value
        )

        self.goal_tolerance = (
            self.declare_parameter("goal_tolerance", 0.1)
            .get_parameter_value()
            .double_value
        )  # tolerance of the solution path to the goal

        # ? flag to decide use of path smoother
        self.use_path_smoother = (
            self.declare_parameter("use_path_smoother", False)
            .get_parameter_value()
            .bool_value
        )

        self.declare_parameter("max_planning_bounds", [20, 20])
        self.max_planning_bounds = self.get_parameter("max_planning_bounds").value

        self.map_topic_ = (
            self.declare_parameter("map_topic", "/map")
            .get_parameter_value()
            .string_value
        )

        # ===============================================================
        # ! State variables and flags
        # ===============================================================

        #! Start and goal nodes for the query
        self.start = None
        self.goal = None

        # ! Flags to check the status of the goal
        self.goal_available = False
        self.is_goal_cancelled = False
        self.is_goal_reached = False

        # stores map information
        self.map = None
        self.is_map_loaded = False

        #! Flags to check the status of the robot
        # object to perform collision checking
        self.failure_counter = 0
        self.collision_checker = None
        self.is_robot_moving = False
        self.planner = None
        self.solution_path = None
        self.solved = False
        self.last_collision_warn_time = 0.0
        
        # ========================================

        #! Information about the robot
        self.robot_position = None
        self.robot_orientation = None
        self.robot_radius = (
            self.declare_parameter("robot_radius", 0.15)
            .get_parameter_value()
            .double_value
        )

        # ! transform objects to listen to tfs
        self.tf_buffer = Buffer()
        self.transform_listener = TransformListener(self.tf_buffer, self)

        time.sleep(1)

        # =======================================
        #! CALLBACK GROUPS
        # =======================================
        # One group for the long-running goal callback (planning loop)
        # Another group for all other callbacks (TF, map, controller topics)
        self.goal_callback_group = MutuallyExclusiveCallbackGroup()
        self.general_callback_group = ReentrantCallbackGroup()

        # =======================================
        #! SUBSCRIBERS
        # =======================================
        # An Odometry message to get the current pose of the robot
        self.start_sub = self.create_subscription(
            TFMessage,
            "/tf", 
            self.robot_pose_callback, 
            10,
            callback_group=self.general_callback_group
        )

        # A PoseStamped message to get the goal pose
        self.goal_sub = self.create_subscription(
            PoseStamped, 
            "/goal_pose", 
            self.goal_query_callback, 
            10,
            callback_group=self.goal_callback_group
        )  

        # ? subscribers to communicate with the controller
        # A Bool message to know when the robot is moving
        self.robot_moving_sub = self.create_subscription(
            Bool, 
            "/robot_is_moving", 
            self.robot_moving_callback, 
            10,
            callback_group=self.general_callback_group
        )

        # A Bool message to get when the robot has reached the goal
        self.goal_reached_sub = self.create_subscription(
            Bool, 
            "/goal_reached", 
            self.goal_reached_callback, 
            10,
            callback_group=self.general_callback_group
        )

        # An OccupancyGrid message to get the current map of the environment
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            self.map_topic_, 
            self.map_callback, 
            10,
            callback_group=self.general_callback_group
        )

        # =======================================
        #! PUBLISHERS
        # =======================================

        # ? publishers to communicate with the controller
        # published the path for the controller
        self.path_pub = self.create_publisher(Path, "/path", 10)
        # publishes a Bool message to tell the controller if the motion should be stopped
        self.stop_motion_pub = self.create_publisher(Bool, "/stop_motion", 10)
        # publishes the goal for the controller
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_controller", 10)
        # publishes the tree to be visualized in RViz
        self.tree_pub = self.create_publisher(Marker, "/rrt", 10)


        # =======================================
        #! Initialisation complete
        # =======================================
        self.get_logger().info("RRT&* Navigator initialised")

    # =======================================
    #! CALLBACKS
    # =======================================
    def goal_reached_callback(self, goal_reached: Bool):
        """Goal reached callback

        Listens from the controller whether the robot has reached the goal

        Args:
            goal_reached (std_msgs.msg.Bool): will contain True if the robot reached the goal,
            otherwise False
        """
        self.is_goal_reached = goal_reached.data

    def robot_moving_callback(self, robot_moving: Bool):
        """Robot moving callback

        Listens from the controller wether the robot is moving or not

        Args:
            robot_moving (std_msgs.msg.Bool):  will contain True if the robot is being moved by
            the controller, otherwise False
        """
        self.is_robot_moving = robot_moving.data

    def robot_pose_callback(self, tf_msg: TFMessage):
        """Robot pose callback

        Listen to robot current position"""

        try:
            transform = self.tf_buffer.lookup_transform(
                "map", "base_link", rclpy.time.Time()
            )
            position = transform.transform.translation
            quaternion = transform.transform.rotation
        except TransformException as e:
            return

        # save position and orientation
        self.robot_position = [
            position.x,
            position.y,
            position.z,
        ]
        self.robot_orientation = [
            quaternion.x,
            quaternion.y,
            quaternion.z,
            quaternion.w,
        ]

    def goal_query_callback(self, pose_msg: PoseStamped) -> bool:
        """Goal query callback

        Obtain goal query and ask for the planning callback.
        This function is called ONCE per goal message, and internally
        loops while planning and monitoring the path.

        Args:
            pose_msg (geometry_msgs.msg.PoseStamped): message with the information of the
            requested planning query

        Returns:
            (bool): return True if a solution path has been found and sent to controller,
            otherwise False
        """

        # tell controller to stop the robot
        if self.is_robot_moving:
            self.cancel_goal()

        # set some flags and variables
        self.goal = pose_msg.pose
        self.is_goal_cancelled = False
        self.is_goal_reached = False
        self.goal_available = True 

        # reset previous solution so we replan for this new goal
        self.solution_path = None
        self.solved = False

        self.get_logger().info("Received new goal")
        self.goal_pub.publish(pose_msg)  # communicate the goal to controller

        # =====================================================
        # ! Planning loop
        # =====================================================
        planning_rate_hz = 10.0
        period = 1.0 / planning_rate_hz

        while (
            rclpy.ok()
            and self.goal_available
            and not self.is_goal_reached
            and not self.is_goal_cancelled
        ):
            # perform one planning "cycle"
            self.planning_callback()

            time.sleep(period)

        # At this point, goal has been reached, cancelled, or node is shutting down
        # self.solved indicates whether a valid path was found at some point
        return self.solved

    def map_callback(self, map_msg: OccupancyGrid):
        """Obtain map used for the planning callback

        Args:
            map_msg (nav_msgs.msg.OccupancyGrid): message with the information
            of the used map for planning
        """
        self.map = map_msg
        self.is_map_loaded = True

    def planning_callback(self):
        """Planning callback

        Main planning function where the whole process is carried,
        definition of the start and goal, map and solving of the query"""

        if not self.goal_available:
            return
        if not self.is_map_loaded or self.robot_position is None:
            return

        #! 1. Define start and goal states as nodes
        start = Node.from_tf(self.robot_position, self.robot_orientation)
        goal = Node.from_pose(self.goal)

        #! 2. Check that map is already obtained, otherwise, stop the process
        if not self.is_map_loaded:
            return False

        #! 3. Define Collision Checker
        self.collision_checker = CollisionChecker(
            self.map, self.robot_radius, self.max_planning_bounds
        )

        #! 4. Check if Start and Goal states are valid

        if (
            not start
            or not goal
            or not self.collision_checker
            or not self.collision_checker.is_node_free(goal)
            or not self.collision_checker.is_node_free(start)
        ):
            self.get_logger().warning(
                "Goal can't be reached, either start or goal are in collision"
            )

            # Clearing path from RViz for visualization purposes
            self.path_pub.publish(self.nodes_to_path_msg([]))
            self.solution_path = None
            self.solved = False
            return False

        # =====================================================
        # No path yet --> Solve initial query
        # =====================================================
        if not self.solution_path:
        
            # ! 5. Define planner
            self.planner = RRTstar()
            self.planner.set_start(start)  # set start state
            self.planner.set_goal(goal)  # set goal state
            
            # set collision node checker
            self.planner.set_collision_checker(self.collision_checker)
            self.planner.set_goal_tolerance(self.goal_tolerance)  # tolerance to find the goal
            self.planner.set_expansion_size(self.expansion_size)
            self.planner.set_step_size(self.step_size)
            self.planner.set_bias(self.bias)

            #! 6. Solve the path planning query
            self.get_logger().info("Searching solution path...")
            solved = self.planner.solve(self.solve_time)

            if solved:  # if the query is solved
                path_length = self.planner.get_path_length()  # show path length
                self.get_logger().info(f"Path length: {path_length} meters")

                solution_path = self.planner.get_solution_path()  # obtain solution path
                self.get_logger().info("Solution path found")
                if self.use_path_smoother:  # smooth the path if option enabled
                    solution_path = self.smooth_path(solution_path)
                # turn the solution path into a ROS2 message
                path_msg = self.nodes_to_path_msg(solution_path)

                # publish tree to visualize in RViz
                rrt = self.planner.get_tree()
                self.publish_tree(rrt)

                #! 7. Send path to controller
                self.path_pub.publish(path_msg)

            else:
                # =====================================================
                # RRT* failed to find a path --> stop the robot
                # =====================================================
                self.failure_counter += 1
                self.get_logger().warning(f"No path found (attempt {self.failure_counter})")

                # Stop robot motion and clear path
                self.path_pub.publish(self.nodes_to_path_msg([]))
                self.stop_motion_pub.publish(Bool(data=True))

                # After 3 consecutive failures, move robot forward slightly
                if self.failure_counter == 3:
                    self.move_forward_for_visibility()
                    self.get_logger().info("Attempting to improve visibility...")

                # After 5 failures, reset the RRT* tree (randomise)
                if self.failure_counter >= 5:
                    self.get_logger().info(" Resetting RRT* tree (randomising)...")
                    self.failure_counter = 0
                    self.planner = None  # forces fresh RRT* next cycle
            return

        # =====================================================
        # Path exists --> Check if the path is still collision-free
        # =====================================================
        occ_nodes = self.collision_checker.is_path_free(self.solution_path)

        # if occ_nodes has more than one node, it means the path is not collision free
        if len(occ_nodes) > 0:
            self.get_logger().warning("Path blocked, replanning...")
            self.stop_motion_pub.publish(Bool(data=True))
            self.path_pub.publish(self.nodes_to_path_msg([]))
            self.solution_path = None
            self.solved = False
            return
        
        # =====================================================
        # Reset if goal reached or cancelled
        # =====================================================
        if self.is_goal_reached or self.is_goal_cancelled:
            self.solution_path = None
            self.goal_available = False
            self.solved = False
            self.get_logger().info("Goal reached or cancelled, resetting planner.")
            return
    
    # =======================================
    #! Helper functions
    # =======================================
    def move_forward_for_visibility(self, step=0.25):
        """Moves the robot slightly forward (if safe) to improve map visibility."""
        if not self.robot_position or not self.robot_orientation:
            return

        _, _, yaw = euler_from_quaternion(self.robot_orientation)

        # Compute forward offset
        new_x = self.robot_position[0] + step * math.cos(yaw)
        new_y = self.robot_position[1] + step * math.sin(yaw)

        temp_node = Node(new_x, new_y)

        # Check if forward position is free
        if self.collision_checker and self.collision_checker.is_node_free(temp_node):
            self.get_logger().info(" Moved forward to improve visibility...")
            temp_goal = PoseStamped()
            temp_goal.header.frame_id = "map"
            temp_goal.pose.position.x = new_x
            temp_goal.pose.position.y = new_y
            temp_goal.pose.orientation.w = 1.0
            self.goal_pub.publish(temp_goal)
        else:
            self.get_logger().info("Cannot nudge â€” obstacle ahead.")

    def smooth_path(self, path: list, window: int = 4) -> list:
        """Smooth path

        Smoothes the path obtained by finding an average

        Args:
            path (list(node.Node)): list with nodes that form a solution path
            window (int, optional): number of nodes that will be taken each step for the
            smoothing. Defaults to 4.

        Returns:
            list(node.Node): list of nodes with smoothed path
        """

        window_queue = []
        smoothed_path = [path[0]]

        for node in path:
            if len(window_queue) == window:
                smoothed_path.append(sum(window_queue) / window)  # Mean
                window_queue.pop(0)

            window_queue.append(node)
        goal = Node.from_pose(self.goal)
        return smoothed_path + [goal]

    def nodes_to_path_msg(self, path_nodes: list) -> Path:
        """Nodes to path message

        Transforms the list of path nodes into a Path type of object

        Args:
            path_nodes (list(node.Node)): list with nodes that form a path

        Returns:
            path (nav_msgs.msg.Path): returns a ROS2 message that can be published
        """
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()

        for node in path_nodes:
            path.poses.append(node.to_pose_stamped())

        return path

    def cancel_goal(self):
        """Cancel goal

        Send a cancel to the path follower
        """
        # send message to controller to stop the motion
        self.stop_motion_pub.publish(Bool(data=True))
        self.is_goal_cancelled = True
        self.goal_available = False
        self.solution_path = None
        self.solved = False

    def publish_tree(self, tree):
        """Publish tree

        Publishes a marker message that contains the information of the tree
        to be visualized in RViz

        Args:
            tree (dict((float, float)): dictionary with the information of the tree
        """
        visual_rrt = Marker()
        visual_rrt.header.frame_id = "map"
        visual_rrt.header.stamp = self.get_clock().now().to_msg()
        visual_rrt.action = Marker.ADD
        visual_rrt.type = Marker.LINE_LIST
        visual_rrt.pose.orientation.w = 1.0
        visual_rrt.id = 0
        visual_rrt.scale.x = 0.03
        visual_rrt.color.b = 1.0
        visual_rrt.color.a = 1.0

        for branch in tree:
            node = tree[branch]

            while node.parent:
                p = Point()
                p.x = node._x
                p.y = node._y
                p.z = 0.1

                visual_rrt.points.append(p)

                p = Point()

                p.x = node.parent._x
                p.y = node.parent._y
                p.z = 0.1
                visual_rrt.points.append(p)
                # print(p)
                node = node.parent
        self.tree_pub.publish(visual_rrt)


def main(args=None):
    rclpy.init(args=args)
    navigator_node = Navigator()

    # Multi-threaded executor so that goal callback (with planning loop)
    # can run in parallel with TF/map/controller callbacks.
    executor = rclpy.executors.MultiThreadedExecutor(num_threads=4)
    executor.add_node(navigator_node)

    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        navigator_node.cancel_goal()
    finally:
        executor.shutdown()
        navigator_node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()