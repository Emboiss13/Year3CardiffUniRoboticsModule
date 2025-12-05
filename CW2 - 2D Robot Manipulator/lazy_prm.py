"""
Created on August 26, 2025

@author: Juan D. Hernandez Vega (HernandezVegaJ@cardiff.ac.uk)
@author: Steven Silva (SilvaS1@cardiff.ac.uk)

Edited: Giuliana Emberson (December 2025)

Purpose: PRM algorithm implementation used for path planning
"""

import heapq
import math
import time
from functools import wraps
import random
import rclpy
from simple_arm_demo.collision_checker import CollisionChecker
from simple_arm_demo.node import Node


def timeit(func):
    """timeit

    This method is used to obtain the time used by a specific method. Has to be used
    as a method decorator. Typically used in this example to obtain the time taken
    by the solve method of the algorithm implementation"""

    @wraps(func)
    def timeit_wrapper(*args, **kwargs):
        start_time = time.perf_counter()
        result = func(*args, **kwargs)
        end_time = time.perf_counter()
        total_time = end_time - start_time
        rclpy.logging.get_logger("PRM motion planner").info(
            f"Function {func.__name__}{args} {kwargs} Took {total_time:.4f} seconds"
        )
        return result

    return timeit_wrapper


class LazyPRM:
    """LazyPRM class

    LazyPRM algorithm implementation as a planner to solve start-to-goal queries"""

    def __init__(self):

        # initial states of the robot
        self.start: Node = None
        self.goal: Node = None

        # algorithm variables
        self.step_size = 0.001
        self.neighbor_distance = 0.5

        # collision checker and other variables
        self.collision_checker: CollisionChecker = None

        self.tolerance = 0.000001  # tolerance considered for solution path found
        self.solution_node = None  # node considered that has reached the goal
        self.solution_path = None  # list of nodes considered as the solution path

        # variables to store graph information
        self.graph = {}
        self.connections = set()

        # astar attributes
        self.open_list = []
        self._g = {}
        self.nodes = {}

    # =============================
    # ! SETTERS
    # =============================
    def set_start(self, start):
        """Set start

        Set start position of the robot

        Args:
            start (node.Node): start node for the planning problem.
        """
        self.start = start

    def set_goal(self, goal):
        """Set goal

        Set goal position of the robot

        Args:
            goal (node.Node): goal node for the planning problem.
        """
        self.goal = goal

    def set_collision_checker(self, collision_checker):
        """Set collision checker

        Set collision checker to detect collision free nodes

        Args:
            collision_checker (collision_checker.CollisionChecker): the object used to perform
            collision checking by the algorithm
        """
        self.collision_checker = collision_checker

    def set_step_size(self, step_size):
        """Set step size

        Set the step size to determine if connection between two
        nodes is possible with collision checking

        Args:
            step_size (float): step size in meters to check connection between to nodes.
        """
        self.step_size = step_size

    def set_neighbor_distance(self, neighbor_distance):
        """Set neighbor distance

        Set the maximum distance to consider a neighbor from a specific node

        Args:
            neighbor_distance (float): neighbor distance, usually in meters
        """
        self.neighbor_distance = neighbor_distance

    # =============================
    # ! GETTERS
    # =============================
    def get_solution_path(self):
        """Get solution path

        Obtain stored solution path

        Returns:
            list(node.Nodes): list of nodes as part of the solution path"""
        return self.solution_path

    def get_path_length(self):
        """Get path length

        Obtain the length of the solution path (in this case considering
        angles)

        Returns:
            float: length calculated from the solution path
        """
        distance = 0

        for i in range(0, len(self.solution_path) - 2):
            distance += math.sqrt(
                math.pow(
                    self.solution_path[i].theta1 - self.solution_path[i + 1].theta1, 2
                )
                + math.pow(
                    self.solution_path[i].theta2 - self.solution_path[i + 1].theta2, 2
                )
            )

        return distance

    def get_graph(self):
        """Get graph

        Returns a dictionary with a set representing the connections of the graph
        Returns:
            set(): set of tuples that represents the connections in a roadmap
        """
        return self.connections

    # ================================

    def interpolate_solution(self, step):
        """Interpolate solution

        Solution is interpolated to generate nodes in between the connection of
        the solution path for the animation

        Args:
            step (float): step for which to interpolate the path
        """
        interpolated_path = []  # list in which interpolated nodes will be stored

        interpolated_path.append(self.solution_path[0])  # append start node

        # iterate over the solution path and generate nodes in between the nodes connections
        for i in range(len(self.solution_path) - 1):
            interpolated_path.append(self.solution_path[i])
            distance = self.solution_path[i].calculate_distance(
                self.solution_path[i + 1]
            )
            _u = int(distance / step)

            theta = math.atan2(
                self.solution_path[i + 1].theta2 - self.solution_path[i].theta2,
                self.solution_path[i + 1].theta1 - self.solution_path[i].theta1,
            )

            for j in range(1, _u):
                interpolated_path.append(
                    Node(
                        self.solution_path[i].theta1 + step * j * math.cos(theta),
                        self.solution_path[i].theta2 + step * j * math.sin(theta),
                    )
                )

        self.solution_path = interpolated_path

    # =============================
    # ! ALGORITHM METHODS
    # =============================

    def sample(self):
        """Sample

        Samples a random node withing the configuration space defined.
        In this case between the boundaries of the map considered
        for the navigation.

        Returns:
            node.Node: returns a node with random X and Y values which is the current
            configuration space considered for the demos. An R2 configuration space.
        """
        _i = int(random.uniform(0, self.collision_checker.map_width - 1))
        _j = int(random.uniform(0, self.collision_checker.map_height - 1))
        _x, _y = self.collision_checker.indices_to_coordinates(_i, _j)
        node = Node(_x, _y)
        return node

    @timeit
    def generate_samples(self, samples_number):
        """Generate samples

        Args:
            samples_number (int): number of samples to generate, should be higher than zero
        """
        for i in range(samples_number):
            nrand = self.sample()

            if (nrand.theta1, nrand.theta2) not in self.graph:
                self.graph[(nrand.theta1, nrand.theta2)] = nrand

    @timeit
    def generate_connections(self):
        """Generate connections

        Generate connections between the nodes defined for the graph
        """
        for n1_coord in self.graph:
            _n1 = self.graph[n1_coord]
            for n2_coord in self.graph:
                if (
                    n1_coord != n2_coord
                    and n2_coord not in self.graph[n1_coord].connections
                ):
                    if _n1.calculate_distance(
                        self.graph[n2_coord]
                    ) <= self.neighbor_distance:
                        self.graph[n1_coord].connections[n2_coord] = self.graph[
                            n2_coord
                        ]
                        self.graph[n2_coord].connections[n1_coord] = self.graph[
                            n1_coord
                        ]
                        if (n1_coord, n2_coord) not in self.connections and (
                            n2_coord,
                            n1_coord,
                        ) not in self.connections:
                            self.connections.add((n1_coord, n2_coord))

    @timeit
    def solve(self) -> list:
        """Solve

        Function to find path from start to goal using a roadmap, in this case
        A* is used
        """

        # ! CHECK IF ALL THE REQUIRED ATTRIBUTES HAVE BEEN SET
        if not self.collision_checker:
            rclpy.logging.get_logger("PRM motion planner").warn(
                "Collision checker has not been set on the planner"
            )
            return False
        if not self.start:
            rclpy.logging.get_logger("PRM motion planner").warn(
                "Start position has not been set on the planner"
            )
            return False
        if not self.goal:
            rclpy.logging.get_logger("PRM motion planner").warn(
                "Goal position has not been set on the planner"
            )
            return False

        # variables to be used to search the graph
        self.open_list = []
        self._g = {}
        self.nodes = {}

        # finding nearest node from start
        start_coord = None
        init_dis = float("inf")

        # ! finding nearest node from the start
        # iterating over the graph and checking for the nearest node
        # from the start that can be collision free
        for node in self.graph:
            cur_dis = self.graph[node].calculate_distance(self.start)
            if cur_dis < init_dis:
                if self.collision_checker.is_connection_free(
                    self.graph[node], self.start, self.step_size
                ):
                    start_coord = node
                    init_dis = cur_dis

        # if not starting node is found in the roadmap, then the
        # query can't be solved with the amount of connections
        if start_coord is None:
            rclpy.logging.get_logger("PRM motion planner").warn(
                "Could not connect the start to a roadmap."
            )
            return False

        # ! finding nearest node from goal
        goal_coord = None
        init_dis = float("inf")

        for node in self.graph:
            cur_dis = self.graph[node].calculate_distance(self.goal)
            if cur_dis < init_dis:
                if self.collision_checker.is_connection_free(
                    self.graph[node], self.goal, self.step_size
                ):
                    goal_coord = node
                    init_dis = cur_dis
        # if not goal node is found in the roadmap, then the
        # query can't be solved with the amount of connections
        if goal_coord is None:
            rclpy.logging.get_logger("PRM motion planner").warn(
                "Could not connect the goal to a roadmap."
            )
            return False

        # ! once start and goal node from roadmap have been identified
        # ! the query can start to be solved

        start_node = self.graph[start_coord]  # get start from graph
        goal_node = self.graph[goal_coord]  # get goal from graph

        # set costs in self._g similar to how A* works
        self._g[(start_node.theta1, start_node.theta2)] = 0
        self._g[(goal_node.theta1, goal_node.theta2)] = math.inf

        # initialize the que with the previous start node
        heapq.heappush(self.open_list, (0.0, (start_node.theta1, start_node.theta2)))
        self.nodes[(start_node.theta1, start_node.theta2)] = start_node

        # iterate over the open list to find a path towards the goal node
        while len(self.open_list) > 0:
            temp_node = heapq.heappop(self.open_list)[1]
            current_node = self.nodes[temp_node]
            connections = list(
                self.graph[(current_node.theta1, current_node.theta2)].connections.items()
            )
            counter = 0

            # check connections from the current graph using lazy validation
            while counter < len(connections):
                
                node_coord, node_obj = connections[counter]

                # validating edge before using it
                if not self.collision_checker.is_connection_free(
                    current_node, node_obj, self.step_size
                ):
                    self.graph[(current_node.theta1, current_node.theta2)].connections.pop(
                        node_coord, None
                    )
                    if node_coord in self.graph:
                        self.graph[node_coord].connections.pop(
                            (current_node.theta1, current_node.theta2), None
                        )
                    self.connections.discard(
                        ((current_node.theta1, current_node.theta2), node_coord)
                    )

                    print(f"Removing node {node_coord}")
                    
                    self.connections.discard(
                        (node_coord, (current_node.theta1, current_node.theta2))
                    )
                    counter += 1
                    continue

                # if distance to the goal node is very low then the query is solved
                if node_obj.calculate_distance(goal_node) < self.tolerance:
                    node_obj.parent = current_node
                    self.solution_path = node_obj.backtrack_path()

                    # if the solution path is higher than zero distance
                    # means the query has been actually solved
                    if len(self.solution_path) > 0:
                        self.solution_path = (
                            [self.start] + self.solution_path + [self.goal]
                        )
                        return True
                    return False

                # if no path has been found yet
                # the new cost is found from the current node to the start
                # towards one of its connections
                new_cost = current_node._g + node_obj.calculate_distance(
                    current_node
                )

                # if the new node is not yet in the search
                # it is added with an infinite cost
                if (node_obj.theta1, node_obj.theta2) not in self._g:
                    self._g[(node_obj.theta1, node_obj.theta2)] = math.inf

                # if a new cost is less than the previous one then change parents
                if new_cost < self._g[(node_obj.theta1, node_obj.theta2)]:
                    self._g[(node_obj.theta1, node_obj.theta2)] = new_cost
                    node_obj._g = new_cost
                    node_obj.h = node_obj.calculate_distance(self.goal)
                    node_obj.f = node_obj._g + node_obj.h
                    node_obj.parent = current_node

                    # update the priority queue
                    heapq.heappush(
                        self.open_list,
                        (
                            node_obj.f,
                            (node_obj.theta1, node_obj.theta2),
                        ),
                    )
                    self.nodes[(node_obj.theta1, node_obj.theta2)] = (
                        node_obj
                    )
                
                counter += 1
        # if no solution is found, then False is returned
        return False
