#!/usr/bin/env python3

import json
import os
import time
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future
from rclpy.action import ActionClient

from moveit_msgs.msg import MotionPlanRequest
from trajsim2d_ros.action import MoveitRequest, Simulation


class MoveitClient(Node):
    folder = "/home/ewalker/Code/TrajSim2D/example_environments/"
    ENVIRONMENTS = [folder + "1/world.canvas",
                    folder + "2/world.canvas",folder + "3/world.canvas",folder + "4/world.canvas",folder + "5/world.canvas",folder + "6/world.canvas",folder + "7/world.canvas",folder + "8/world.canvas",folder + "9/world.canvas"]
    PLANNERS = {
        "ompl":["RRTConnectkConfigDefault"],
        "adhesion_safe": ["AS_RRT_CONNECT","AS_APF"]#,"AS_APF_MEMPBGA"],
        
    }

    def __init__(self):
        super().__init__("moveit_client")
        self.declare_parameter("results_folder", "/home/ewalker/Downloads/moveit/results/")
        self.declare_parameter("num_planning_attempts", 1)
        self.declare_parameter("planning_time", 1200.0)
        self.declare_parameter("repeats", 10)
        self.declare_parameter("run_until_success", False)
        self.declare_parameter("benchmark_job", "")
        self.declare_parameter("goal_tolerance", 0.01)
        self.declare_parameter("group_name", "manipulator")
        
        job_json = self.get_parameter("benchmark_job").value
        job = json.loads(job_json) if job_json else {}
        if job_json:
            self.environments = job["environments"]
            self.planners = job["planners"]
        else:
            self.environments = self.ENVIRONMENTS
            self.planners = self.PLANNERS

        self.max_velocity_scaling_factor = float(job.get("max_velocity_scaling_factor", 1.0))
        self.max_acceleration_scaling_factor = float(job.get("max_acceleration_scaling_factor", 1.0))
        self.repeats = self.get_parameter("repeats").value
        self.run_until_success = self.get_parameter("run_until_success").value

        self.results_folder = self.get_parameter("results_folder").value
        self.num_planning_attempts = self.get_parameter("num_planning_attempts").value
        self.planning_time = self.get_parameter("planning_time").value
        self.goal_tolerance = self.get_parameter("goal_tolerance").value
        self.group_name = self.get_parameter("group_name").value
        self.sim_node_state = None

        self._moveit_action_client = ActionClient(
            self,
            MoveitRequest,
            "/moveit_request",  # Replace with your action name
        )
        
        self._sim_action_client = ActionClient(
            self,
            Simulation,
            "/simulation",  # Replace with your action name
        )
        
        self.valid_simulation_goals = {
            value
            for name, value in vars(Simulation.Goal).items()
            if name.isupper() and isinstance(value, int)
        }
        

    def send_simulation_goal(self, goal:int,data:str=""):
        # Wait for the action server
        self.get_logger().info("Waiting for Simulation action server...")
        
        if not self._sim_action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Action server unavailable")
            return None

        request = Simulation.Goal()
        if goal not in self.valid_simulation_goals:
            self.get_logger().error(f"Simulation goal invalid: {goal}")
            return None
        
        request.goal = goal
        request.data = data
        
        
        self.get_logger().info("Sending simulation goal...")
        
        send_future = self._sim_action_client.send_goal_async(request,
            feedback_callback=self.feedback_callback,
        )
        
        result = self.wait_for_goal_complete(send_future)
        
        if result is not None:
            self.get_logger().info(f"Planning result: {result.result}")
        
        return result
        
    def send_moveit_goal(self, request: MotionPlanRequest, foldername: str):
        # Wait for the action server
        self.get_logger().info("Waiting for MoveIt action server...")

        if not self._moveit_action_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Action server unavailable")
            return None

        # Populate the action goal
        goal = MoveitRequest.Goal()
        goal.request = request
        goal.foldername = foldername

        self.get_logger().info("Sending planning request...")

        # Send goal and wait for acceptance/rejection
        send_future = self._moveit_action_client.send_goal_async(goal,
            feedback_callback=self.feedback_callback,
        )

        result = self.wait_for_goal_complete(send_future)
        
        if result is not None:
            self.get_logger().info(f"Planning result: {result.result}")
        
        return result
    
    def feedback_callback(self,feedback_msg):
        #self.get_logger().info(f"Action Feedback (Node State): {feedback_msg.feedback.node_state}")
        self.sim_node_state = feedback_msg.feedback.node_state
    
    def wait_for_goal_complete(self, send_future: Future):
        
        rclpy.spin_until_future_complete(self, send_future)
        
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Goal rejected by action server")
            return None

        self.get_logger().info("Goal accepted; waiting for result...")

        # Wait for the action result
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        response = result_future.result()

        if response is None:
            self.get_logger().error("No result received")
            return None

        result = response.result
        
        return result
    
    def get_sim_node_state(self):
        result = self.send_simulation_goal(Simulation.Goal.GET_CURRENT_STATE)
        if result is None or not result.result:
            raise RuntimeError("Could not read the simulation state")
        return self.sim_node_state
                        
    def build_motion_plan_request(self,pipeline:str,planner:str) -> MotionPlanRequest:
        request = MotionPlanRequest()
        request.group_name = self.group_name
        request.pipeline_id = pipeline
        request.planner_id = planner
        request.num_planning_attempts = self.num_planning_attempts
        request.allowed_planning_time = self.planning_time
        request.max_velocity_scaling_factor = self.max_velocity_scaling_factor
        request.max_acceleration_scaling_factor = self.max_acceleration_scaling_factor
        return request
                
    def generate_folder(self, environment: str, planner_id: str) -> str:
        env_path = Path(environment).expanduser()
        results_path = Path(self.results_folder).expanduser()

        environment_name = f"{env_path.parent.name}_{env_path.stem}"

        return str(
            results_path / environment_name / planner_id
        )
    
    def _wait_until_idle(self):
        while (state := self.get_sim_node_state()) != "IDLE":
            if state == "VACANT":
                raise RuntimeError("Simulation became vacant during the benchmark")

    def _report(self, **changes):
        if not self.progress_file:
            return
        self.progress.update(changes)
        path = Path(self.progress_file)
        temp = path.with_suffix(".tmp")
        try:
            temp.write_text("progress[document.currentScript.dataset.index] = " + json.dumps(self.progress) + ";",
                            encoding="utf-8")
            temp.replace(path)
        except OSError as exc:
            self.get_logger().warning(f"Disabling benchmark progress reporting: {exc}")
            self.progress_file = None

    def main(self):
        self.progress_file = os.getenv("TRAJSIM_PROGRESS_FILE")
        self.progress = dict(done=0, unsuccessful=0, skipped=0)
        for environment in self.environments:
            self.sim_node_state = None
            result = self.send_simulation_goal(
                Simulation.Goal.LOAD_ENVIRONMENT_FROM_FILE, environment
            )
            if result is None or not result.result:
                raise RuntimeError(f"Could not load benchmark environment {environment}")

            for pipeline, planners in self.planners.items():
                for planner in planners:
                    folder = self.generate_folder(environment, planner)
                    for loop in range(1, self.repeats + 1):
                        self._wait_until_idle()
                        request = self.build_motion_plan_request(pipeline, planner)
                        self._report(environment=environment, planner=f"{pipeline}/{planner}",
                                     results=Path(folder).absolute().as_uri() + "/",
                                     results_root=Path(self.results_folder).expanduser().absolute().as_uri() + "/",
                                     loop=loop, start=time.time(), end=None)
                        result = self.send_moveit_goal(request, folder)
                        if result is None:
                            raise RuntimeError(
                                f"No response for {pipeline}/{planner} in {environment}"
                            )

                        stop_repeating = self.run_until_success and result.result
                        skipped = self.repeats - loop if stop_repeating else 0
                        self._report(done=self.progress["done"] + 1, end=time.time(),
                                     unsuccessful=self.progress["unsuccessful"] + int(not result.result),
                                     skipped=self.progress["skipped"] + skipped)
                        if stop_repeating:
                            break

            self._wait_until_idle()


def main(args=None):
    rclpy.init(args=args)

    client = MoveitClient()

    try:
        client.main()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
