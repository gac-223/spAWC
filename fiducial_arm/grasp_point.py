# Copyright (c) 2023 Boston Dynamics, Inc.  All rights reserved.
#
# Downloading, reproducing, distributing or otherwise using the SDK Software
# is subject to the terms and conditions of the Boston Dynamics Software
# Development Kit License (20191101-BDSDK-SL).

"""Tutorial to show how to use Spot's arm.
"""
import argparse
import sys

import bosdyn.client
import bosdyn.client.lease
import bosdyn.client.util
from bosdyn.api import geometry_pb2
from bosdyn.client import math_helpers
from bosdyn.client.frame_helpers import GRAV_ALIGNED_BODY_FRAME_NAME, ODOM_FRAME_NAME, get_a_tform_b
from bosdyn.client.robot_command import (RobotCommandBuilder, RobotCommandClient,
                                         block_until_arm_arrives, blocking_stand)
from bosdyn.client.robot_state import RobotStateClient
from bosdyn.client.math_helpers import Quat

import math



# Copyright (c) 2023 Boston Dynamics, Inc.  All rights reserved.
#
# Downloading, reproducing, distributing or otherwise using the SDK Software
# is subject to the terms and conditions of the Boston Dynamics Software
# Development Kit License (20191101-BDSDK-SL).

"""Tutorial to show how to use Spot's arm.
"""
import argparse
import sys
import time

import cv2
import numpy as np

import bosdyn.client
import bosdyn.client.estop
import bosdyn.client.lease
import bosdyn.client.util
from bosdyn.api import estop_pb2, geometry_pb2, image_pb2, manipulation_api_pb2
from bosdyn.client.estop import EstopClient
from bosdyn.client.frame_helpers import VISION_FRAME_NAME, get_vision_tform_body, math_helpers
from bosdyn.client.image import ImageClient
from bosdyn.client.manipulation_api_client import ManipulationApiClient
from bosdyn.client.robot_command import RobotCommandClient, blocking_stand
from bosdyn.client.robot_state import RobotStateClient

from dotenv import load_dotenv
load_dotenv()

g_image_click = None
g_image_display = None





# Copyright (c) 2023 Boston Dynamics, Inc.  All rights reserved.
#
# Downloading, reproducing, distributing or otherwise using the SDK Software
# is subject to the terms and conditions of the Boston Dynamics Software
# Development Kit License (20191101-BDSDK-SL).

"""Tutorial to show how to use Spot's arm.
"""

import argparse
import sys
import time

import bosdyn.api.gripper_command_pb2
import bosdyn.client
import bosdyn.client.lease
import bosdyn.client.util
from bosdyn.api import arm_command_pb2, geometry_pb2
from bosdyn.client import math_helpers
from bosdyn.client.frame_helpers import GRAV_ALIGNED_BODY_FRAME_NAME, ODOM_FRAME_NAME, get_a_tform_b
from bosdyn.client.robot_command import (RobotCommandBuilder, RobotCommandClient,
                                         block_until_arm_arrives, blocking_stand)
from bosdyn.client.robot_state import RobotStateClient

from dotenv import load_dotenv
load_dotenv()

Z_GRASP_POINT = 0.2

class GraspPoint(object):

    def __init__(self, robot, command_client, robot_state_client):

        self._robot = robot
        self._robot_state_client = robot_state_client
        self._command_client = command_client

    # def offset_arm_position(self, object_rt_world, dist_margin=0.2):
    #     """Offset the go-to location of the fiducial and compute the desired heading"""

    # actually when manipulating arm, maybe just add 0.2 m in the z?

    # actually lets just have a function to move an arm to a point
    def move_arm_body_follow(self, coordinates):
        x = coordinates.x
        y = coordinates.y
        z = coordinates.z

        hand_pos_rt_body = geometry_pb2.Vec3(x=x, y=y, z=z)

        # Rotation as a quaternion.
        qw = 1
        qx = 0
        qy = 0
        qz = 0
        body_Q_hand = geometry_pb2.Quaternion(w=qw, x=qx, y=qy, z=qz)

         # Build the SE(3) pose of the desired hand position in the moving body frame.
        body_T_hand = geometry_pb2.SE3Pose(position=hand_pos_rt_body, rotation=body_Q_hand)

        # Transform the desired from the moving body frame to the odom frame.
        robot_state = self._robot_state_client.get_robot_state()
        odom_T_body = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot,
                                    ODOM_FRAME_NAME, GRAV_ALIGNED_BODY_FRAME_NAME)
        odom_T_hand = odom_T_body * math_helpers.SE3Pose.from_proto(body_T_hand)

        # duration in seconds
        seconds = 5

        # Create the arm command.
        arm_command = RobotCommandBuilder.arm_pose_command(
            odom_T_hand.x, odom_T_hand.y, odom_T_hand.z, odom_T_hand.rot.w, odom_T_hand.rot.x,
            odom_T_hand.rot.y, odom_T_hand.rot.z, ODOM_FRAME_NAME, seconds)

        # Tell the robot's body to follow the arm
        follow_arm_command = RobotCommandBuilder.follow_arm_command()

        # Combine the arm and mobility commands into one synchronized command.
        command = RobotCommandBuilder.build_synchro_command(follow_arm_command, arm_command)

        # Send the request
        move_command_id = self._command_client.robot_command(command)
        robot.logger.info('Moving arm to position.')

        self.block_until_arm_arrives_with_prints(self._robot, self._command_client, move_command_id)

    def angle_grasp_down(self):

        # Rotation as a quaternion.
        # angle down at a 90 degree angle
        q = Quat.from_pitch(math.pi / 2)

        body_Q_hand = geometry_pb2.Quaternion(w=q.w, x=q.x, y=q.y, z=q.z)

         # Build the SE(3) pose of the desired hand position in the moving body frame.
        body_T_hand = geometry_pb2.SE3Pose(rotation=body_Q_hand)

         # Transform the desired from the moving body frame to the odom frame.
        robot_state = self._robot_state_client.get_robot_state()
        odom_T_body = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot,
                                    ODOM_FRAME_NAME, GRAV_ALIGNED_BODY_FRAME_NAME)
        odom_T_hand = odom_T_body * math_helpers.SE3Pose.from_proto(body_T_hand)

        # duration in seconds
        seconds = 5

        # Create the arm command.
        arm_command = RobotCommandBuilder.arm_pose_command(
            odom_T_hand.x, odom_T_hand.y, odom_T_hand.z, odom_T_hand.rot.w, odom_T_hand.rot.x,
            odom_T_hand.rot.y, odom_T_hand.rot.z, ODOM_FRAME_NAME, seconds)

        # Tell the robot's body to follow the arm
        follow_arm_command = RobotCommandBuilder.follow_arm_command()

        # Combine the arm and mobility commands into one synchronized command.
        command = RobotCommandBuilder.build_synchro_command(follow_arm_command, arm_command)

        # Send the request
        move_command_id = self._command_client.robot_command(command)
        robot.logger.info('Moving arm to position.')

        self.block_until_arm_arrives_with_prints(self._robot, self._command_client, move_command_id)

    def open_gripper(self):
        gripper_command = RobotCommandBuilder.claw_gripper_open_fraction_command(1.0)

        # Send the request
        cmd_id = self._command_client.robot_command(gripper_command)
        robot.logger.info('Moving arm to position 1.')

        # Wait until the arm arrives at the goal.
        self.block_until_arm_arrives_with_prints(self._robot, self._command_client, cmd_id)

    def close_gripper(self):
        gripper_command = RobotCommandBuilder.claw_gripper_open_fraction_command(0.0)

        # Send the request
        cmd_id = self._command_client.robot_command(gripper_command)
        robot.logger.info('Moving arm to position 1.')

        # Wait until the arm arrives at the goal.
        self.block_until_arm_arrives_with_prints(self._robot, self._command_client, cmd_id)

    def pick_up_bucket(self, coordinates):
        temp_coords = coordinates
        temp_coords.z += 1.0
        self.move_arm_body_follow(temp_coords)
        self.angle_grasp_down()
        self.open_gripper()
        temp_coords = coordinates
        temp_coords.z += 0.2
        self.move_arm_body_follow(temp_coords)
        self.close_gripper()
        temp_coords = coordinates
        temp_coords.z += 1.0
        self.move_arm_body_follow(temp_coords)
        temp_coords = coordinates
        temp_coords.z += 0.2
        self.move_arm_body_follow(temp_coords)
        self.open_gripper()
        temp_coords = coordinates
        temp_coords.z += 1.0
        self.move_arm_body_follow(temp_coords)
        self.close_gripper()

    def block_until_arm_arrives_with_prints(robot, command_client, cmd_id):
    """Block until the arm arrives at the goal and print the distance remaining.
        Note: a version of this function is available as a helper in robot_command
        without the prints.
    """
        while True:
            feedback_resp = command_client.robot_command_feedback(cmd_id)
            measured_pos_distance_to_goal = feedback_resp.feedback.synchronized_feedback.arm_command_feedback.arm_cartesian_feedback.measured_pos_distance_to_goal
            measured_rot_distance_to_goal = feedback_resp.feedback.synchronized_feedback.arm_command_feedback.arm_cartesian_feedback.measured_rot_distance_to_goal
            robot.logger.info('Distance to go: %.2f meters, %.2f radians',
                            measured_pos_distance_to_goal, measured_rot_distance_to_goal)

            if feedback_resp.feedback.synchronized_feedback.arm_command_feedback.arm_cartesian_feedback.status == arm_command_pb2.ArmCartesianCommand.Feedback.STATUS_TRAJECTORY_COMPLETE:
                robot.logger.info('Move complete.')
                break
            time.sleep(0.1)



    

   

    











def add_grasp_constraint(config, grasp, robot_state_client):
    # There are 3 types of constraints:
    #   1. Vector alignment
    #   2. Full rotation
    #   3. Squeeze grasp
    #
    # You can specify more than one if you want and they will be OR'ed together.

    # For these options, we'll use a vector alignment constraint.
    use_vector_constraint = config.force_top_down_grasp or config.force_horizontal_grasp

    # Specify the frame we're using.
    grasp.grasp_params.grasp_params_frame_name = VISION_FRAME_NAME

    if use_vector_constraint:
        if config.force_top_down_grasp:
            # Add a constraint that requests that the x-axis of the gripper is pointing in the
            # negative-z direction in the vision frame.

            # The axis on the gripper is the x-axis.
            axis_on_gripper_ewrt_gripper = geometry_pb2.Vec3(x=1, y=0, z=0)

            # The axis in the vision frame is the negative z-axis
            axis_to_align_with_ewrt_vo = geometry_pb2.Vec3(x=0, y=0, z=-1)

        if config.force_horizontal_grasp:
            # Add a constraint that requests that the y-axis of the gripper is pointing in the
            # positive-z direction in the vision frame.  That means that the gripper is constrained to be rolled 90 degrees and pointed at the horizon.

            # The axis on the gripper is the y-axis.
            axis_on_gripper_ewrt_gripper = geometry_pb2.Vec3(x=0, y=1, z=0)

            # The axis in the vision frame is the positive z-axis
            axis_to_align_with_ewrt_vo = geometry_pb2.Vec3(x=0, y=0, z=1)

        # Add the vector constraint to our proto.
        constraint = grasp.grasp_params.allowable_orientation.add()
        constraint.vector_alignment_with_tolerance.axis_on_gripper_ewrt_gripper.CopyFrom(
            axis_on_gripper_ewrt_gripper)
        constraint.vector_alignment_with_tolerance.axis_to_align_with_ewrt_frame.CopyFrom(
            axis_to_align_with_ewrt_vo)

        # We'll take anything within about 10 degrees for top-down or horizontal grasps.
        constraint.vector_alignment_with_tolerance.threshold_radians = 0.17

    elif config.force_45_angle_grasp:
        # Demonstration of a RotationWithTolerance constraint.  This constraint allows you to
        # specify a full orientation you want the hand to be in, along with a threshold.
        #
        # You might want this feature when grasping an object with known geometry and you want to
        # make sure you grasp a specific part of it.
        #
        # Here, since we don't have anything in particular we want to grasp,  we'll specify an
        # orientation that will have the hand aligned with robot and rotated down 45 degrees as an
        # example.

        # First, get the robot's position in the world.
        robot_state = robot_state_client.get_robot_state()
        vision_T_body = get_vision_tform_body(robot_state.kinematic_state.transforms_snapshot)

        # Rotation from the body to our desired grasp.
        body_Q_grasp = math_helpers.Quat.from_pitch(0.785398)  # 45 degrees
        vision_Q_grasp = vision_T_body.rotation * body_Q_grasp

        # Turn into a proto
        constraint = grasp.grasp_params.allowable_orientation.add()
        constraint.rotation_with_tolerance.rotation_ewrt_frame.CopyFrom(vision_Q_grasp.to_proto())

        # We'll accept anything within +/- 10 degrees
        constraint.rotation_with_tolerance.threshold_radians = 0.17

    elif config.force_squeeze_grasp:
        # Tell the robot to just squeeze on the ground at the given point.
        constraint = grasp.grasp_params.allowable_orientation.add()
        constraint.squeeze_grasp.SetInParent()


