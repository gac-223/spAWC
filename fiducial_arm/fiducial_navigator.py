# Copyright (c) 2023 Boston Dynamics, Inc.  All rights reserved.
#
# Downloading, reproducing, distributing or otherwise using the SDK Software
# is subject to the terms and conditions of the Boston Dynamics Software
# Development Kit License (20191101-BDSDK-SL).

""" Detect and follow fiducial tags. """
import time
import numpy as np
import math

from bosdyn import geometry
from bosdyn.api import geometry_pb2, trajectory_pb2
from bosdyn.api.geometry_pb2 import SE2Velocity, SE2VelocityLimit, Vec2
from bosdyn.api.spot import robot_command_pb2 as spot_command_pb2
from bosdyn.client.frame_helpers import VISION_FRAME_NAME, get_vision_tform_body
from bosdyn.client.math_helpers import Quat
from bosdyn.client.robot_command import RobotCommandBuilder


# Use this length to make sure we're commanding the head of the robot
# to a position instead of the center.
BODY_LENGTH = 1.1
NOSE_OFFSET_DISTANCE = 0.27

# offsets for side align
SIDE_OFFSET_DISTANCE = 0.5

class FiducialNavigator():

    def __init__(self, robot_command_client, robot_state_client, max_x_vel, max_y_vel, max_ang_vel):

        self._robot_command_client = robot_command_client
        self._robot_state_client = robot_state_client

        # Latest detected fiducial's position in the world.
        self._current_tag_world_pose = np.array([])

        # Stopping Distance (x,y) offset from the tag and angle offset from desired angle.
        self._tag_offset = float(NOSE_OFFSET_DISTANCE) + BODY_LENGTH / 2.0  # meters

        # Heading angle based on the camera source which detected the fiducial.
        self._angle_desired = None

        # Maximum speeds.
        self._max_x_vel = max_x_vel
        self._max_y_vel = max_y_vel
        self._max_ang_vel = max_ang_vel

        # Epsilon distance between robot and desired go-to point.
        self._x_eps = .05
        self._y_eps = .05
        self._angle_eps = .075



    def go_to_tag(self, fiducial_rt_world, duration=10, side_align=False):
        """Use the position of the april tag in vision world frame and command the robot."""
        # Compute the go-to point (offset_distance + body_length/2) and the heading at
        # this point.
        self._current_tag_world_pose, self._angle_desired = self.offset_tag_pose(
            fiducial_rt_world, self._tag_offset, side_align)

        #Command the robot to go to the tag in vision frame
        mobility_params = self.set_mobility_params()
        tag_cmd = RobotCommandBuilder.synchro_se2_trajectory_point_command(
            goal_x=self._current_tag_world_pose[0], goal_y=self._current_tag_world_pose[1],
            goal_heading=self._angle_desired, frame_name=VISION_FRAME_NAME, params=mobility_params,
            body_height=0.0, locomotion_hint=spot_command_pb2.HINT_AUTO)

        
        #Issue the command to the robot
        self._robot_command_client.robot_command(lease=None, command=tag_cmd,
                                                     end_time_secs=time.time() + duration)
        # #Feedback to check and wait until the robot is in the desired position or timeout
        start_time = time.time()
        current_time = time.time()
        while (not self.final_state() and current_time - start_time < duration):
            time.sleep(.25)
            current_time = time.time()
        return self.final_state()


    # ok so this is in the vision frame of the robot now right
        # we want the dog to be directly in front of the fiducial marker
        # ok, so we want the dog's y coordinate to be same as the fiducials y coordinate?
        # 
    def offset_tag_pose(self, object_rt_world, dist_margin=1.0, side_align=False):
        """Offset the go-to location of the fiducial and compute the desired heading."""


        # if we want to side_align, we want to side_align on the left (spot points in y = -1 direction)
            # z offset = dist_margin
            # and then we want to be like 1/2 a meter back?

        


        # ok so just get the angle of the fiducial

        # and then we can use polar coordinates to get the x, y with the angle
        # r = the offset vector

        # this gives us the xyz point that is orthogonal to the fiducial marker
        desired_vector = object_rt_world.transform_point(0, 0, dist_margin)

        # get the unit vector that tells us the orientation of the direction within the vision frame
        heading = object_rt_world.rot.transform_point(0, 0, -1)
        if side_align:
            desired_vector = object_rt_world.transform_point(0, SIDE_OFFSET_DISTANCE, SIDE_OFFSET_DISTANCE)
            heading = object_rt_world.rot.transform_point(0, -1, 0)
        
        # getting the yaw/rotation about the z axis to orient the body
        heading = self.get_desired_angle(np.array(heading))

        goto_rt_world = np.array([
            desired_vector[0],
            desired_vector[1]
        ])
        
        return goto_rt_world, heading

        # robot_state = self._robot_state_client.get_robot_state()
        # robot_rt_world = get_vision_tform_body(robot_state.kinematic_state.transforms_snapshot)
        # robot_to_object_ewrt_world = np.array(
        #     [object_rt_world.x - robot_rt_world.x, object_rt_world.y - robot_rt_world.y, 0])
        # robot_to_object_ewrt_world_norm = robot_to_object_ewrt_world / np.linalg.norm(
        #     robot_to_object_ewrt_world)
        # heading = self.get_desired_angle(robot_to_object_ewrt_world_norm)
        # goto_rt_world = np.array([
        #     object_rt_world.x - robot_to_object_ewrt_world_norm[0] * dist_margin,
        #     object_rt_world.y - robot_to_object_ewrt_world_norm[1] * dist_margin
        # ])
        # return goto_rt_world, heading

    # def offset_tag_pose(self, object_rt_world, dist_margin=1.0):
    #     """Offset the go-to location of the fiducial and compute the desired heading."""
    #     robot_state = self._robot_state_client.get_robot_state()
    #     robot_rt_world = get_vision_tform_body(robot_state.kinematic_state.transforms_snapshot)
    #     robot_to_object_ewrt_world = np.array(
    #         [object_rt_world.x - robot_rt_world.x, object_rt_world.y - robot_rt_world.y, 0])
    #     robot_to_object_ewrt_world_norm = robot_to_object_ewrt_world / np.linalg.norm(
    #         robot_to_object_ewrt_world)
    #     heading = self.get_desired_angle(robot_to_object_ewrt_world_norm)
    #     goto_rt_world = np.array([
    #         object_rt_world.x - robot_to_object_ewrt_world_norm[0] * dist_margin,
    #         object_rt_world.y - robot_to_object_ewrt_world_norm[1] * dist_margin
    #     ])
    #     return goto_rt_world, heading

    def get_desired_angle(self, xhat):
        """Compute heading based on the vector from robot to object."""
        zhat = [0.0, 0.0, 1.0]
        yhat = np.cross(zhat, xhat)
        mat = np.array([xhat, yhat, zhat]).transpose()
        return Quat.from_matrix(mat).to_yaw()

    def set_mobility_params(self):
        """Set robot mobility params for speed."""
        
        body_control = self.set_default_body_control()

        speed_limit = SE2VelocityLimit(
            max_vel=SE2Velocity(
                linear=Vec2(x=self._max_x_vel, y=self._max_y_vel), angular=self._max_ang_vel),
            min_vel=SE2Velocity(
                linear=Vec2(x=-self._max_x_vel, y=-self._max_y_vel), angular=-self._max_ang_vel))

        mobility_params = spot_command_pb2.MobilityParams(
                    vel_limit=speed_limit, body_control=body_control,
                    locomotion_hint=spot_command_pb2.HINT_AUTO)

        
        return mobility_params

    def final_state(self):
        """Check if the current robot state is within range of the fiducial position."""
        robot_state = self._robot_state_client.get_robot_state()

        vision_T = get_vision_tform_body(robot_state.kinematic_state.transforms_snapshot)
        robot_angle = vision_T.rot.to_yaw()
        if self._current_tag_world_pose.size != 0:
            x_dist = abs(self._current_tag_world_pose[0] - vision_T.x)
            y_dist = abs(self._current_tag_world_pose[1] - vision_T.y)
            angle = abs((self._angle_desired - robot_angle + math.pi) % (2 * math.pi) - math.pi )
            if ((x_dist < self._x_eps) and (y_dist < self._y_eps) and (angle < self._angle_eps)):
                return True
        return False

    @staticmethod
    def set_default_body_control():
        """Set default body control params to current body position"""
        footprint_R_body = geometry.EulerZXY()
        position = geometry_pb2.Vec3(x=0.0, y=0.0, z=0.0)
        rotation = footprint_R_body.to_quaternion()
        pose = geometry_pb2.SE3Pose(position=position, rotation=rotation)
        point = trajectory_pb2.SE3TrajectoryPoint(pose=pose)
        traj = trajectory_pb2.SE3Trajectory(points=[point])
        return spot_command_pb2.BodyControlParams(base_offset_rt_footprint=traj)




