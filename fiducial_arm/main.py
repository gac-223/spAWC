# Copyright (c) 2023 Boston Dynamics, Inc.  All rights reserved.
#
# Downloading, reproducing, distributing or otherwise using the SDK Software
# is subject to the terms and conditions of the Boston Dynamics Software
# Development Kit License (20191101-BDSDK-SL).

""" Detect and follow fiducial tags. """
import logging
import math
import signal
import sys
import threading
import time
from sys import platform

import cv2
import numpy as np
from PIL import Image

import bosdyn.client
import bosdyn.client.util
from bosdyn import geometry
from bosdyn.api import geometry_pb2, image_pb2, trajectory_pb2, world_object_pb2
from bosdyn.api.geometry_pb2 import SE2Velocity, SE2VelocityLimit, Vec2
from bosdyn.api.spot import robot_command_pb2 as spot_command_pb2
from bosdyn.client import ResponseError, RpcError, create_standard_sdk
from bosdyn.client.frame_helpers import (BODY_FRAME_NAME, VISION_FRAME_NAME, get_a_tform_b,
                                         get_vision_tform_body)
from bosdyn.client.image import ImageClient, build_image_request
from bosdyn.client.lease import LeaseClient
from bosdyn.client.math_helpers import Quat, SE3Pose
from bosdyn.client.power import PowerClient
from bosdyn.client.robot_command import RobotCommandBuilder, RobotCommandClient, blocking_stand
from bosdyn.client.robot_id import RobotIdClient, version_tuple
from bosdyn.client.robot_state import RobotStateClient
from bosdyn.client.world_object import WorldObjectClient

from dotenv import load_dotenv
load_dotenv()

#pylint: disable=no-member
LOGGER = logging.getLogger()

# Use this length to make sure we're commanding the head of the robot
# to a position instead of the center.
BODY_LENGTH = 1.1

MAX_ATTEMPTS = 100000


# class Exit(object):
#     """Handle exiting on SIGTERM."""

#     def __init__(self):
#         self._kill_now = False
#         signal.signal(signal.SIGTERM, self._sigterm_handler)

#     def __enter__(self):
#         return self

#     def __exit__(self, _type, _value, _traceback):
#         return False

#     def _sigterm_handler(self, _signum, _frame):
#         self._kill_now = True

#     @property
#     def kill_now(self):
#         """Return if sigterm received and program should end."""
#         return self._kill_now


def main():
    """Command-line interface."""
    import argparse

    parser = argparse.ArgumentParser()
    bosdyn.client.util.add_base_arguments(parser)
    options = parser.parse_args()


    # See hello_spot.py for an explanation of these lines.
    bosdyn.client.util.setup_logging(config.verbose)

    # Create robot object.
    sdk = create_standard_sdk('GraspFiducialPayload')
    robot = sdk.create_robot(options.hostname)
    

    try:

        bosdyn.client.util.authenticate(robot)
        robot.time_sync.wait_for_sync()

        assert robot.has_arm(), 'Robot requires an arm to run this example.'

        # Verify the robot is not estopped.
        assert not robot.is_estopped(), 'Robot is estopped. ' \
                                        'Please use an external E-Stop client, ' \
                                        'such as the estop SDK example, to configure E-Stop.'


        world_object_client = robot.ensure_client(WorldObjectClient.default_service_name)
        robot_state_client = robot.ensure_client(RobotStateClient.default_service_name)
        robot_command_client = robot.ensure_client(RobotCommandClient.default_service_name)

        fiducial_detector = FiducialDetector(world_object_client)
        fiducial_navigator = FiducialNavigator(robot, robot_command_client, robot_state_client)
        grasp_point = GraspPoint(robot, robot_command_client, robot_state_client)

        time.sleep(.1)

        lease_client = robot.ensure_client(LeaseClient.default_service_name)

        with bosdyn.client.lease.LeaseKeepAlive(lease_client, must_acquire=True,
                                                    return_at_exit=True):

            # Now, we are ready to power on the robot. This call will block until the power
            # is on. Commands would fail if this did not happen. We can also check that the robot is
            # powered at any point.
            robot.logger.info('Powering on robot... This may take a several seconds.')
            robot.power_on(timeout_sec=20)
            assert robot.is_powered_on(), 'Robot power on failed.'
            robot.logger.info('Robot powered on.')

             # Tell the robot to stand up. The command service is used to issue commands to a robot.
            # The set of valid commands for a robot depends on hardware configuration. See
            # RobotCommandBuilder for more detailed examples on command building. The robot
            # command service requires timesync between the robot and the client.
            robot.logger.info('Commanding robot to stand...')
            blocking_stand(command_client, timeout_sec=10)
            robot.logger.info('Robot standing.')
            

            num_attempts = 0
            while num_attempts <= MAX_ATTEMPTS:
                fiducial_rt_world = fiducial_detector.get_first_fiducial_and_position()
                if fiducial_rt_world is None:
                    print('No fiducials found')
                    continue


                if not fiducial_navigator.go_to_tag(fiducial_rt_world):
                    print('Failed to navigate to tag')
                    continue

                grasp_point.pick_up_bucket(fiducial_rt_world)
    except RpcError as err:
        LOGGER.error('Failed to communicate with robot: %s', err)
                


    return False


if __name__ == '__main__':
    if not main():
        sys.exit(1)
