# Copyright (c) 2023 Boston Dynamics, Inc.  All rights reserved.
#
# Downloading, reproducing, distributing or otherwise using the SDK Software
# is subject to the terms and conditions of the Boston Dynamics Software
# Development Kit License (20191101-BDSDK-SL).

""" Detect and follow fiducial tags. """
import argparse
import logging
import sys
import time
import math

import bosdyn.client.lease
import bosdyn.client.util
from bosdyn.client import RpcError, create_standard_sdk
from bosdyn.client.lease import LeaseClient
from bosdyn.client.robot_state import RobotStateClient
from bosdyn.client.world_object import WorldObjectClient
from bosdyn.client.manipulation_api_client import ManipulationApiClient
from bosdyn.client.robot_command import RobotCommandBuilder, RobotCommandClient, blocking_stand
from bosdyn.api import geometry_pb2

  
  

  


from fiducial_detector import FiducialDetector
from fiducial_navigator import FiducialNavigator
from grasp_point import GraspPoint
from arm_manipulator import ArmManipulator

from dotenv import load_dotenv
load_dotenv()

#pylint: disable=no-member
LOGGER = logging.getLogger()

# Use this length to make sure we're commanding the head of the robot
# to a position instead of the center.

MAX_ATTEMPTS = 100




def main():
    """Command-line interface."""

    parser = argparse.ArgumentParser()
    bosdyn.client.util.add_base_arguments(parser)
    options = parser.parse_args()


    # See hello_spot.py for an explanation of these lines.
    bosdyn.client.util.setup_logging(options.verbose)

    # Create robot object.
    sdk = create_standard_sdk('GraspFiducialPayload')
    robot = sdk.create_robot(options.hostname)
    bosdyn.client.util.authenticate(robot)
    robot.time_sync.wait_for_sync()
    lease_client = robot.ensure_client(LeaseClient.default_service_name)
    robot_command_client = robot.ensure_client(RobotCommandClient.default_service_name)


    assert robot.has_arm(), 'Robot requires an arm to run this example.'

    # Verify the robot is not estopped.
    assert not robot.is_estopped(), 'Robot is estopped. ' \
                                    'Please use an external E-Stop client, ' \
                                    'such as the estop SDK example, to configure E-Stop.'

    
    with bosdyn.client.lease.LeaseKeepAlive(lease_client, must_acquire=True,
                                                    return_at_exit=True):

        try:

            world_object_client = robot.ensure_client(WorldObjectClient.default_service_name)
            manipulation_api_client = robot.ensure_client(ManipulationApiClient.default_service_name)
            robot_state_client = robot.ensure_client(RobotStateClient.default_service_name)

            fiducial_detector = FiducialDetector(world_object_client)
            fiducial_navigator = FiducialNavigator(robot_command_client, robot_state_client)
            grasp_point = GraspPoint(manipulation_api_client)
            arm_manipulator = ArmManipulator(robot, robot_command_client, robot_state_client)

            time.sleep(.1)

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
            blocking_stand(robot_command_client, timeout_sec=10)
            robot.logger.info('Robot standing.')
                

            for num_attempts in range(MAX_ATTEMPTS):
                time.sleep(0.5)

                fiducial_rt_world = fiducial_detector.get_first_fiducial_and_position()
                if fiducial_rt_world is None:
                    print('No fiducials found')
                    continue

                if not fiducial_navigator.go_to_tag(fiducial_rt_world, 20):
                    print('Navigation Failed')
                    continue

                fiducial_rt_world = fiducial_detector.get_first_fiducial_and_position()
                if fiducial_rt_world is None:
                    print('No fiducials found')
                    continue

                if not grasp_point.pick_object(fiducial_rt_world, 20):
                    print('Grasp Failed')
                    continue

                # if not fiducial_navigator.go_to_tag(fiducial_rt_world):
                #     print('Failed to navigate to tag')
                #     continue

                # fiducial_rt_world = fiducial_detector.get_first_fiducial_and_position()
                # if fiducial_rt_world is None:
                #     print('No fiducials found')
                #     continue


                # if not grasp_point.pick_up_bucket(fiducial_rt_world):
                #     print("Grasp Failed")
                #     continue
                robot.logger.info('Detect Fiducial And Pick Up Object Complete')
                break

            # now move arm to a carry position
            carry_cmd = RobotCommandBuilder.arm_carry_command()
            robot_command_client.robot_command(carry_cmd)

            time.sleep(5)

            blocking_stand(robot_command_client, timeout_sec=10)

            vector = geometry_pb2.Vec3(x=0.8, y=0.0, z=0.6)

            arm_manipulator.move_arm(vector, math.pi/2)

            time.sleep(0.1)


            vector.x = 0.2
            arm_manipulator.move_arm(vector, math.pi/2)

            time.sleep(0.1)

            
            vector.x = -0.15
            arm_manipulator.move_arm(vector, math.pi/2)

            time.sleep(0.1)


            vector.z = 0.3
            arm_manipulator.move_arm(vector, math.pi/2)
            time.sleep(0.1)


            gripper_command = RobotCommandBuilder.claw_gripper_open_fraction_command(1.0)

            command = RobotCommandBuilder.build_synchro_command(gripper_command)

            cmd_id = robot_command_client.robot_command(command)
            time.sleep(0.5)

            vector.z = 0.5
            arm_manipulator.move_arm(vector, math.pi/2)
            time.sleep(3)


            time.sleep(5)


                

        except Exception as err:
            LOGGER.error('Failed to communicate with robot: %s', err)
            return False
        finally:
            stow_cmd = RobotCommandBuilder.arm_stow_command()
            robot_command_client.robot_command(stow_cmd)
            time.sleep(5)
            robot.power_off(cut_immediately=False, timeout_sec=20)
            assert not robot.is_powered_on(), 'Robot power off failed.'
            robot.logger.info('Robot safely powered off.')
                


    return True


if __name__ == '__main__':
    if not main():
        sys.exit(1)
