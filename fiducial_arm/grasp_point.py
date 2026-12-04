import math
import time
from bosdyn.api import geometry_pb2, manipulation_api_pb2
from bosdyn.api.spot import robot_command_pb2 as spot_command_pb2
from bosdyn.client.frame_helpers import (
    GRAV_ALIGNED_BODY_FRAME_NAME,
    HAND_FRAME_NAME,
    VISION_FRAME_NAME,
    get_a_tform_b,
)
from bosdyn.client.math_helpers import Quat
from bosdyn.client.robot_command import (
    RobotCommandBuilder,
    block_until_arm_arrives,
)
# all coordinate points are relative to the vision frame
class GraspPoint():

    def __init__(self, robot, manipulation_api_client, robot_state_client, command_client, max_x_vel, max_y_vel, max_ang_vel):

        self._robot = robot
        self._manipulation_api_client = manipulation_api_client
        self._robot_state_client = robot_state_client
        self._command_client = command_client
        self._max_x_vel = max_x_vel
        self._max_y_vel = max_y_vel
        self._max_ang_vel = max_ang_vel

    def pick_object(self, coordinates, duration=10):
        offset_coordinates = geometry_pb2.Vec3(x=coordinates.position.x, y=coordinates.position.y, z=coordinates.position.z + 0.06)
        grasp = manipulation_api_pb2.PickObject(frame_name=VISION_FRAME_NAME, object_rt_frame=offset_coordinates)

        grasp.grasp_params.grasp_params_frame_name = VISION_FRAME_NAME
        
        self.force_top_down_grasp(grasp)

        # Ask the robot to pick up the object
        grasp_request = manipulation_api_pb2.ManipulationApiRequest(pick_object=grasp)

        # Send the request
        cmd_response = self._manipulation_api_client.manipulation_api_command(
            manipulation_api_request=grasp_request)

        start_time = time.time()
        current_time = time.time()

        while current_time < start_time + duration:
            feedback_request = manipulation_api_pb2.ManipulationApiFeedbackRequest(
                manipulation_cmd_id=cmd_response.manipulation_cmd_id)

            # Send the request
            response = self._manipulation_api_client.manipulation_api_feedback_command(
                manipulation_api_feedback_request=feedback_request)

            print(
                f'Current state: {manipulation_api_pb2.ManipulationFeedbackState.Name(response.current_state)}'
            )

            if (response.current_state == manipulation_api_pb2.MANIP_STATE_GRASP_SUCCEEDED or
                response.current_state == manipulation_api_pb2.MANIP_STATE_DONE): 
                return True
            elif (response.current_state == manipulation_api_pb2.MANIP_STATE_GRASP_FAILED or
                    response.current_state == manipulation_api_pb2.MANIP_STATE_GRASP_PLANNING_NO_SOLUTION or
                    response.current_state == manipulation_api_pb2.MANIP_STATE_GRASP_FAILED_TO_RAYCAST_INTO_MAP):
                return False

            time.sleep(0.25)
            current_time = time.time()

        return False

    def final_state(self, cmd_response):
        feedback_request = manipulation_api_pb2.ManipulationApiFeedbackRequest(
            manipulation_cmd_id=cmd_response.manipulation_cmd_id)

        # Send the request
        response = self._manipulation_api_client.manipulation_api_feedback_command(
            manipulation_api_feedback_request=feedback_request)

        print(
            f'Current state: {manipulation_api_pb2.ManipulationFeedbackState.Name(response.current_state)}'
        )

        if (response.current_state == manipulation_api_pb2.MANIP_STATE_GRASP_SUCCEEDED or
            response.current_state == manipulation_api_pb2.MANIP_STATE_DONE):
            return True
        else:
            return False

    def force_top_down_grasp(self, grasp):

        # we want to force the hand to grab from top down
        # choose the x axis on the gripper
        axis_on_gripper_ewrt_gripper = geometry_pb2.Vec3(x=1, y=0, z=0)

        # choose the negative z axis on the vision frame
        axis_to_align_with_ewrt_vo = geometry_pb2.Vec3(x=0, y=0, z=-1)
        
        # Add the vector constraint to our proto.
        constraint = grasp.grasp_params.allowable_orientation.add()
        constraint.vector_alignment_with_tolerance.axis_on_gripper_ewrt_gripper.CopyFrom(
            axis_on_gripper_ewrt_gripper
        )
        constraint.vector_alignment_with_tolerance.axis_to_align_with_ewrt_frame.CopyFrom(
            axis_to_align_with_ewrt_vo
        )

        # We'll take anything within about 10 degrees for top-down or horizontal grasps.
        constraint.vector_alignment_with_tolerance.threshold_radians = 0.17

        # q = Quat.from_pitch(math.pi / 2)
        # constraint.rotation_with_tolerance.rotation_ewrt_frame.CopyFrom(q.to_proto())
        

        
        grasp.grasp_params.position_constraint = manipulation_api_pb2.GRASP_POSITION_CONSTRAINT_FIXED_AT_USER_POSITION

    # move arm to a point relative to the vision frame
    def move_arm_body_follow(self, coordinates, radians = None, duration = 3):
        x = coordinates.x
        y = coordinates.y
        z = coordinates.z

        # Rotation as a quaternion.
        # angle down at a 90 degree angle
        q = Quat.from_pitch(radians) if radians is not None else None

        
        robot_state = self._robot_state_client.get_robot_state()


        target_rotation_vision = None
        if q is not None:
            # must get the vision_frame of the body in order to give a reference as to which coordinate grid to rotate
            vision_T_body = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot,
                                    VISION_FRAME_NAME, GRAV_ALIGNED_BODY_FRAME_NAME)

            if vision_T_body is None:
                self._robot.logger.info('Could not obtain vision_T_body transform')
                return False

            # rotating q degrees relative to the body frame (z = true Z)
            target_rotation_vision = vision_T_body.rotation * q
        else:
            vision_T_current_hand = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot,
                                    VISION_FRAME_NAME, HAND_FRAME_NAME)
        
            if vision_T_current_hand is None:
                self._robot.logger.info('Could not obtain vision_T_current_hand transform')
                return False
            target_rotation_vision = vision_T_current_hand.rotation


        arm_command = RobotCommandBuilder.arm_pose_command(
            x, y, z, target_rotation_vision.w, target_rotation_vision.x, target_rotation_vision.y, target_rotation_vision.z, VISION_FRAME_NAME, duration
        )

        # Tell the robot's body to follow the arm
        follow_arm_command = RobotCommandBuilder.follow_arm_command()
        follow_arm_command.synchronized_command.mobility_command.params.Pack(
            spot_command_pb2.MobilityParams(
                vel_limit=geometry_pb2.SE2VelocityLimit(
                    max_vel=geometry_pb2.SE2Velocity(
                        linear=geometry_pb2.Vec2(x=self._max_x_vel, y=self._max_y_vel),
                        angular=self._max_ang_vel,
                    ),
                    min_vel=geometry_pb2.SE2Velocity(
                        linear=geometry_pb2.Vec2(x=-self._max_x_vel, y=-self._max_y_vel),
                        angular=-self._max_ang_vel,
                    ),
                )
            )
        )

        # Combine the arm and mobility commands into one synchronized command.
        command = RobotCommandBuilder.build_synchro_command(follow_arm_command, arm_command)

        # Send the request
        move_command_id = self._command_client.robot_command(command)
        self._robot.logger.info('Moving arm to position.')

        return block_until_arm_arrives(self._command_client, move_command_id, duration+2)

    def set_gripper_open_fraction(self, fraction):
        gripper_command = RobotCommandBuilder.claw_gripper_open_fraction_command(fraction)

        command = RobotCommandBuilder.build_synchro_command(gripper_command)


        cmd_id = self._command_client.robot_command(command)
        self._robot.logger.info('Moving gripper to position.')

        time.sleep(2)

    def pick_up_bucket(self, coordinates):
        x = coordinates.position.x
        y = coordinates.position.y
        z = coordinates.position.z


        if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.25), math.pi/2,3):
            return False
        self.set_gripper_open_fraction(1.0)
        if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.025), math.pi/2, 3):
            return False
        self.set_gripper_open_fraction(0.0)
        if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.25), math.pi/2, 3):
            # not a failure state?
            return True

        return True




    



# class GraspPoint():

#     def __init__(self, robot, command_client, robot_state_client, manipulation_api_client):

#         self._robot = robot
#         self._robot_state_client = robot_state_client
#         self._command_client = command_client
#         self._manipulation_api_client = manipulation_api_client


    

#     # # move arm to a point relative to the vision frame
#     # def move_arm_body_follow(self, coordinates, radians = None, duration = 5):
#     #     x = coordinates.x
#     #     y = coordinates.y
#     #     z = coordinates.z

#     #     # Rotation as a quaternion.
#     #     # angle down at a 90 degree angle
#     #     q = Quat.from_pitch(radians) if radians is not None else None

        
#     #     robot_state = self._robot_state_client.get_robot_state()


#     #     target_rotation_vision = None
#     #     if q is not None:
#     #         # must get the vision_frame of the body in order to give a reference as to which coordinate grid to rotate
#     #         vision_T_body = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot,
#     #                                 VISION_FRAME_NAME, GRAV_ALIGNED_BODY_FRAME_NAME)

#     #         if vision_T_body is None:
#     #             self._robot.logger.info('Could not obtain vision_T_body transform')
#     #             return False

#     #         # rotating q degrees relative to the body frame (z = true Z)
#     #         target_rotation_vision = vision_T_body.rotation * q
#     #     else:
#     #         vision_T_current_hand = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot,
#     #                                 VISION_FRAME_NAME, HAND_FRAME_NAME)
        
#     #         if vision_T_current_hand is None:
#     #             self._robot.logger.info('Could not obtain vision_T_current_hand transform')
#     #             return False
#     #         target_rotation_vision = vision_T_current_hand.rotation


#     #     arm_command = RobotCommandBuilder.arm_pose_command(
#     #         x, y, z, target_rotation_vision.w, target_rotation_vision.x, target_rotation_vision.y, target_rotation_vision.z, VISION_FRAME_NAME, duration
#     #     )

#     #     # Tell the robot's body to follow the arm
#     #     follow_arm_command = RobotCommandBuilder.follow_arm_command()

#     #     # Combine the arm and mobility commands into one synchronized command.
#     #     command = RobotCommandBuilder.build_synchro_command(follow_arm_command, arm_command)

#     #     # Send the request
#     #     move_command_id = self._command_client.robot_command(command)
#     #     self._robot.logger.info('Moving arm to position.')

#     #     return block_until_arm_arrives(self._command_client, move_command_id, duration+2)

#     def set_gripper_open_fraction(self, fraction):
#         gripper_command = RobotCommandBuilder.claw_gripper_open_fraction_command(fraction)

#         command = RobotCommandBuilder.build_synchro_command(gripper_command)


#         cmd_id = self._command_client.robot_command(command)
#         self._robot.logger.info('Moving gripper to position.')

#         time.sleep(2)


#     def pick_up_bucket(self, coordinates):
#         x = coordinates.x
#         y = coordinates.y
#         z = coordinates.z


#         if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.5), math.pi/2, 10):
#             return False
#         self.set_gripper_open_fraction(1.0)
#         if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.2), math.pi/2, 5):
#             return False
#         self.set_gripper_open_fraction(0.0)
#         if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.5), math.pi/2, 5):
#             return False
#         if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.25), math.pi/2, 5):
#             return False
#         self.set_gripper_open_fraction(1.0)
#         if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.5), math.pi/2, 5):
#             return False
#         self.set_gripper_open_fraction(0.0)

#         return True

