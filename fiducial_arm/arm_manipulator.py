from bosdyn.client.frame_helpers import GRAV_ALIGNED_BODY_FRAME_NAME, HAND_FRAME_NAME, get_a_tform_b
from bosdyn.client.math_helpers import Quat
from bosdyn.client.robot_command import RobotCommandBuilder, block_until_arm_arrives


# a class to manipulate the arm to move with respect to the body's coordinate frame
class ArmManipulator():

    def __init__(self, robot, robot_command_client, robot_state_client):
        self._robot = robot
        self._command_client = robot_command_client
        self._robot_state_client = robot_state_client

    # move arm to a point relative to the gravity aligned body frame
    def move_arm(self, coordinates, radians = None, duration = 10):
        x = coordinates.x
        y = coordinates.y
        z = coordinates.z


        # the radians we are putting in are going to be relative to the gravity aligned body frame
        q = Quat.from_pitch(radians) if radians is not None else None

        # if rotation is not provided, use the current wrist rotation
        if q is None:
            robot_state = self._robot_state_client.get_robot_state()
            body_T_hand = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot, GRAV_ALIGNED_BODY_FRAME_NAME, HAND_FRAME_NAME)
            q = body_T_hand.rot


        arm_command = RobotCommandBuilder.arm_pose_command(
            x, y, z, q.w, q.x, q.y, q.z, GRAV_ALIGNED_BODY_FRAME_NAME, duration
        )


        # Combine the arm and mobility commands into one synchronized command.
        command = RobotCommandBuilder.build_synchro_command(arm_command)

        # Send the request
        move_command_id = self._command_client.robot_command(command)
        self._robot.logger.info('Moving arm to position.')

        return block_until_arm_arrives(self._command_client, move_command_id, duration+2)



        








# class GraspPoint():

#     def __init__(self, robot, command_client, robot_state_client, manipulation_api_client):

#         self._robot = robot
#         self._robot_state_client = robot_state_client
#         self._command_client = command_client
#         self._manipulation_api_client = manipulation_api_client


    

    # move arm to a point relative to the vision frame
    # def move_arm_body_follow(self, coordinates, radians = None, duration = 5):
    #     x = coordinates.x
    #     y = coordinates.y
    #     z = coordinates.z

    #     # Rotation as a quaternion.
    #     # angle down at a 90 degree angle
    #     q = Quat.from_pitch(radians) if radians is not None else None

        
    #     robot_state = self._robot_state_client.get_robot_state()


    #     target_rotation_vision = None
    #     if q is not None:
    #         # must get the vision_frame of the body in order to give a reference as to which coordinate grid to rotate
    #         vision_T_body = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot,
    #                                 VISION_FRAME_NAME, GRAV_ALIGNED_BODY_FRAME_NAME)

    #         if vision_T_body is None:
    #             self._robot.logger.info('Could not obtain vision_T_body transform')
    #             return False

    #         # rotating q degrees relative to the body frame (z = true Z)
    #         target_rotation_vision = vision_T_body.rotation * q
    #     else:
    #         vision_T_current_hand = get_a_tform_b(robot_state.kinematic_state.transforms_snapshot,
    #                                 VISION_FRAME_NAME, HAND_FRAME_NAME)
        
    #         if vision_T_current_hand is None:
    #             self._robot.logger.info('Could not obtain vision_T_current_hand transform')
    #             return False
    #         target_rotation_vision = vision_T_current_hand.rotation


    #     arm_command = RobotCommandBuilder.arm_pose_command(
    #         x, y, z, target_rotation_vision.w, target_rotation_vision.x, target_rotation_vision.y, target_rotation_vision.z, VISION_FRAME_NAME, duration
    #     )

    #     # Tell the robot's body to follow the arm
    #     follow_arm_command = RobotCommandBuilder.follow_arm_command()

    #     # Combine the arm and mobility commands into one synchronized command.
    #     command = RobotCommandBuilder.build_synchro_command(follow_arm_command, arm_command)

    #     # Send the request
    #     move_command_id = self._command_client.robot_command(command)
    #     self._robot.logger.info('Moving arm to position.')

    #     return block_until_arm_arrives(self._command_client, move_command_id, duration+2)

    # def set_gripper_open_fraction(self, fraction):
    #     gripper_command = RobotCommandBuilder.claw_gripper_open_fraction_command(fraction)

    #     command = RobotCommandBuilder.build_synchro_command(gripper_command)


    #     cmd_id = self._command_client.robot_command(command)
    #     self._robot.logger.info('Moving gripper to position.')

    #     time.sleep(2)


    # def pick_up_bucket(self, coordinates):
    #     x = coordinates.x
    #     y = coordinates.y
    #     z = coordinates.z


    #     if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.5), math.pi/2, 10):
    #         return False
    #     self.set_gripper_open_fraction(1.0)
    #     if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.2), math.pi/2, 5):
    #         return False
    #     self.set_gripper_open_fraction(0.0)
    #     if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.5), math.pi/2, 5):
    #         return False
    #     if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.25), math.pi/2, 5):
    #         return False
    #     self.set_gripper_open_fraction(1.0)
    #     if not self.move_arm_body_follow(geometry_pb2.Vec3(x=x, y=y, z=z+0.5), math.pi/2, 5):
    #         return False
    #     self.set_gripper_open_fraction(0.0)

    #     return True