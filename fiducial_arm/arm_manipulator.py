import math
import time
from bosdyn.api import (
    arm_command_pb2,
    geometry_pb2,
    robot_command_pb2,
    synchronized_command_pb2,
)
from bosdyn.api.spot import robot_command_pb2 as spot_command_pb2
from bosdyn.client.frame_helpers import (
    GRAV_ALIGNED_BODY_FRAME_NAME,
    HAND_FRAME_NAME,
    VISION_FRAME_NAME,
    get_a_tform_b,
)
from bosdyn.client.math_helpers import Quat, SE3Pose
from bosdyn.client.robot_command import (
    RobotCommandBuilder,
    block_until_arm_arrives,
    blocking_stand,
)
# a class to manipulate the arm to move with respect to the body's coordinate frame
class ArmManipulator():

    def __init__(self, robot, robot_command_client, robot_state_client, max_x_vel, max_y_vel, max_ang_vel):
        self._robot = robot
        self._command_client = robot_command_client
        self._robot_state_client = robot_state_client
        self._max_x_vel = max_x_vel
        self._max_y_vel = max_y_vel
        self._max_ang_vel = max_ang_vel

    def pick_up_payload_place_on_back(self, coordinates):
        if not self.pick_up_payload(coordinates):
            return False
        self.place_payload_on_back()
        return True




    def place_payload_on_back(self):

        carry_cmd = RobotCommandBuilder.arm_carry_command()
        self._command_client.robot_command(carry_cmd)
        time.sleep(3)

        blocking_stand(self._command_client, timeout_sec=10)

        self.manipulate_arm_joints_force_gripper_down(sh1=-math.pi/2, duration=7)
        self.manipulate_arm_joints_force_gripper_down(sh0=math.pi, duration=7)
        self.manipulate_arm_joints(sh1=-1.6979, el0=2.1507,wr0=0.8857, wr1=-0.12837, duration=7)

        self.set_gripper_open_fraction(1.0)

        self.manipulate_arm_joints_force_gripper_down(sh1=-1.700656,el0=1.6732066, duration=7)
        self.manipulate_arm_joints_force_gripper_down(sh0=0, duration=13)


        self.set_gripper_open_fraction(0.0)

        carry_cmd = RobotCommandBuilder.arm_carry_command()
        self._command_client.robot_command(carry_cmd)

        stow_cmd = RobotCommandBuilder.arm_stow_command()
        self._command_client.robot_command(stow_cmd)

        time.sleep(3)


    def remove_payload_off_back(self):

        carry_cmd = RobotCommandBuilder.arm_carry_command()
        self._command_client.robot_command(carry_cmd)
        time.sleep(3)

        blocking_stand(self._command_client, timeout_sec=10)

        self.manipulate_arm_joints_force_gripper_down(sh1=-math.pi/2, duration=7)
        self.manipulate_arm_joints_force_gripper_down(sh0=math.pi, duration=7)

        self.set_gripper_open_fraction(1.0)

        self.manipulate_arm_joints(sh1=-1.6979, el0=2.1507,wr0=1.2, wr1=-0.12837, duration=7)

        self.set_gripper_open_fraction(0.0)

        self.manipulate_arm_joints_force_gripper_down(sh1=-1.700656,el0=1.6732066, duration=7)
        self.manipulate_arm_joints_force_gripper_down(sh0=0, duration=7)

        carry_cmd = RobotCommandBuilder.arm_carry_command()
        self._command_client.robot_command(carry_cmd)
        time.sleep(3)

    def dump_bucket(self):
        self.remove_payload_off_back()

        blocking_stand(self._command_client, timeout_sec=10)

        self.manipulate_arm_joints(sh0=-0.029, sh1=-1.24, el0=0.74, el1=0.007, wr0=1.80, wr1=0.001)
        self.manipulate_arm_joints(sh0=0.80, sh1=-1.08, el0=0.62, el1=-0.65, wr0=1.74, wr1=-0.01)
        self.manipulate_arm_joints(sh0=1.15, sh1=-0.92, el0=0.60, el1=-1.75, wr0=1.76, wr1=0.04)
        self.manipulate_arm_joints(sh0=1.28, sh1=-0.72, el0=0.65, el1=-2.50, wr0=1.80, wr1=0.03)
        self.manipulate_arm_joints(sh0=1.22, sh1=-0.68, el0=0.65, el1=-2.785, wr0=1.80, wr1=0.02)
        self.manipulate_arm_joints(sh0=1.05, sh1=-1.08, el0=0.62, el1=0.20, wr0=1.74, wr1=-0.03, duration=8)
        self.manipulate_arm_joints(sh0=-0.068, sh1=-1.08, el0=0.62, el1=0.21, wr0=1.74, wr1=-0.03)

        self.place_payload_on_back()

        self.set_gripper_open_fraction(0.0)

        carry_cmd = RobotCommandBuilder.arm_carry_command()
        self._command_client.robot_command(carry_cmd)

        stow_cmd = RobotCommandBuilder.arm_stow_command()
        self._command_client.robot_command(stow_cmd)


    def manipulate_arm_joints_force_gripper_down(self, sh0=None, sh1=None, el0=None, duration = 7):
        robot_state = self._robot_state_client.get_robot_state()
        current_joint_states = {joint_state.name: joint_state.position.value for joint_state in robot_state.kinematic_state.joint_states}

        target_position = arm_command_pb2.ArmJointPosition()

        target_position.sh0.value = sh0 if sh0 is not None else current_joint_states["arm0.sh0"]
        target_position.sh1.value = sh1 if sh1 is not None else current_joint_states["arm0.sh1"]
        target_position.el1.value = 0


        target_position.wr1.value = current_joint_states["arm0.wr1"]

        # if elbow pitch is not specified, set it to be opposite of shoulder pitch
        target_position.el0.value = el0 if el0 is not None else -1 * target_position.sh1.value

        # calculate wrist pitch
        target_position.wr0.value = math.pi/2 - target_position.sh1.value - target_position.el0.value

        point = arm_command_pb2.ArmJointTrajectoryPoint(position=target_position)

        arm_joint_traj = arm_command_pb2.ArmJointTrajectory(points=[point])

        arm_joint_traj.maximum_velocity.value = 0.5
        arm_joint_traj.maximum_acceleration.value = 0.5


        joint_move_command = arm_command_pb2.ArmJointMoveCommand.Request(trajectory=arm_joint_traj)
        arm_command = arm_command_pb2.ArmCommand.Request(arm_joint_move_command=joint_move_command)
        sync_arm = synchronized_command_pb2.SynchronizedCommand.Request(arm_command=arm_command)
        arm_sync_robot_cmd = robot_command_pb2.RobotCommand(synchronized_command=sync_arm)
        command = RobotCommandBuilder.build_synchro_command(arm_sync_robot_cmd)


        # Send the request
        cmd_id = self._command_client.robot_command(command)
        self._robot.logger.info('Moving arm to position 1.')

        return block_until_arm_arrives(self._command_client, cmd_id, duration)


    def manipulate_arm_joints(self, sh0=None, sh1=None, el0=None, el1=None, wr0=None, wr1=None, duration=5):

        robot_state = self._robot_state_client.get_robot_state()
        current_joint_states = {joint_state.name: joint_state.position.value for joint_state in robot_state.kinematic_state.joint_states}

        target_position = arm_command_pb2.ArmJointPosition()

        target_position.sh0.value = sh0 if sh0 is not None else current_joint_states["arm0.sh0"]
        target_position.sh1.value = sh1 if sh1 is not None else current_joint_states["arm0.sh1"]
        target_position.el0.value = el0 if el0 is not None else current_joint_states["arm0.el0"]
        target_position.el1.value = el1 if el1 is not None else current_joint_states["arm0.el1"]
        target_position.wr0.value = wr0 if wr0 is not None else current_joint_states["arm0.wr0"]
        target_position.wr1.value = wr1 if wr1 is not None else current_joint_states["arm0.wr1"]

        
        point = arm_command_pb2.ArmJointTrajectoryPoint(position=target_position)

        arm_joint_traj = arm_command_pb2.ArmJointTrajectory(points=[point])


        arm_joint_traj.maximum_velocity.value = 0.5
        arm_joint_traj.maximum_acceleration.value = 0.5


        joint_move_command = arm_command_pb2.ArmJointMoveCommand.Request(trajectory=arm_joint_traj)
        arm_command = arm_command_pb2.ArmCommand.Request(arm_joint_move_command=joint_move_command)
        sync_arm = synchronized_command_pb2.SynchronizedCommand.Request(arm_command=arm_command)
        arm_sync_robot_cmd = robot_command_pb2.RobotCommand(synchronized_command=sync_arm)
        command = RobotCommandBuilder.build_synchro_command(arm_sync_robot_cmd)


        # Send the request
        cmd_id = self._command_client.robot_command(command)
        self._robot.logger.info('Moving arm to position')

        return block_until_arm_arrives(self._command_client, cmd_id, duration)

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

        time.sleep(1)

    def pick_up_payload(self, coordinates):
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

        # Query for feedback to determine how long the goto will take.
        # feedback_resp = command_client.robot_command_feedback(cmd_id)
        # robot.logger.info('Feedback for Example 1: single point goto')
        # time_to_goal = print_feedback(feedback_resp, robot.logger)
        # time.sleep(time_to_goal)

    # move arm to a point relative to the gravity aligned body frame

    # def point_wrist_down(self):
    #     wr0 = math.pi/2

    # def 



    # ok so maybe we only care about setting individual joint angles
    # def move_arm_joints(self):
    # def rotate_arm(self):


    # def move_arm_preferred_config(self, coordinates, preferred_joints, duration = 10):
    #     robot_state = self._robot_state_client.get_robot_state()
    #     current_joint_states = {joint_state.name: joint_state.position.value for joint_state in robot_state.kinematic_state.joint_states}

    #     target_position = arm_command_pb2.ArmJointPosition()

    #     target_position.sh0.value = preferred_joints.sh0.value if preferred_joints.sh0 is not None else current_joint_states["arm0.sh0"]
    #     target_position.sh1.value = preferred_joints.sh1.value if preferred_joints.sh1 is not None else current_joint_states["arm0.sh1"]
    #     target_position.el0.value = preferred_joints.el0.value if preferred_joints.el0 is not None else current_joint_states["arm0.el0"]
    #     target_position.el1.value = preferred_joints.el1.value if preferred_joints.el1 is not None else current_joint_states["arm0.el1"]

    #     # ensure wrist rotation is 0
    #     target_position.wr1.value = 0

    #     # if elbow pitch is not specified, set it to be opposite of shoulder pitch
    #     target_position.el0.value = el0 if el0 is not None else -1 * target_position.sh1.value

    #     # calculate wrist pitch
    #     target_position.wr0.value = math.pi/2 - target_position.sh1.value - target_position.el0.value

    #     preferred_joint_angles = arm_command_pb2.ArmJointTrajectoryPoint(position=target_position)

    #     command_request = ArmCartesianCommand.Request(root_frame_name=GRAV_ALIGNED_BODY_FRAME_NAME, pose_trajectory_in_task=coordinates, preferred_joint_angles=preferred_joint_angles)

    #     arm_command = arm_command_pb2.ArmCommand.Request(arm_cartesian_command=command_request)

    #     # send request
    #     cmd_id = self._command_client.robot_command(arm_command)
    #     return block_until_arm_arrives(self._command_client, cmd_id, duration)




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
