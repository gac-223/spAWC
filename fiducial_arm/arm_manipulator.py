import math
import sys
import time
from bosdyn.api import (
    arm_command_pb2,
    geometry_pb2,
    manipulation_api_pb2,
    robot_command_pb2,
    synchronized_command_pb2,
)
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

    def __init__(self, robot, robot_command_client, robot_state_client, object_detector=None, manipulation_api_client=None):
        self._robot = robot
        self._command_client = robot_command_client
        self._robot_state_client = robot_state_client
        self._object_detector = object_detector
        self._manipulation_api_client = manipulation_api_client

    def pick_up_payload_computer_vision(self, obj, image, obj_rt_world):
        center_x, center_y = self._object_detector.find_center_px(obj.image_properties.coordinates)
        grasp = manipulation_api_pb2.PickObjectInImage(
            pixel_xy=geometry_pb2.vec2(x=center_x, y=center_y),
            transforms_snapshot_for_camera=image.shot.transforms_snapshot,
            frame_name_image_sensor=image.shot.frame_name_image_sensor,
            camera_model=image.source.pinhole
        )

        grasp.grasp_params.grasp_palm_to_fingertip = 0.6

        # The axis on the gripper is the x-axis.
        axis_on_gripper_ewrt_gripper = geometry_pb2.Vec3(x=1, y=0, z=0)
    
        # The axis in the vision frame is the negative z-axis
        axis_to_align_with_ewrt_vision = geometry_pb2.Vec3(x=0, y=0, z=-1)
    
        # Add the vector constraint to our proto.
        constraint = grasp.grasp_params.allowable_orientation.add()
        constraint.vector_alignment_with_tolerance.axis_on_gripper_ewrt_gripper.CopyFrom(
            axis_on_gripper_ewrt_gripper)
        constraint.vector_alignment_with_tolerance.axis_to_align_with_ewrt_frame.CopyFrom(
            axis_to_align_with_ewrt_vision)
    
        # We'll take anything within about 15 degrees for top-down or horizontal grasps.
        constraint.vector_alignment_with_tolerance.threshold_radians = 0.25
    
        # Specify the frame we're using.
        grasp.grasp_params.grasp_params_frame_name = VISION_FRAME_NAME

        grasp_request = manipulation_api_pb2.ManipulationApiRequest(pick_object_in_image=grasp)

        cmd_response = self._manipulation_api_client.manipulation_api_command(manipulation_api_request=grasp_request)

        grasp_done = False
        failed = False
        time_start = time.time()
        while not grasp_done:
            feedback_request = manipulation_api_pb2.ManipulationApiFeedbackRequest(
                manipulation_cmd_id=cmd_response.manipulation_cmd_id)

            # Send a request for feedback
            response = self._manipulation_api_client.manipulation_api_feedback_command(
                manipulation_api_feedback_request=feedback_request)

            current_state = response.current_state
            current_time = time.time() - time_start
            print('Current state ({time:.1f} sec): {state}'.format(
                time=current_time,
                state=manipulation_api_pb2.ManipulationFeedbackState.Name(
                    current_state)),
                    end='                \r')
            sys.stdout.flush()

            failed_states = [manipulation_api_pb2.MANIP_STATE_GRASP_FAILED,
                                manipulation_api_pb2.MANIP_STATE_GRASP_PLANNING_NO_SOLUTION,
                                manipulation_api_pb2.MANIP_STATE_GRASP_FAILED_TO_RAYCAST_INTO_MAP,
                                manipulation_api_pb2.MANIP_STATE_GRASP_PLANNING_WAITING_DATA_AT_EDGE]

            failed = current_state in failed_states
            grasp_done = current_state == manipulation_api_pb2.MANIP_STATE_GRASP_SUCCEEDED or failed

            time.sleep(0.1)

        holding_object = not failed

        # Move the arm to a carry position.
        print('')
        print('Grasp finished, search for a person...')
        carry_cmd = RobotCommandBuilder.arm_carry_command()
        self._command_client.robot_command(carry_cmd)

        # Wait for the carry command to finish
        time.sleep(0.75)

        return holding_object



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

        self.manipulate_arm_joints(sh0=-0.029, sh1=-1.16658, el0=0.668, el1=0.006859, wr0=1.819457, wr1=0.001255)
        self.manipulate_arm_joints(sh0=1.1362, sh1=-0.89767, el0=0.58885, el1=0.00568, wr0=1.63, wr1=-0.011865)
        self.manipulate_arm_joints(sh0=1.4107, sh1=-0.752258, el0=0.5797, el1=-1.123083, wr0=1.7225, wr1=0.051456)
        self.manipulate_arm_joints(sh0=1.30518, sh1=-0.46068, el0=0.6066, el1=-2.46359, wr0=1.816825, wr1=0.029131)
        self.manipulate_arm_joints(sh0=1.21696138381958, sh1=-0.4077315330505371, el0= 0.5806689262390137, el1=-2.78663969039917, wr0=1.8167519569396973, wr1=0.01522517204284668)
        self.manipulate_arm_joints(sh0=1.0552222728729248, sh1=-0.8929783701896667, el0=0.5871243476867676, el1=0.20580077171325684, wr0=1.639385461807251, wr1=-0.032373905181884766)
        self.manipulate_arm_joints(sh0=-0.06819725036621094, sh1=-0.8923072218894958, el0=0.5880990028381348, el1=0.2096724510192871, wr0=1.639704942703247, wr1=-0.038117170333862305)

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
