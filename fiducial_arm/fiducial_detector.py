# Copyright (c) 2023 Boston Dynamics, Inc.  All rights reserved.
#
# Downloading, reproducing, distributing or otherwise using the SDK Software
# is subject to the terms and conditions of the Boston Dynamics Software
# Development Kit License (20191101-BDSDK-SL).

""" Detect and follow fiducial tags. """
from bosdyn.api import world_object_pb2
from bosdyn.client.frame_helpers import VISION_FRAME_NAME, get_a_tform_b


HOME_FIDUCIAL_ID = 2


class FiducialDetector():
    "Detect a fiducial with Spot."

    def __init__(self, world_object_client):
        self._world_object_client = world_object_client

    def get_fiducial_position(self, fiducial):
        """Get position of fiducial marker detected by spot cam relative to vision frame"""

        if fiducial is not None:
            vision_tform_fiducial = get_a_tform_b(
                fiducial.transforms_snapshot, VISION_FRAME_NAME,
                fiducial.apriltag_properties.frame_name_fiducial
            )
            if vision_tform_fiducial is not None:
                vision_tform_fiducial = vision_tform_fiducial
            if vision_tform_fiducial is not None:
                fiducial_rt_world = vision_tform_fiducial


                return fiducial_rt_world

        # return None if no fiducial is provided
        return None

    def get_first_fiducial(self):
        """Get first fiducials that Spot detects with its perception system."""
        # Get all fiducial objects (an object of a specific type).
        request_fiducials = [world_object_pb2.WORLD_OBJECT_APRILTAG]
        fiducial_objects = self._world_object_client.list_world_objects(
            object_type=request_fiducials).world_objects

        for i in range(len(fiducial_objects)):
            if fiducial_objects[i].apriltag_properties.tag_id == HOME_FIDUCIAL_ID:
                continue
            return fiducial_objects[i]
        # Return none if no fiducials are found.
        return None

    def get_home_fiducial(self):
        """Get first fiducials that Spot detects with its perception system."""
        # Get all fiducial objects (an object of a specific type).
        request_fiducials = [world_object_pb2.WORLD_OBJECT_APRILTAG]
        fiducial_objects = self._world_object_client.list_world_objects(
            object_type=request_fiducials).world_objects

        for i in range(len(fiducial_objects)):
            if fiducial_objects[i].apriltag_properties.tag_id == HOME_FIDUCIAL_ID:
                return fiducial_objects[i]
        # Return none if no fiducials are found.
        return None


    def get_first_fiducial_and_position(self):
        return self.get_fiducial_position(self.get_first_fiducial())

    def get_home_fiducial_and_position(self):
        return self.get_fiducial_position(self.get_home_fiducial())
