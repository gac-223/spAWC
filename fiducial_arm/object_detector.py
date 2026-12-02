import math
import cv2
import numpy as np
from google.protobuf import wrappers_pb2

import bosdyn.client.frame_helpers
from bosdyn.api import image_pb2, network_compute_bridge_pb2
from bosdyn.client.frame_helpers import VISION_FRAME_NAME, get_a_tform_b
from bosdyn.client.network_compute_bridge_client import ExternalServerError


IMAGE_SOURCES = [
    'frontleft_fisheye_image', 'frontright_fisheye_image',
    'left_fisheye_image', 'right_fisheye_image', 'back_fisheye_image'
]

class ObjectDetector():

    def __init__(self, network_compute_client, server, model, min_confidence, label):
        self._network_compute_client = network_compute_client
        self._server = server
        self._model = model
        self._min_confidence = min_confidence
        self._label = label


    def get_obj_and_img(self):
        for source in IMAGE_SOURCES:

            # set the image source for the network compute request
            image_source_and_service = network_compute_bridge_pb2.ImageSourceAndService(image_source=source)

            # input data for a network compute request includes
                # the image_source
                # the computer viwion model
                # the minimum confidence
                # standardize the image rotation
            input_data = network_compute_bridge_pb2.NetworkComputeInputData(
                image_source_and_service=image_source_and_service,
                model_name=self._model,
                min_confidence=self._min_confidence,
                rotate_image=network_compute_bridge_pb2.NetworkComputeInputData.ROTATE_IMAGE_ALIGN_HORIZONTAL
            )

            # server data
                # service name so we know where to send the request
            server_data = network_compute_bridge_pb2.NetworkComputeServerConfiguration(service_name=self._server)

            # creating the actual request
            # network compute requests are used for sending image and sensor data to an external server
            process_img_req = network_compute_bridge_pb2.NetworkComputeRequest(input_data=input_data, server_config=server_data)

            try:
                resp = self._network_compute_client.network_compute_bridge_command(process_img_req)
            except ExternalServerError:
                # This sometimes happens if the NCB is unreachable due to intermittent wifi failures.
                print('Error connecting to network compute bridge. This may be temporary.')
                return None, None, None

            best_obj = None
            highest_confidence = 0.0
            best_vision_tform_obj = None

            img = self.get_bounding_box_image(resp)
            image_full = resp.image_response

            # show the image
            cv2.imshow("Fetch", img)
            cv2.waitKey(15)

            if len(resp.object_in_image) > 0:

                # go through each detected object in the image
                for obj in resp.object_in_image:

                    # get the object label in the image
                    obj_label = obj.name.split('_label_')[-1]

                    # if the object label is not the desired label we want then skip it
                    if obj_label != self._label:
                        continue

                    # now get the confidence score for the object
                    conf_msg = wrappers_pb2.FloatValue()
                    obj.additional_properties.unpack(conf_msg)
                    conf = conf_msg.value

                    try:
                        # get the object in relation to the vision frame from the object and the specific detected camera frame
                        vision_tform_obj = get_a_tform_b(obj.transforms_snapshot,
                                                         VISION_FRAME_NAME,
                                                         obj.image_properties.frame_name_image_coordinates)
                    except bosdyn.client.frame_helpers.ValidateFrameTreeError:
                        vision_tform_obj = None

                    if conf > highest_confidence and vision_tform_obj is not None:
                        highest_confidence = conf
                        best_obj = obj
                        best_vision_tform_obj = vision_tform_obj
            if best_obj is not None:
                return best_obj, image_full, best_vision_tform_obj

        return None, None, None

    def get_bounding_box_image(self, response):
        dtype = np.uint8
        img = np.fromstring(response.image_response.shot.image.data, dtype=dtype)
        if response.image_response.shot.image.format == image_pb2.Image.FORMAT_RAW:
            img = img.reshape(response.image_response.shot.image.rows,
                            response.image_response.shot.image.cols)
        else:
            img = cv2.imdecode(img, -1)

        # Convert to BGR so we can draw colors
        img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)

        # Draw bounding boxes in the image for all the detections.
        for obj in response.object_in_image:
            conf_msg = wrappers_pb2.FloatValue()
            obj.additional_properties.Unpack(conf_msg)
            confidence = conf_msg.value

            polygon = []
            min_x = float('inf')
            min_y = float('inf')
            for v in obj.image_properties.coordinates.vertexes:
                polygon.append([v.x, v.y])
                min_x = min(min_x, v.x)
                min_y = min(min_y, v.y)

            polygon = np.array(polygon, np.int32)
            polygon = polygon.reshape((-1, 1, 2))
            cv2.polylines(img, [polygon], True, (0, 255, 0), 2)

            caption = "{} {:.3f}".format(obj.name, confidence)
            cv2.putText(img, caption, (int(min_x), int(min_y)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        return img

    def find_center_px(self, polygon):
        min_x = math.inf
        min_y = math.inf
        max_x = -math.inf
        max_y = -math.inf
        for vert in polygon.vertexes:
            if vert.x < min_x:
                min_x = vert.x
            if vert.y < min_y:
                min_y = vert.y
            if vert.x > max_x:
                max_x = vert.x
            if vert.y > max_y:
                max_y = vert.y
        x = math.fabs(max_x - min_x) / 2.0 + min_x
        y = math.fabs(max_y - min_y) / 2.0 + min_y
        return (x, y)



