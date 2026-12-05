from __future__ import annotations

import math
from abc import ABC, abstractmethod
import cv2
from ComputerVision.smoke_function import distance_camera_smoke, command_rotate_toward_smoke, \
    command_traslate_toward_smoke, calculate_occupancy, distance_camera_box, command_traslate_toward_box


class State(ABC):
    def __init__(self):
        self._context = None

    @property
    def context(self):
        return self._context

    @context.setter
    def context(self, context) -> None:
        self._context = context

    @abstractmethod
    def run(self, smoke_msg_payload, vis):
        pass


class FollowSmokeState(State):
    _instance = None

    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            cls._instance = super().__new__(cls)
        return cls._instance

    def __init__(self):
        if not hasattr(self, "_initialized"):
            super().__init__()
            self._initialized = True


    def run(self, smoke_msg_payload, vis):
        cx = smoke_msg_payload["center_x"]
        self.context.serverRos.vision_mode = True
        distance = distance_camera_smoke(int(cx))
        error = command_rotate_toward_smoke(distance, self.context.pid, self.context.serverRos)
        yaw_degree = math.degrees(self.context.serverRos.drone_yaw)
        target = yaw_degree - error
        self.context.serverRos.send_unidimensional("rotate", target)
        if abs(distance) < 15:
            pos = self.context.serverRos.drone_pos
            x, z = command_traslate_toward_smoke(self.context.serverRos.drone_yaw, pos[0], pos[1])
            self.context.serverRos.send_traslate(x, z)


class AlignBoxState(State):
    _instance = None

    def __new__(cls, *args, **kwargs):
        if cls._instance is None:
            cls._instance = super().__new__(cls)

        return cls._instance

    def __init__(self):
        if not hasattr(self, "_initialized"):
            super().__init__()
            self.context.box_mode = True
            self._initialized = True


    def run(self, smoke_msg_payload, vis):
        cross_contour = smoke_msg_payload["contours"]
        cv2.drawContours(vis, [cross_contour], -1, (0, 0, 255), 2)
        M = cv2.moments(cross_contour)
        if M["m00"] != 0:
            cx = int(M["m10"] / M["m00"])
            cz = int(M["m01"] / M["m00"])
            distance_x, distance_z, distance = distance_camera_box(cx, cz)
            yaw_degree = self.context.serverRos.drone_yaw
            pos = self.context.serverRos.drone_pos
            actual_x = pos[0]
            actual_z = pos[1]

            if not self.context.bottom_mode:
                x, z = command_traslate_toward_box(
                    self.context.pid_box_x, self.context.pid_box_z,
                    distance_x, distance_z,
                    yaw_degree, actual_x, actual_z
                )

                if abs(distance) < 40:
                    self.context.count_near_to_box += 1
                    print("Conteggio vicino al box:", self.context.count_near_to_box)

