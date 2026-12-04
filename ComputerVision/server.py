import math

import numpy as np
import uvicorn
from fastapi import FastAPI, Request, HTTPException
import cv2
import time
from threading import Thread

from ComputerVision.box_cross_detector import extract_white_boxes
from ComputerVision.smoke_function import fuse_and_extract_objects, calculate_occupancy, check_white_box_near_smoke, \
    distance_camera_smoke, command_rotate_toward_smoke, command_traslate_toward_smoke
from ComputerVision.test3 import in_range_blue
from PathPlanning import WaypointSender
from control_lib.pid import PID

last_process_time_ahead = 0.0
last_process_time_bottom = 0.0
PROCESS_INTERVAL = 0.05  # 0.1 secondi = 10 frame al secondo

class VisionServer(Thread):

    def __init__(self, server:WaypointSender.WaypointSender, host="0.0.0.0", port=8000):
        super().__init__()
        self.host = host
        self.port = port
        self.app = FastAPI()
        self._register_routes()
        self.count_smoke = 0
        self.serverRos = server
        self.pid = PID(0.3, 0.0, 0.0, 0.0)


    def _register_routes(self):
        self.app.post("/image/ahead")(self.receiveHead)
        #self.app.post("/image/bottom")(self.receiveBottom)

    def decode_image(self, raw_bytes: bytes):
        if not raw_bytes:
            return None
        arr = np.frombuffer(raw_bytes, dtype=np.uint8)
        return cv2.imdecode(arr, cv2.IMREAD_COLOR)

    async def receiveHead(self, request: Request):
        global last_process_time_ahead
        now = time.time()

        # SE È PASSATO TROPPO POCO TEMPO, IGNORA IL FRAME E RISPONDI SUBITO
        if now - last_process_time_ahead < PROCESS_INTERVAL:
            return {"status": "skipped"}

        last_process_time_ahead = now

        # --- INIZIO ELABORAZIONE ORIGINALE ---
        data = await request.body()
        frame = self.decode_image(data)
        if frame is None:
            raise HTTPException(status_code=400, detail="Frame non decodificabile")
        h, w, _ = frame.shape
        vis = frame.copy()

        blue_mask = in_range_blue(frame)
        objects = fuse_and_extract_objects(blue_mask, min_area=2000)
        white_boxes = extract_white_boxes(frame, min_area=1500)

        smoke_msg_payload = {
            "detected": False,
            "center_x": 0,
            "center_y": 0,
            "coverage": 0.0,
            "err_x": 0.0,
            "box_nearby": False
        }

        for obj in objects:
            if obj["is_smoke"]:
                self.count_smoke += 1
                cx, cy = obj["center"]

                # Disegna il centro dell'oggetto
                cv2.circle(vis, (int(cx), int(cy)), 6, (0, 0, 255), -1)

                # Mostra le coordinate accanto al centro
                cv2.putText(
                    vis,
                    f"X: {int(cx)} Y: {int(cy)}",
                    (int(cx) + 10, int(cy) - 10),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.6,
                    (0, 0, 255),
                    2
                )
                contour = obj["contour"]
                occupancy = calculate_occupancy([contour], w, h)
                near_box, box_c = check_white_box_near_smoke((cx, cy), white_boxes)
                #print(f"CENTRO X: {cx}, CENTRO Y: {cy}")
                smoke_msg_payload["detected"] = True
                smoke_msg_payload["center_x"] = int(cx)
                smoke_msg_payload["center_y"] = int(cy)
                smoke_msg_payload["coverage"] = float(occupancy)
                smoke_msg_payload["err_x"] = float((cx - (w / 2.0)) / (w / 2.0))
                smoke_msg_payload["box_nearby"] = bool(near_box)

                cv2.drawContours(vis, [contour], -1, (0, 255, 0), 2)
                cv2.putText(vis, f"Cover: {occupancy:.1f}%", (cx + 10, cy),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)

                if self.count_smoke == 5:
                    self.serverRos.vision_mode = True
                    distance = distance_camera_smoke(int(cx))
                    error = command_rotate_toward_smoke(distance, self.pid, self.serverRos)
                    yaw_degree = math.degrees(self.serverRos.drone_yaw)
                    target = yaw_degree-error
                    self.serverRos.send_unidimensional("rotate", target)
                    if abs(distance) < 10:
                        pos = self.serverRos.drone_pos
                        x, z= command_traslate_toward_smoke(self.serverRos.drone_yaw, pos[0], pos[1])
                        self.serverRos.send_traslate(x, z)
                    self.count_smoke = 0
                if near_box:
                    cv2.drawContours(vis, [box_c], -1, (0, 255, 255), 3)

                break
            else:
                self.count_smoke = 0


        cv2.putText(vis, "CAM AHEAD", (15, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        cv2.imshow("Stream Camera Ahead", vis)
        cv2.waitKey(1)

        return {"status": "ok"}

    async def receiveBottom(self, request: Request):
        global last_process_time_bottom
        now = time.time()

        # SE È PASSATO TROPPO POCO TEMPO, IGNORA IL FRAME
        if now - last_process_time_bottom < PROCESS_INTERVAL:
            return {"status": "skipped"}

        last_process_time_bottom = now

        # --- INIZIO ELABORAZIONE ORIGINALE ---
        data = await request.body()
        frame = self.decode_image(data)
        if frame is None:
            raise HTTPException(status_code=400, detail="Frame non decodificabile")

        h, w, _ = frame.shape
        vis = frame.copy()

        cv2.putText(vis, "CAM BOTTOM", (15, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow("Stream Camera Bottom", vis)
        cv2.waitKey(1)

        return {"status": "ok"}

    def run(self):
        uvicorn.run(
            self.app,
            host=self.host,
            port=self.port
        )


