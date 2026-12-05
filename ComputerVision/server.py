import math
import socket
import threading
import numpy as np
import uvicorn
from fastapi import FastAPI, Request, HTTPException
import cv2
import time
from threading import Thread

from ComputerVision.box_cross_detector import extract_white_boxes, find_cross_inside_box
from ComputerVision.smoke_function import fuse_and_extract_objects, calculate_occupancy, check_white_box_near_smoke, \
    distance_camera_smoke, command_rotate_toward_smoke, command_traslate_toward_smoke, command_traslate_toward_box, \
    distance_camera_box
from ComputerVision.test3 import in_range_blue
from PathPlanning import WaypointSender
from client_server_command import server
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
        self.count_near_to_box = False
        self.serverRos = server
        self.pid = PID(0.2, 0.0, 0.0, 0.0)
        self.pid_box_x = PID(0.1, 0.0, 0.0, 0.0)
        self.pid_box_z = PID(0.1, 0.0, 0.0, 0.0)
        self.box_mode = False
        self.bottom_mode = False
        self.grab_thread_running = False
        self.grabbed = False
        self.grab_pending = False
        self.vision_already_used = False


    def _register_routes(self):
        self.app.post("/image/ahead")(self.receiveHead)
        self.app.post("/image/bottom")(self.receiveBottom)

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
            if obj["is_smoke"] and not self.box_mode:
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
                #near_box, box_c = check_white_box_near_smoke((cx, cy), white_boxes)
                #print(f"CENTRO X: {cx}, CENTRO Y: {cy}")
                smoke_msg_payload["detected"] = True
                smoke_msg_payload["center_x"] = int(cx)
                smoke_msg_payload["center_y"] = int(cy)
                smoke_msg_payload["coverage"] = float(occupancy)
                smoke_msg_payload["err_x"] = float((cx - (w / 2.0)) / (w / 2.0))
                #smoke_msg_payload["box_nearby"] = bool(near_box)

                cv2.drawContours(vis, [contour], -1, (0, 255, 0), 2)
                cv2.putText(vis, f"Cover: {occupancy:.1f}%", (cx + 10, cy),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 165, 255), 2)

                if self.count_smoke == 3 and smoke_msg_payload["coverage"]>1.4:
                    if not self.vision_already_used:
                        self.serverRos.vision_mode = True
                        self.serverRos.terminate_commands()
                    self.vision_already_used=True
                    if self.serverRos.vision_mode:
                        distance = distance_camera_smoke(int(cx))
                        error = command_rotate_toward_smoke(distance, self.pid, self.serverRos)
                        yaw_degree = math.degrees(self.serverRos.drone_yaw)
                        target = yaw_degree-error
                        self.serverRos.send_unidimensional("rotate", target)
                        if abs(distance) < 15:
                            pos = self.serverRos.drone_pos
                            x, z= command_traslate_toward_smoke(self.serverRos.drone_yaw, pos[0], pos[1])
                            self.serverRos.send_traslate(x, z)
                    self.count_smoke = 0
                #if near_box:
                    #cv2.drawContours(vis, [box_c], -1, (0, 255, 255), 3)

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

        white_boxes = extract_white_boxes(frame, min_area=300)
        target_payload = {
            "box_detected": False,
            "cross_detected": False,
            "err_x_px": 0.0,
            "err_y_px": 0.0,
            "total_err_px": 0.0
        }

        for box in white_boxes:
            target_payload["box_detected"] = True
            cv2.drawContours(vis, [box], -1, (255, 255, 0), 2)

            has_cross, cross_contour = find_cross_inside_box(frame, box)

            if has_cross:
                if not self.serverRos.vision_mode:
                    continue
                self.box_mode = True
                target_payload["cross_detected"] = True
                cv2.drawContours(vis, [cross_contour], -1, (0, 0, 255), 2)

                M = cv2.moments(cross_contour)

                if M["m00"] != 0:
                    cx = int(M["m10"] / M["m00"])
                    cz = int(M["m01"] / M["m00"])

                    distance_x, distance_z, distance = distance_camera_box(cx, cz)

                    yaw_degree = self.serverRos.drone_yaw
                    pos = self.serverRos.drone_pos

                    actual_x = pos[0]
                    actual_z = pos[1]
                    actual_y = pos[2]

                    print(f"ALTEZZA ATTUALE y={actual_y}")
                    print(f"ERRORE: x={distance_x}, z={distance_z}, totale={distance}")

                    x,z=0,0
                    if self.serverRos.vision_mode:
                    # Calcolo della correzione orizzontale
                        x, z = command_traslate_toward_box(
                            self.pid_box_x,
                            self.pid_box_z,
                            distance_x,
                            distance_z,
                            yaw_degree,
                            actual_x,
                            actual_z
                        )

                    # FASE 1: ALLINEAMENTO
                    if not self.bottom_mode:

                        if abs(distance) < 40:
                            self.count_near_to_box += 1
                        else:
                            self.count_near_to_box = 0

                        print(f"COUNTER = {self.count_near_to_box}")

                        if self.count_near_to_box >= 3:
                            self.bottom_mode = True

                            self.pid_box_x.Kp = 0.3
                            self.pid_box_z.Kp = 0.3

                            print("[BOTTOM] INIZIO DISCESA")
                            if self.serverRos.vision_mode:
                                self.serverRos.send_traslate(x, z, 7.0)

                            self.count_near_to_box = 0

                        else:
                            self.serverRos.send_traslate(x, z, 0.0)

                    # FASE 2: DISCESA E AGGANCIO
                    else:

                        # Mantieni SEMPRE la quota obiettivo a 7 metri
                        if self.serverRos.vision_mode:
                            self.serverRos.send_traslate(x, z, 7.0)

                        # Prova ad agganciare quando è sufficientemente vicino
                        if abs(distance) < 25 and actual_y < 8 and self.serverRos.vision_mode:
                            self.grab_box()

                    # FASE 3: RISALITA
                    if self.grabbed and self.bottom_mode and self.serverRos.vision_mode:
                        print("[BOTTOM] BOX AGGANCIATO! RISALITA")

                        self.serverRos.send_unidimensional("altitude", 15)
                        self.serverRos.vision_mode = False
                        self.bottom_mode = False
                        self.grabbed = False
                        self.count_near_to_box = 0

            else:
                self.box_mode = False


        cv2.putText(vis, "CAM BOTTOM", (15, h - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow("Stream Camera Bottom", vis)
        cv2.waitKey(1)

        return {"status": "ok"}

    def grab_worker(self):
        while self.grab_pending and not self.grabbed:
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as client:
                    client.settimeout(0.5)
                    client.connect(("127.0.0.1", 5555))
                    client.sendall(b"GRAB\n")

                    response = client.recv(1024).decode().strip()

                    if response == "OK":
                        self.grabbed = True
                        self.grab_pending = False
                        print("[PYTHON] BOX AGGANCIATO!")
                        break

            except (socket.error, socket.timeout):
                pass

            time.sleep(0.2)

        self.grab_thread_running = False

    def grab_box(self):
        if self.grabbed or self.grab_thread_running:
            return

        self.grab_pending = True
        self.grab_thread_running = True

        threading.Thread(
            target=self.grab_worker,
            daemon=True
        ).start()

    def run(self):
        uvicorn.run(
            self.app,
            host=self.host,
            port=self.port
        )


