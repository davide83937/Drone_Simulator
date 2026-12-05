
import os

# --- CONFIGURAZIONE AMBIENTE ROS 2 WINDOWS ---
extra_dll_dirs = [
    r"C:\Users\david\OneDrive\Desktop\ros2-windows\install\custom_interfaces\bin",
    r"C:\Users\david\OneDrive\Desktop\ros2-windows\bin",
    r"C:\Users\david\OneDrive\Desktop\ros2-windows\.pixi\envs\default\bin",
    r"C:\Users\david\OneDrive\Desktop\ros2-windows\.pixi\envs\default\Library\bin",
]

DLL_HANDLES = []

for directory in extra_dll_dirs:
    if os.path.isdir(directory):
        DLL_HANDLES.append(os.add_dll_directory(directory))
        os.environ["PATH"] = directory + os.pathsep + os.environ.get("PATH", "")

prefix_path = (
    r"C:\Users\david\OneDrive\Desktop\ros2-windows\install\custom_interfaces;"
    r"C:\Users\david\OneDrive\Desktop\ros2-windows"
)
os.environ["AMENT_PREFIX_PATH"] = prefix_path




import numpy as np

from rclpy.callback_groups import ReentrantCallbackGroup
from geometry_msgs.msg import Vector3
from rclpy.action import ActionClient
from rclpy.node import Node

from PathPlanning.PantoPlanning import PantoPlanning, Command
from custom_interfaces.action import TraslateCommand
from custom_interfaces.action import StopCommand
from custom_interfaces.action import UnidimensionalCommand



class WaypointSender(Node):

    def __init__(self, panto_planning: PantoPlanning):
        super().__init__('waypoint_sender')

        self.cb_group = ReentrantCallbackGroup()

        self._action_traslate_client = ActionClient(
            self, TraslateCommand, 'traslate',
            callback_group=self.cb_group
        )

        self._action_stop_client = ActionClient(
            self, StopCommand, 'stop',
            callback_group=self.cb_group
        )

        self._action_unidimensional_client = ActionClient(
            self, UnidimensionalCommand, 'uni',
            callback_group=self.cb_group
        )

        self.create_subscription(Vector3, 'drone_position', self.pos_callback, 10)
        self.create_subscription(Vector3, 'drone_rotation', self.rot_callback, 10)

        self.panto_planning = panto_planning

        self.index = 0
        self.index_traslate = 0
        self.action_index = 0

        self.drone_pos = np.array([0, 0, 0])
        self.drone_yaw = 0
        self.vision_mode = False

    def pos_callback(self, msg):
        self.drone_pos = np.array([msg.x, msg.y, msg.z])

    def rot_callback(self, msg):
        self.drone_yaw = np.radians(msg.z)
        #print(f"YAW RAD: {self.drone_yaw}")
        #print(f"YAW DEG: {np.degrees(self.drone_yaw)}")

    def get_pos(self):
        return self.drone_pos

    def get_yaw(self):
        return self.drone_yaw

    def send_traslate(self, x, z , y=0.0):
        self._action_traslate_client.wait_for_server()
        print(f"ALTEZZA INVIATA: y={y}")
        goal_msg = TraslateCommand.Goal()
        goal_msg.target_position = Vector3(
            x=float(x),
            y=y,
            z=float(z)
        )

        print(f"Sending traslate command: x={x}, z={z}")

        send_goal_future = self._action_traslate_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._on_goal_accepted)

    def send_stop(self):
        self._action_stop_client.wait_for_server()
        print(f"Sending stop command")
        goal_msg = StopCommand.Goal()
        goal_msg.emergency_stop = True
        goal_msg.reason = ""

        send_goal_future = self._action_stop_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._on_stop_accepted)

    def _on_stop_accepted(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            print("Goal rifiutato dal server!")
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_handle_stop)

    def send_unidimensional(self, command_type, num):
        self._action_unidimensional_client.wait_for_server()

        goal_msg = UnidimensionalCommand.Goal()

        if command_type == "rotate":
            goal_msg.axis_type = UnidimensionalCommand.Goal.AXIS_ROTATION

        elif command_type == "altitude":
            goal_msg.axis_type = UnidimensionalCommand.Goal.AXIS_ALTITUDE

        else:
            raise ValueError(f"Tipo di comando sconosciuto: {command_type}")

        goal_msg.target_value = int(round(num))

        print(f"Sending {command_type} command: {num}")

        send_goal_future = self._action_unidimensional_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._on_goal_accepted)

    def _on_goal_accepted(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            print("Goal rifiutato dal server!")
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.on_waypoint_traslate_completed)

    def on_waypoint_traslate_completed(self, future):
        self.action_index += 1
        self.send_next_waypoint()

    def on_waypoint_unidimensional_completed(self):
        pass

    def on_handle_stop(self, future):
        pos = [
            self.drone_pos[0],
            self.drone_pos[2],
            self.drone_pos[1]
        ]

        print(f"posX={pos[0]}, posY={pos[1]}, posZ={pos[2]}")

        self.panto_planning.process_recalculating(self.index, pos)
        self.send_next_waypoint()


    def terminate_commands(self):
        self.index = len(self.panto_planning.list_commands)

    def send_next_waypoint(self):
        if not self.vision_mode:
            commands = self.panto_planning.list_commands

            if self.index >= len(commands):
                print("[DEBUG] Tutti i comandi completati")
                return

            command: Command = commands[self.index]

            # Operazione 0: rotazione
            if self.action_index == 0:
                if command.angle is not None:
                    self.send_unidimensional("rotate", command.angle)
                    return

                self.action_index += 1

            # Operazione 1: quota
            if self.action_index == 1:
                if command.altitude is not None:
                    self.send_unidimensional("altitude", command.altitude)
                    return

                self.action_index += 1

            # Operazione 2: traslazione
            if self.action_index == 2:
                if command.vertex is not None:
                    self.send_traslate(
                        command.vertex.x,
                        command.vertex.z
                    )
                    return

                self.action_index += 1

            # Comando terminato: passa al successivo
            self.index += 1
            self.action_index = 0

            self.send_next_waypoint()

    def cylinder_found(self, cylinder):
        detected = self.panto_planning.cylinder_found(cylinder)
        if detected:
            self.send_stop()

    def increment_index(self):
        self.index += 1

    def decrement_index(self):
        self.index -= 1

    def increment_index_traslate(self):
        self.index_traslate += 1
