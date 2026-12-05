
import threading
import os

import numpy as np

# CONFIGURAZIONE ROS 2 WINDOWS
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

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Vector3

from custom_interfaces.action import TraslateCommand
from custom_interfaces.action import StopCommand
from custom_interfaces.action import UnidimensionalCommand


class MoveAxisClient(Node):

    def __init__(self):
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

        self.index = 0
        self.index_traslate = 0
        self.action_index = 0

        self.drone_pos = np.array([0, 0, 0])
        self.drone_yaw = 0
        self.vision_mode = False

    # TRASLAZIONE
    def send_traslate(self, x, z, y=0.0):

        if not self._action_traslate_client.server_is_ready():
            print("Server traslazione non disponibile!")
            return

        goal_msg = TraslateCommand.Goal()

        goal_msg.target_position = Vector3(
            x=float(x),
            y=float(y),
            z=float(z)
        )

        print(f"Sending traslate command: x={x}, z={z}, y={y}")

        send_goal_future = self._action_traslate_client.send_goal_async(
            goal_msg
        )

        send_goal_future.add_done_callback(self._on_goal_accepted)

    # ROTAZIONE / ALTITUDINE
    def send_unidimensional(self, command_type, num):

        if not self._action_unidimensional_client.server_is_ready():
            print("Server comando unidimensionale non disponibile!")
            return

        goal_msg = UnidimensionalCommand.Goal()

        if command_type == "rotate":
            goal_msg.axis_type = UnidimensionalCommand.Goal.AXIS_ROTATION

        elif command_type == "altitude":
            goal_msg.axis_type = UnidimensionalCommand.Goal.AXIS_ALTITUDE

        else:
            raise ValueError(f"Tipo di comando sconosciuto: {command_type}")

        goal_msg.target_value = int(round(num))

        print(f"Sending {command_type} command: {num}")

        send_goal_future = self._action_unidimensional_client.send_goal_async(
            goal_msg
        )

        send_goal_future.add_done_callback(self._on_goal_accepted)

    # GESTIONE GOAL
    def _on_goal_accepted(self, future):

        goal_handle = future.result()

        if not goal_handle.accepted:
            print("Goal rifiutato dal server!")
            return

        print("Goal accettato dal server!")

        result_future = goal_handle.get_result_async()

        result_future.add_done_callback(
            self.on_waypoint_completed
        )

    def on_waypoint_completed(self, future):

        wrapped_result = future.result()

        print(f"Comando completato. Status: {wrapped_result.status}")

        result = wrapped_result.result

        if hasattr(result, "success"):
            print(f"Success: {result.success}")

        if hasattr(result, "message"):
            print(f"Messaggio: {result.message}")

    # STOP
    def send_stop(self):

        if not self._action_stop_client.server_is_ready():
            print("Server stop non disponibile!")
            return

        goal_msg = StopCommand.Goal()
        goal_msg.emergency_stop = True
        goal_msg.reason = ""

        print("Sending stop command")

        send_goal_future = self._action_stop_client.send_goal_async(
            goal_msg
        )

        send_goal_future.add_done_callback(self._on_goal_accepted)


def input_loop(client):

    while rclpy.ok():

        try:
            print("\n--- COMANDI DRONE ---")
            print("1 - Traslazione")
            print("2 - Rotazione")
            print("3 - Variazione quota")
            print("4 - Stop")

            choice = input("Seleziona comando: ").strip()

            if choice == "1":

                x = float(input("Inserisci x: "))
                y = float(input("Inserisci y: "))
                z = float(input("Inserisci z: "))

                client.send_traslate(x, z, y)

            elif choice == "2":

                angle = float(input("Inserisci angolo di rotazione: "))

                client.send_unidimensional("rotate", angle)

            elif choice == "3":

                altitude = float(input("Inserisci quota: "))

                client.send_unidimensional("altitude", altitude)

            elif choice == "4":

                client.send_stop()

            else:
                print("Comando non valido!")

        except ValueError:
            print("Inserisci valori numerici!")

        except EOFError:
            break


def main(args=None):

    rclpy.init(args=args)

    client = MoveAxisClient()

    input_thread = threading.Thread(
        target=input_loop,
        args=(client,),
        daemon=True
    )

    input_thread.start()

    try:
        rclpy.spin(client)

    except KeyboardInterrupt:
        pass

    finally:
        client.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
