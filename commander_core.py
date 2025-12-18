import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from builtin_interfaces.msg import Duration

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from slam_toolbox.srv import DeserializePoseGraph
from waypoint_manager import WaypointManager
import os


class CommanderCore(Node):
    def __init__(self):
        super().__init__("go2_commander_core")

        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")

        self.get_logger().info("Aguardando servidor de ação do Nav2...")
        self.nav_client.wait_for_server()
        self.get_logger().info("Nav2 action server pronto!")

        self.deserialize_client = self.create_client(
            DeserializePoseGraph, "/slam_toolbox/deserialize_map"
        )

        self.wp = WaypointManager()

        self._lock = threading.RLock()
        self._current_checkpoint = None
        self._pending_goal_msg = None
        self._pending_checkpoint = None
        self._navigating = False
        self._goal_handle = None
        self._result_future = None
        self._hold_enabled = False
        self._last_message = ""

        self.create_timer(0.2, self._nav_tick)

    def load_waypoints(self, filename: str):
        names = self.wp.load(filename)
        with self._lock:
            self._last_message = f"{len(names)} waypoints carregados"
        self.get_logger().info(self._last_message)
        return names

    def load_map(self, map_name: str):
        filename = f"{map_name}.posegraph"

        if not os.path.exists(filename):
            return False, f"Arquivo '{filename}' não encontrado"

        if not self.deserialize_client.wait_for_service(timeout_sec=2.0):
            return False, "Serviço SLAM Toolbox indisponível"

        req = DeserializePoseGraph.Request()
        req.filename = filename
        req.match_type = 1  # exact match

        future = self.deserialize_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

        if not future.result():
            return False, "Falha ao carregar o mapa"

        with self._lock:
            self._last_message = f"Mapa '{map_name}' carregado com sucesso"

        return True, self._last_message

    def _pose_from_payload(self, payload) -> PoseStamped:
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = float(payload["position_x"])
        pose.pose.position.y = float(payload["position_y"])
        pose.pose.position.z = float(payload.get("position_z", 0.0))

        pose.pose.orientation.x = float(payload.get("orientation_x", 0.0))
        pose.pose.orientation.y = float(payload.get("orientation_y", 0.0))
        pose.pose.orientation.z = float(payload.get("orientation_z", 0.0))
        pose.pose.orientation.w = float(payload["orientation_w"])

        return pose

    def _start_nav_goal(self, pose: PoseStamped, name: str):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose

        send_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self._feedback_cb
        )

        send_future.add_done_callback(self._goal_response_cb)
        self._pending_goal_msg = None
        self._pending_checkpoint = None

        self.get_logger().info(f"Enviado goal → {name}")

    def _goal_response_cb(self, future):
        """Callback: quando Nav2 aceita ou rejeita o goal"""
        with self._lock:
            self._goal_handle = future.result()

            if not self._goal_handle.accepted:
                self._navigating = False
                self._last_message = f"Navegação rejeitada pelo Nav2 ({self._current_checkpoint})"
                self.get_logger().error(self._last_message)
                return

            self.get_logger().info("Goal aceito pelo Nav2")

            self._result_future = self._goal_handle.get_result_async()
            self._result_future.add_done_callback(self._nav_result_cb)

    def _feedback_cb(self, feedback_msg):
        # Você pode processar progresso aqui se desejar
        pass

    def _nav_result_cb(self, future):
        """Callback quando o Nav2 termina a navegação"""
        with self._lock:
            result = future.result().result

            if result == None:
                self._last_message = "Erro ao obter resultado"
                self.get_logger().error(self._last_message)
                self._navigating = False
                return

            status = future.result().status

            if status == 4:   # STATUS_SUCCEEDED
                self._last_message = f"Chegou em {self._current_checkpoint}"
                self.get_logger().info(self._last_message)

            elif status == 5:  # STATUS_ABORTED
                self._last_message = f"Navegação falhou ({self._current_checkpoint})"
                self.get_logger().error(self._last_message)

            elif status == 6:  # STATUS_CANCELED
                self._last_message = f"Navegação cancelada ({self._current_checkpoint})"
                self.get_logger().warn(self._last_message)

            self._navigating = False

    # =============================================================
    # TIMER: controle automático
    # =============================================================
    def _nav_tick(self):
        with self._lock:

            # iniciar goal pendente
            if self._pending_goal_msg is not None:
                self._start_nav_goal(
                    self._pending_goal_msg,
                    self._pending_checkpoint
                )
                return

    # =============================================================
    # PUBLIC API — igual ao seu SimpleCommander, mas usando Nav2
    # =============================================================
    def start_checkpoint(self, name: str):
        with self._lock:
            if self._hold_enabled:
                return False, "Hold enabled"

            if name not in self.wp.names:
                return False, f"Checkpoint '{name}' não encontrado"

            if self._navigating:
                return False, "Já está navegando"

            payload = self.wp.get(name)
            pose = self._pose_from_payload(payload)

            self._pending_goal_msg = pose
            self._pending_checkpoint = name
            self._current_checkpoint = name
            self._navigating = True

            self._last_message = f"Iniciando navegação → {name}"
            return True, self._last_message

    def start_next(self):
        with self._lock:
            if self._hold_enabled:
                return False, "Hold enabled"
            if self.wp.count() == 0:
                return False, "Nenhum waypoint carregado"

            if self._current_checkpoint in self.wp.names:
                idx = self.wp.names.index(self._current_checkpoint) + 1
            else:
                idx = 0

            if idx >= len(self.wp.names):
                return False, "Não há próximo waypoint"

            name = self.wp.names[idx]

        return self.start_checkpoint(name)

    # ---------------------------------------------------------
    # CANCELAR / PAUSAR / RESUMIR
    # ---------------------------------------------------------
    def pause(self):
        with self._lock:
            if not self._navigating:
                return False, "Não está navegando"

            if self._goal_handle:
                self._goal_handle.cancel_goal_async()

            self._navigating = False
            self._last_message = "Pausado"
            return True, "Paused"

    def cancel(self):
        with self._lock:
            if not self._navigating:
                return False, "Não está navegando"
            if self._goal_handle:
                self._goal_handle.cancel_goal_async()
            self._navigating = False
            self._last_message = "Cancelado"
            return True, "Canceled"

    def resume(self):
        with self._lock:
            if self._hold_enabled:
                return False, "Hold enabled"
            if self._navigating:
                return False, "Já está navegando"
            if not self._current_checkpoint:
                return False, "Nenhum checkpoint para retomar"

        return self.start_checkpoint(self._current_checkpoint)

    def set_hold(self, enabled: bool):
        with self._lock:
            self._hold_enabled = enabled

            if enabled and self._navigating:
                if self._goal_handle:
                    self._goal_handle.cancel_goal_async()
                self._navigating = False
                self._last_message = "Hold ON → navegação parada"
                return True, self._last_message

            self._last_message = f"Hold set to {enabled}"
            return True, self._last_message

    def status(self) -> dict:
        with self._lock:
            return {
                "current_checkpoint": self._current_checkpoint or "",
                "navigating": self._navigating,
                "hold_enabled": self._hold_enabled,
                "last_message": self._last_message,
                "waypoints_count": self.wp.count(),
            }
    def reset_counter(self):
        with self._lock:
            self._current_checkpoint = None
            self._current_index = 0
            return True, "Checkpoint counter reset to 0."

