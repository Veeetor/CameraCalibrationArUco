import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Bool
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from cv2 import aruco
import matplotlib.pyplot as plt
import numpy as np
from pymavlink import mavutil
import time
from datetime import datetime
from pathlib import Path


class ArUcoAndAvoidance(Node):

    def __init__(self):
        super().__init__('aruco_avoidance_node')

        # ----- Parâmetros da Câmera (mesmos de config_camera) -----
        self.IMAGE_WIDTH = 848
        self.IMAGE_HEIGHT = 480
        self.camera_matrix = np.array([[500.0, 0, self.IMAGE_WIDTH/2],
                                       [0, 500.0, self.IMAGE_HEIGHT/2],
                                       [0, 0, 1]], dtype=np.float32)
        self.DEPTH_SAMPLE_MODE = 'median'
        self.SHOW_WINDOW = False  # ajuste se quiser janelas

        # ----- Conexão MAVLink (mantida igual) -----
        self.get_logger().info("Conectando ao drone...")
        self.master = mavutil.mavlink_connection('udp:127.0.0.1:14550')
        self.master.wait_heartbeat()
        self.get_logger().info("Conectado!")

        self.bridge = CvBridge()

        # ----- Parâmetros de avoidance -----
        self.threshold = 1.0          # 1 metro
        self.last_command_time = 0
        self.left_distance = float('inf')
        self.center_distance = float('inf')
        self.right_distance = float('inf')
        self.last_depth_image = None

        # ----- Variáveis do ArUco (inspirado no config_camera) -----
        self.last_tvec = None
        self.last_detection_time = None
        self.rgb_count = 0
        self.depth_count = 0
        self.pose_times = []
        self.pose_ids = []
        self.pose_x = []
        self.pose_y = []
        self.pose_z = []
        self.landing_in_progress = False
        self.landing_requested = False
        self.graph_saved = False
        self.consecutive_aruco_frames = 0
        self.aruco_frame_threshold = 3
        self.min_aruco_distance_m = 0.2
        self.max_aruco_distance_m = 20.0
        self.aruco_stable_id = None
        self.aruco_last_depth = None
        self.aruco_max_depth_variation = 0.5

        # Dicionários ArUco para detectar vários tipos de marcadores
        self.aruco_dictionary_types = [
            aruco.DICT_4X4_50,
            aruco.DICT_4X4_100,
            aruco.DICT_4X4_250,
        ]
        self.aruco_parameters = aruco.DetectorParameters()

        # Publicador do status da detecção
        self.target_pub = self.create_publisher(Bool, '/target_detected', 10)

        # ----- Sistema de logs (idêntico ao config_camera) -----
        self.LOG_FOLDER = "logs"
        self.log_folder_path = Path(__file__).parent.joinpath(self.LOG_FOLDER)
        timestamp_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        try:
            self.log_folder_path.mkdir(parents=True, exist_ok=True)
        except Exception as e:
            self.get_logger().error(f"Não foi possível criar a pasta de logs: {e}")

        self.detection_log = self.log_folder_path.joinpath(f"deteccoes_{timestamp_str}.txt")
        self.debug_log = self.log_folder_path.joinpath(f"debug_deteccoes_{timestamp_str}.txt")
        self.graph_file = self.log_folder_path.joinpath(f"pose_graph_{timestamp_str}.png")
        try:
            self.det_file = open(self.detection_log, "w")
            self.det_file.write("timestamp,frame,aruco_id,cx,cy,z_mm,X_cam_m,Y_cam_m,Z_cam_m\n")
            self.debug_file = open(self.debug_log, "w")
            self.debug_file.write("timestamp,frame,total_aruco_detected,target_ids_found\n")
            self.get_logger().info(f"Arquivos de log criados em {self.log_folder_path}")
        except Exception as e:
            self.get_logger().error(f"Erro ao abrir arquivos de log: {e}")
            self.det_file = self.debug_file = None

        # ----- Subscribers -----
        # Subscriber original de profundidade (matrix)
        self.create_subscription(
            Float32MultiArray,
            '/depth/matrix',
            self.distance_callback,
            10
        )
        # Subscriber de imagem de profundidade processada
        self.create_subscription(
            Image,
            '/depth/image_raw',
            self.image_callback,
            10
        )
        # *** NOVO: Subscriber da imagem RGB ***
        self.create_subscription(
            Image,
            '/color/image_raw',
            self.rgb_callback,
            10
        )

        # Inicia a missão (takeoff, etc.) - igual ao original
        self.init_mission()

    # ================  MISSÃO BÁSICA (takeoff) ================
    def init_mission(self):
        self.set_mode("GUIDED")
        time.sleep(2)
        self.arm()
        time.sleep(2)
        self.takeoff(10)
        time.sleep(5)

    def set_mode(self, mode):
        if mode not in self.master.mode_mapping():
            self.get_logger().error(f"Modo {mode} não existe")
            return
        mode_id = self.master.mode_mapping()[mode]
        self.master.set_mode(mode_id)
        self.get_logger().info(f"Modo alterado para {mode}")

    def arm(self):
        self.get_logger().info("Armando drone...")
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0)
        ack = self.master.recv_match(type='COMMAND_ACK', blocking=True, timeout=5)
        if ack and ack.result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
            self.get_logger().info("Drone armado!")
        else:
            self.get_logger().error("Falha ao armar")

    def takeoff(self, altitude):
        self.get_logger().info("Decolando...")
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, altitude)

    def land(self):
        if self.landing_requested:
            return
        self.landing_requested = True
        self.landing_in_progress = True
        self.get_logger().info("ArUco detectado: iniciando pouso...")
        try:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_NAV_LAND,
                0, 0, 0, 0, 0, 0, 0, 0)
            self.get_logger().info("Comando de pouso enviado!")

            if not self.graph_saved:
                self.save_pose_graph()
                self.graph_saved = True
        except Exception as e:
            self.get_logger().error(f"Erro ao enviar comando de pouso: {e}")

    # ================  COMANDOS DE DESVIO (mantidos) ================
    def send_backwards(self):
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED, 3527,
            0, 0, 0, -0.5, 0.0, 0.0, 0, 0, 0, 0, 0)

    def send_right(self):
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED, 3527,
            0, 0, 0, 0.0, 0.5, 0.0, 0, 0, 0, 0, 0)

    def send_left(self):
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED, 3527,
            0, 0, 0, 0.0, -0.5, 0.0, 0, 0, 0, 0, 0)

    def stop(self):
        self.master.mav.set_position_target_local_ned_send(
            0, self.master.target_system, self.master.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_NED, 3527,
            0, 0, 0, 0.0, 0.0, 0.0, 0, 0, 0, 0, 0)

    # ================  FUNÇÕES AUXILIARES DE IMAGEM ================
    def calculate_region_distance(self, region):
        valid_depths = region[(region > 0) & np.isfinite(region)]
        if len(valid_depths) == 0:
            return float('inf')
        return np.mean(valid_depths)

    def get_region_boxes(self, width, height):
        """Retorna os retângulos usados para análise das regiões."""
        center_x, center_y = width // 2, height // 2
        region_width = width // 4
        region_height = height // 4
        return {
            'center': ((center_x - region_width // 2, center_y - region_height // 2),
                       (center_x + region_width // 2, center_y + region_height // 2)),
            'left':   ((center_x - region_width * 2, center_y - region_height // 2),
                       (center_x - region_width, center_y + region_height // 2)),
            'right':  ((center_x + region_width, center_y - region_height // 2),
                       (center_x + region_width * 2, center_y + region_height // 2))
        }

    def draw_regions(self, image):
        if image is None:
            return image
        height, width = image.shape[:2]
        boxes = self.get_region_boxes(width, height)
        region_colors = {
            'left': (0, 255, 0) if self.left_distance >= self.threshold else (0, 0, 255),
            'center': (0, 255, 0) if self.center_distance >= self.threshold else (0, 0, 255),
            'right': (0, 255, 0) if self.right_distance >= self.threshold else (0, 0, 255)
        }
        for name, ((x1, y1), (x2, y2)) in boxes.items():
            color = region_colors[name]
            cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
            cv2.putText(image, f"{name.upper()} {getattr(self, name + '_distance', float('inf')):.2f}m",
                        (x1 + 5, y1 - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
        return image

    def normalize_depth_image(self, cv_image):
        cv_image = np.nan_to_num(cv_image, nan=0.0, posinf=0.0, neginf=0.0)
        normalized = cv2.normalize(cv_image, None, 0, 255, cv2.NORM_MINMAX)
        normalized = cv2.convertScaleAbs(normalized)
        return cv2.applyColorMap(normalized, cv2.COLORMAP_JET)

    # ================  CALLBACKS DE IMAGENS ================
    def image_callback(self, msg):
        """Callback da imagem de profundidade (original)"""
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
            self.last_depth_image = cv_image
        except Exception as e:
            self.get_logger().error(f"Erro na imagem de profundidade: {e}")

    def rgb_callback(self, msg):
        """ NOVO: Callback da imagem RGB para detecção de ArUco """
        self.rgb_count += 1
        try:
            frame_rgb = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().warn(f"Falha na conversão RGB: {e}")
            return

        # Se não houver imagem de profundidade ainda, não processa a detecção 3D
        if self.last_depth_image is None:
            if self.SHOW_WINDOW:
                cv2.putText(frame_rgb, "AGUARDANDO DEPTH...", (20, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.imshow("RGB Detection", frame_rgb)
                cv2.waitKey(1)
            return

        timestamp = self.get_clock().now().nanoseconds / 1e9
        depth_image = self.last_depth_image.copy()

        # Detecção ArUco usando vários dicionários
        gray = cv2.cvtColor(frame_rgb, cv2.COLOR_BGR2GRAY)
        all_corners = []
        all_ids = []
        total_detected = 0

        for dict_type in self.aruco_dictionary_types:
            dictionary = aruco.getPredefinedDictionary(dict_type)
            detector = aruco.ArucoDetector(dictionary, self.aruco_parameters)
            corners_i, ids_i, _ = detector.detectMarkers(gray)
            if ids_i is not None:
                all_corners.extend(corners_i)
                all_ids.extend(ids_i)

        corners = all_corners if all_corners else None
        ids = np.array(all_ids).reshape(-1, 1) if all_ids else None
        total_detected = len(ids) if ids is not None else 0
        detected = False
        target_count = 0
        valid_detections = []

        if ids is not None:
            aruco.drawDetectedMarkers(frame_rgb, corners, ids)
            for i in range(len(ids)):
                aruco_id = int(ids[i][0])
                pts = corners[i][0]  # (4,2) array

                # Amostragem da profundidade no polígono do marcador
                z_mm = self.sample_depth(depth_image, pts, mode=self.DEPTH_SAMPLE_MODE)
                if z_mm <= 0:
                    continue

                Z_cam_m = z_mm / 1000.0
                if not (self.min_aruco_distance_m <= Z_cam_m <= self.max_aruco_distance_m):
                    continue

                cx = int(np.mean(pts[:, 0]))
                cy = int(np.mean(pts[:, 1]))

                fx = self.camera_matrix[0, 0]
                fy = self.camera_matrix[1, 1]
                cx_cam = self.camera_matrix[0, 2]
                cy_cam = self.camera_matrix[1, 2]

                X_cam_m = (cx - cx_cam) * Z_cam_m / fx
                Y_cam_m = (cy - cy_cam) * Z_cam_m / fy

                valid_detections.append((aruco_id, X_cam_m, Y_cam_m, Z_cam_m, cx, cy, pts, z_mm))

        if valid_detections:
            # Use the closest valid detection to reduce false positives
            best_id, X_cam_m, Y_cam_m, Z_cam_m, cx, cy, pts, best_z_mm = min(valid_detections, key=lambda x: x[3])
            detected = True
            target_count = len(valid_detections)
            self.last_tvec = np.array([X_cam_m, Y_cam_m, Z_cam_m])
            self.last_detection_time = time.time()

            if self.aruco_stable_id == best_id and self.aruco_last_depth is not None:
                depth_diff = abs(Z_cam_m - self.aruco_last_depth)
                if depth_diff <= self.aruco_max_depth_variation:
                    self.consecutive_aruco_frames += 1
                else:
                    self.consecutive_aruco_frames = 1
            else:
                self.consecutive_aruco_frames = 1
            self.aruco_stable_id = best_id
            self.aruco_last_depth = Z_cam_m

            self.get_logger().info(f"ArUco ID {best_id}: Z={Z_cam_m:.2f}m, pos=[{X_cam_m:.3f},{Y_cam_m:.3f},{Z_cam_m:.3f}] "
                                   f"(frame estável {self.consecutive_aruco_frames}/{self.aruco_frame_threshold})")

            self.pose_times.append(timestamp)
            self.pose_ids.append(best_id)
            self.pose_x.append(X_cam_m)
            self.pose_y.append(Y_cam_m)
            self.pose_z.append(Z_cam_m)

            if self.det_file:
                self.det_file.write(
                    f"{timestamp:.3f},{self.rgb_count},{best_id},{cx},{cy},{best_z_mm:.2f},"
                    f"{X_cam_m:.3f},{Y_cam_m:.3f},{Z_cam_m:.3f}\n")
                self.det_file.flush()

            cv2.circle(frame_rgb, (cx, cy), 5, (0, 255, 0), -1)
            cv2.putText(frame_rgb, f"ID:{best_id} Z:{Z_cam_m:.2f}m",
                        (cx - 40, cy - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
        else:
            self.consecutive_aruco_frames = 0
            self.aruco_stable_id = None
            self.aruco_last_depth = None

        # Log de debug (quantos marcadores vistos)
        if self.debug_file:
            self.debug_file.write(f"{timestamp:.3f},{self.rgb_count},{total_detected},{target_count}\n")
            self.debug_file.flush()

        if self.consecutive_aruco_frames >= self.aruco_frame_threshold and not self.landing_requested:
            self.land()

        # Publica se há algum alvo detectado
        msg_out = Bool()
        msg_out.data = detected
        self.target_pub.publish(msg_out)

        if self.SHOW_WINDOW:
            if not detected:
                cv2.putText(frame_rgb, "BUSCANDO ARUCO...", (20, 60),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            cv2.imshow("RGB Detection", frame_rgb)
            cv2.waitKey(1)

    def sample_depth(self, frame_depth, pts, mode='median'):
        """
        Amostra a profundidade na região do polígono.
        Idêntico ao do config_camera.
        """
        try:
            h, w = frame_depth.shape[:2]
        except Exception:
            return 0.0

        pts_int = np.array(pts, dtype=np.int32)
        pts_int[:, 0] = np.clip(pts_int[:, 0], 0, w - 1)
        pts_int[:, 1] = np.clip(pts_int[:, 1], 0, h - 1)

        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.fillPoly(mask, [pts_int.reshape((-1, 1, 2))], 1)

        vals = frame_depth[mask == 1]
        vals = vals[np.where(vals > 0)] if vals.size else np.array([])

        z_mm = 0.0
        if vals.size:
            if mode == 'mean':
                z_mm = float(np.mean(vals))
            elif mode == 'min' or mode == 'closest':
                z_mm = float(np.min(vals))
            else:  # median
                z_mm = float(np.median(vals))
        else:
            cx = int(np.mean(pts[:, 0]))
            cy = int(np.mean(pts[:, 1]))
            if 0 <= cy < h and 0 <= cx < w:
                try:
                    z_mm = float(frame_depth[cy, cx])
                except Exception:
                    z_mm = 0.0
        return z_mm

    # ================  CALLBACK DE PROFUNDIDADE (MATRIX) ================
    def distance_callback(self, msg):
        """Lógica de desvio baseada nas regiões da matriz de profundidade."""
        if len(msg.data) == 0:
            return

        depth_matrix = np.array(msg.data).reshape((msg.layout.dim[0].size, msg.layout.dim[1].size))
        height, width = depth_matrix.shape
        boxes = self.get_region_boxes(width, height)

        center_region = depth_matrix[boxes['center'][0][1]:boxes['center'][1][1],
                                     boxes['center'][0][0]:boxes['center'][1][0]]
        left_region   = depth_matrix[boxes['left'][0][1]:boxes['left'][1][1],
                                     boxes['left'][0][0]:boxes['left'][1][0]]
        right_region  = depth_matrix[boxes['right'][0][1]:boxes['right'][1][1],
                                     boxes['right'][0][0]:boxes['right'][1][0]]

        self.center_distance = self.calculate_region_distance(center_region)
        self.left_distance   = self.calculate_region_distance(left_region)
        self.right_distance  = self.calculate_region_distance(right_region)

        # Só loga distâncias quando há obstáculos próximos
        has_obstacle = (self.left_distance < self.threshold and self.left_distance > 0) or \
                      (self.right_distance < self.threshold and self.right_distance > 0) or \
                      (self.center_distance < self.threshold and self.center_distance > 0)
        if has_obstacle:
            self.get_logger().info(
                f"Obstáculo detectado - Centro: {self.center_distance:.2f}m, "
                f"Esquerda: {self.left_distance:.2f}m, Direita: {self.right_distance:.2f}m"
            )

        current_time = time.time()
        if current_time - self.last_command_time < 0.3:
            return

        if self.landing_in_progress:
            self.get_logger().info("Pouso em progresso; mantendo posição e ignorando comandos de desvio.")
            self.stop()
            self.last_command_time = current_time
            return

        # Se o ArUco foi detectado recentemente, não executar desvio.
        if self.last_detection_time is not None and (current_time - self.last_detection_time) < 2.0:
            self.get_logger().info("ArUco detectado recentemente; mantendo posição e não desviando.")
            self.stop()
            self.last_command_time = current_time
            return

        # Lógica de avoidance (inalterada)
        if self.left_distance < self.threshold and self.left_distance > 0:
            self.get_logger().warn("Obstáculo à esquerda! Movendo para a direita")
            self.send_right()
        elif self.right_distance < self.threshold and self.right_distance > 0:
            self.get_logger().warn("Obstáculo à direita! Movendo para a esquerda")
            self.send_left()
        elif self.center_distance < self.threshold and self.center_distance > 0:
            self.get_logger().warn("Obstáculo à frente! Movendo para trás")
            self.send_backwards()
        else:
            # Nenhum obstáculo próximo: parado. Pode-se adicionar aqui comportamento orientado ao ArUco.
            self.stop()

        self.last_command_time = current_time

    # ================  DESTRUTOR ================
    def save_pose_graph(self):
        if len(self.pose_times) == 0:
            self.get_logger().info("Nenhum ArUco detectado; nenhum gráfico será gerado.")
            return

        times = np.array(self.pose_times)
        times = times - times[0]

        plt.figure(figsize=(10, 6))
        plt.subplot(3, 1, 1)
        plt.plot(times, self.pose_x, '-o', label='X_cam')
        plt.ylabel('X (m)')
        plt.grid(True)
        plt.legend()

        plt.subplot(3, 1, 2)
        plt.plot(times, self.pose_y, '-o', label='Y_cam', color='g')
        plt.ylabel('Y (m)')
        plt.grid(True)
        plt.legend()

        plt.subplot(3, 1, 3)
        plt.plot(times, self.pose_z, '-o', label='Z_cam', color='r')
        plt.ylabel('Z (m)')
        plt.xlabel('Tempo desde primeira detecção (s)')
        plt.grid(True)
        plt.legend()

        plt.tight_layout()
        plt.savefig(str(self.graph_file))
        self.get_logger().info(f"Gráfico de pose salvo em: {self.graph_file}")
        if self.SHOW_WINDOW:
            plt.show()

    def __del__(self):
        if hasattr(self, 'det_file') and self.det_file:
            self.det_file.close()
        if hasattr(self, 'debug_file') and self.debug_file:
            self.debug_file.close()
        if self.SHOW_WINDOW:
            cv2.destroyAllWindows()


def main():
    rclpy.init()
    node = ArUcoAndAvoidance()

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            # Visualização da profundidade com regiões (se disponível)
            if node.last_depth_image is not None and node.SHOW_WINDOW:
                display = node.normalize_depth_image(node.last_depth_image)
                display = node.draw_regions(display)
                cv2.imshow("Depth Regions", display)
                cv2.waitKey(1)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.save_pose_graph()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()