#!/usr/bin/env python3
"""
restricted_zone_monitor_node.py

Nodo de lógica geométrica para el AMR industrial (rbot).
Cruza las detecciones 2D de personas (vision_msgs/Detection2DArray, de
person_detector_node) con la imagen de profundidad y el TF del robot
(map -> odom -> base_footprint -> camara) para calcular la posicion
REAL en el mundo de cada persona detectada, y solo dispara la alerta
de zona restringida si esa posicion cae dentro del rectangulo
configurado.

Este nodo NO hace inferencia YOLO — solo geometria. Separacion de
responsabilidades respecto a person_detector_node.

Pipeline por deteccion:
  1. Toma el pixel central del bounding box 2D
  2. Lee la profundidad en ese pixel desde /depth_camera/depth
  3. Usa los intrinsecos de /depth_camera/camera_info para
     retro-proyectar a un punto 3D en el frame de la camara
  4. Transforma ese punto al frame 'map' via TF
  5. Compara contra el rectangulo de la zona restringida
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

import message_filters
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped

from cv_bridge import CvBridge

import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (registra PointStamped en tf2_ros.TransformRegistration)
from tf2_ros import TransformException


class RestrictedZoneMonitorNode(Node):
    def __init__(self):
        super().__init__('restricted_zone_monitor_node')

        # --- Parametros configurables ---
        self.declare_parameter('depth_topic', '/depth_camera/depth')
        self.declare_parameter('depth_info_topic', '/depth_camera/camera_info')
        self.declare_parameter('detections_topic', '/perception/detections')
        self.declare_parameter('map_frame', 'map')

        # Zona restringida: x:[11,15] x y:[-19,-15] (esquina sureste, logistics_center.sdf)
        self.declare_parameter('zone_x_min', 11.0)
        self.declare_parameter('zone_x_max', 15.0)
        self.declare_parameter('zone_y_min', -19.0)
        self.declare_parameter('zone_y_max', -15.0)

        self.zone_x_min = self.get_parameter('zone_x_min').value
        self.zone_x_max = self.get_parameter('zone_x_max').value
        self.zone_y_min = self.get_parameter('zone_y_min').value
        self.zone_y_max = self.get_parameter('zone_y_max').value
        self.map_frame = self.get_parameter('map_frame').value

        depth_topic = self.get_parameter('depth_topic').value
        depth_info_topic = self.get_parameter('depth_info_topic').value
        detections_topic = self.get_parameter('detections_topic').value

        self.bridge = CvBridge()

        # --- Intrinsecos de la camara de profundidad (se cachean del primer mensaje) ---
        self.camera_info = None
        self.info_sub = self.create_subscription(
            CameraInfo, depth_info_topic, self.camera_info_callback, 10
        )

        # --- TF ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- Sincronizacion aproximada: detecciones + profundidad ---
        det_sub = message_filters.Subscriber(
            self, Detection2DArray, detections_topic
        )
        depth_sub = message_filters.Subscriber(
            self, Image, depth_topic, qos_profile=qos_profile_sensor_data
        )
        self.sync = message_filters.ApproximateTimeSynchronizer(
            [det_sub, depth_sub], queue_size=10, slop=0.3
        )
        self.sync.registerCallback(self.sync_callback)

        # --- Publicadores ---
        self.zone_alert_pub = self.create_publisher(
            String, '/perception/restricted_zone_alert', 10
        )
        self.person_position_pub = self.create_publisher(
            PointStamped, '/perception/person_map_position', 10
        )

        self.get_logger().info(
            f'Nodo iniciado. Zona restringida: '
            f'x:[{self.zone_x_min},{self.zone_x_max}] '
            f'y:[{self.zone_y_min},{self.zone_y_max}]'
        )

    def camera_info_callback(self, msg: CameraInfo):
        self.camera_info = msg

    def sync_callback(self, detections_msg: Detection2DArray, depth_msg: Image):
        if self.camera_info is None:
            self.get_logger().warn(
                'Aun no se recibio camera_info de profundidad, ignorando frame',
                throttle_duration_sec=5.0,
            )
            return

        try:
            depth_image = self.bridge.imgmsg_to_cv2(
                depth_msg, desired_encoding='passthrough'
            )
        except Exception as e:
            self.get_logger().error(f'Error convirtiendo imagen de profundidad: {e}')
            return

        fx = self.camera_info.k[0]
        fy = self.camera_info.k[4]
        cx = self.camera_info.k[2]
        cy = self.camera_info.k[5]

        height, width = depth_image.shape[:2]

        for det in detections_msg.detections:
            px = int(det.bbox.center.position.x)
            py = int(det.bbox.center.position.y)

            if not (0 <= px < width and 0 <= py < height):
                continue

            z = float(depth_image[py, px])
            if not math.isfinite(z) or z <= 0.0:
                continue  # profundidad invalida (fuera de rango, NaN/inf)

            # Retro-proyeccion pinhole: pixel + profundidad -> punto 3D en frame de la camara
            x_cam = (px - cx) * z / fx
            y_cam = (py - cy) * z / fy
            z_cam = z

            point_cam = PointStamped()
            point_cam.header = depth_msg.header  # frame_id = depth_camera_depth_optical_frame
            point_cam.point.x = x_cam
            point_cam.point.y = y_cam
            point_cam.point.z = z_cam

            try:
                transform = self.tf_buffer.lookup_transform(
                    self.map_frame,
                    depth_msg.header.frame_id,
                    depth_msg.header.stamp,
                    timeout=rclpy.duration.Duration(seconds=0.2),
                )
                point_map = tf2_geometry_msgs.do_transform_point(point_cam, transform)
            except TransformException as e:
                self.get_logger().warn(
                    f'No se pudo transformar a {self.map_frame}: {e}',
                    throttle_duration_sec=5.0,
                )
                continue

            # Publicar posicion siempre (util para debug/RViz), sin importar si esta en zona
            self.person_position_pub.publish(point_map)

            in_zone = (
                self.zone_x_min <= point_map.point.x <= self.zone_x_max
                and self.zone_y_min <= point_map.point.y <= self.zone_y_max
            )

            if in_zone:
                score = det.results[0].hypothesis.score if det.results else 0.0
                alert = String()
                alert.data = (
                    f'ALERTA: PERSONA EN ZONA RESTRINGIDA — '
                    f'pos_map=({point_map.point.x:.2f}, {point_map.point.y:.2f}) '
                    f'conf={score:.2f}'
                )
                self.zone_alert_pub.publish(alert)
                self.get_logger().warn(alert.data)


def main(args=None):
    rclpy.init(args=args)
    node = RestrictedZoneMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
