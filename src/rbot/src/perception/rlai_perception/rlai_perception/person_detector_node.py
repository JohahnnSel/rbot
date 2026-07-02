#!/usr/bin/env python3
"""
person_detector_node.py

Nodo de percepción visual para el AMR industrial (rbot).
Suscribe a la cámara RGB, corre inferencia con YOLOv11 (Ultralytics)
y publica las detecciones de personas en formato estándar
(vision_msgs/Detection2DArray) para que otro nodo (restricted_zone_monitor_node)
las cruce con la posición del robot.

Este nodo NO sabe nada de zonas restringidas ni de geometría del mundo —
solo hace percepción 2D. Separación de responsabilidades.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from cv_bridge import CvBridge
from ultralytics import YOLO


class PersonDetectorNode(Node):
    def __init__(self):
        super().__init__('person_detector_node')

        # --- Parámetros configurables ---
        self.declare_parameter('camera_topic', '/rgb_camera/image_raw')
        self.declare_parameter('model_path', 'yolo11n.pt')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('publish_annotated', True)

        camera_topic = self.get_parameter('camera_topic').value
        model_path = self.get_parameter('model_path').value
        self.conf_threshold = self.get_parameter('confidence_threshold').value
        self.publish_annotated = self.get_parameter('publish_annotated').value

        self.bridge = CvBridge()

        self.get_logger().info(f'Cargando modelo YOLO: {model_path}')
        self.model = YOLO(model_path)

        # --- Suscripción a la cámara ---
        self.image_sub = self.create_subscription(
            Image, camera_topic, self.image_callback, qos_profile_sensor_data
        )

        # --- Publicadores ---
        # Detecciones estructuradas — esto es lo que consume restricted_zone_monitor_node
        self.detections_pub = self.create_publisher(
            Detection2DArray, '/perception/detections', 10
        )
        # Alerta simple de texto — se mantiene para debug/log rápido, ya NO implica zona restringida
        self.alert_pub = self.create_publisher(String, '/perception/person_alert', 10)

        if self.publish_annotated:
            self.annotated_pub = self.create_publisher(
                Image, '/perception/annotated_image', 10
            )

        self.get_logger().info(f'Nodo iniciado. Escuchando: {camera_topic}')

    def image_callback(self, msg: Image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error convirtiendo imagen: {e}')
            return

        results = self.model(cv_image, verbose=False, conf=self.conf_threshold)

        detections_msg = Detection2DArray()
        detections_msg.header = msg.header  # mismo timestamp/frame que la imagen RGB

        person_detected = False
        alert_parts = []

        for r in results:
            for box in r.boxes:
                cls_id = int(box.cls[0])
                label = self.model.names[cls_id]
                if label != 'person':
                    continue

                person_detected = True
                conf = float(box.conf[0])
                x1, y1, x2, y2 = box.xyxy[0].tolist()

                det = Detection2D()
                det.header = msg.header
                det.bbox.center.position.x = (x1 + x2) / 2.0
                det.bbox.center.position.y = (y1 + y2) / 2.0
                det.bbox.size_x = x2 - x1
                det.bbox.size_y = y2 - y1

                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = 'person'
                hyp.hypothesis.score = conf
                det.results.append(hyp)

                detections_msg.detections.append(det)
                alert_parts.append(
                    f'person conf={conf:.2f} bbox=({x1:.0f},{y1:.0f},{x2:.0f},{y2:.0f})'
                )

        if detections_msg.detections:
            self.detections_pub.publish(detections_msg)

        if person_detected:
            alert_msg = String()
            alert_msg.data = f'PERSONA EN CAMPO DE VISION: {"; ".join(alert_parts)}'
            self.alert_pub.publish(alert_msg)

        if self.publish_annotated:
            annotated = results[0].plot()
            annotated_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            annotated_msg.header = msg.header
            self.annotated_pub.publish(annotated_msg)


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
