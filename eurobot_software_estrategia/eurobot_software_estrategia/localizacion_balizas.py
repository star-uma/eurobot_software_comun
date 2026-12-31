import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray


class LocalizacionBalizasNode(Node):
    def __init__(self):
        super().__init__('localizacion_balizas_node')

        # Parámetros físicos de las balizas (Regla G.3.a: diámetro 100 mm -> radio 0.05 m)
        self.beacon_radius = 0.05
        self.max_cluster_gap = 0.15
        self.max_beacon_width = 0.16
        self.min_points = 2

        # Posición del LiDAR respecto a base_link (de parametros_robot.yaml)
        self.lidar_offset_x = 0.10
        self.lidar_offset_y = 0.00

        # Coordenadas fijas de las 3 balizas en el marco 'map' (m)
        self.map_beacons = [
            (-0.09, 0.05),  # baliza_1 (esquina inferior izquierda)
            (-0.09, 1.95),  # baliza_2 (esquina superior izquierda)
            (3.09, 1.00),   # baliza_3 (centro lado derecho)
        ]

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self._on_scan, 10
        )
        self.markers_pub = self.create_publisher(
            MarkerArray, '/balizas_detectadas', 10
        )
        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/balizas/pose', 10
        )

        self._last_log_sec = 0
        self.get_logger().info('Nodo de triangulación por balizas iniciado')

    def _on_scan(self, msg: LaserScan):
        # 1. Convertir rayos válidos a puntos cartesianos (x, y) en el marco del LiDAR
        points = []
        angle = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min < r < msg.range_max:
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                points.append((x, y, r))
            angle += msg.angle_increment

        if not points:
            return

        # 2. Agrupar puntos cercanos en clusters
        clusters = []
        current_cluster = [points[0]]

        for i in range(1, len(points)):
            px, py, _ = points[i - 1]
            cx, cy, _ = points[i]
            if math.hypot(cx - px, cy - py) <= self.max_cluster_gap:
                current_cluster.append(points[i])
            else:
                clusters.append(current_cluster)
                current_cluster = [points[i]]
        clusters.append(current_cluster)

        # Unir primer y último cluster si una baliza cae en el corte de 360°
        if len(clusters) > 1:
            first_x, first_y, _ = clusters[0][0]
            last_x, last_y, _ = clusters[-1][-1]
            if math.hypot(first_x - last_x, first_y - last_y) <= self.max_cluster_gap:
                clusters[0] = clusters[-1] + clusters[0]
                clusters.pop()

        # 3. Filtrar clusters por anchura y calcular centros en el marco del LiDAR
        centros_lidar = []
        for cluster in clusters:
            if len(cluster) < self.min_points:
                continue

            x0, y0, _ = cluster[0]
            x1, y1, _ = cluster[-1]
            if math.hypot(x1 - x0, y1 - y0) <= self.max_beacon_width:
                mean_x = sum(p[0] for p in cluster) / len(cluster)
                mean_y = sum(p[1] for p in cluster) / len(cluster)
                mean_r = sum(p[2] for p in cluster) / len(cluster)

                dir_angle = math.atan2(mean_y, mean_x)
                center_r = mean_r + self.beacon_radius

                bx = center_r * math.cos(dir_angle)
                by = center_r * math.sin(dir_angle)
                centros_lidar.append((bx, by))

        self._publish_markers(centros_lidar, msg.header)

        # 4. Si vemos las 3 balizas, triangular la pose (X, Y, yaw) de base_link en 'map'
        if len(centros_lidar) == 3:
            # Pasar centros de laser_frame a base_link
            centros_base = [
                (bx + self.lidar_offset_x, by + self.lidar_offset_y)
                for bx, by in centros_lidar
            ]
            pose = self._triangulate_pose(centros_base)
            if pose is not None:
                x_map, y_map, yaw_map = pose
                self._publish_pose(x_map, y_map, yaw_map, msg.header.stamp)

                now_sec = msg.header.stamp.sec
                if now_sec != self._last_log_sec:
                    self._last_log_sec = now_sec
                    self.get_logger().info(
                        f'Pose calculada -> X: {x_map:.3f} m | Y: {y_map:.3f} m | '
                        f'Yaw: {math.degrees(yaw_map):.1f}°'
                    )

    def _triangulate_pose(self, pts):
        """Empareja los 3 centros detectados con las balizas del mapa y calcula (X, Y, yaw)."""
        p0, p1, p2 = pts
        d01 = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        d02 = math.hypot(p2[0] - p0[0], p2[1] - p0[1])
        d12 = math.hypot(p1[0] - p2[0], p1[1] - p2[1])

        # El lado corto (~1.90 m) une baliza_1 y baliza_2; el punto opuesto es baliza_3
        pairs = [
            (d01, p0, p1, p2, d02, d12),
            (d02, p0, p2, p1, d01, d12),
            (d12, p1, p2, p0, d01, d02),
        ]
        short_d, a, b, c, long1, long2 = min(pairs, key=lambda item: item[0])

        # Verificar que las distancias encajan con el triángulo real (1.90 m y 3.32 m)
        if not (1.70 <= short_d <= 2.10 and 3.10 <= long1 <= 3.55 and 3.10 <= long2 <= 3.55):
            return None

        # Distinguir baliza_1 (abajo) de baliza_2 (arriba) por orientación 2D del triángulo
        cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        if cross < 0:
            rob_pts = [a, b, c]  # a = baliza_1, b = baliza_2, c = baliza_3
        else:
            rob_pts = [b, a, c]  # b = baliza_1, a = baliza_2, c = baliza_3

        # Ajuste rígido 2D (Kabsch / Procrustes) entre rob_pts y self.map_beacons
        rx_mean = sum(p[0] for p in rob_pts) / 3.0
        ry_mean = sum(p[1] for p in rob_pts) / 3.0
        mx_mean = sum(p[0] for p in self.map_beacons) / 3.0
        my_mean = sum(p[1] for p in self.map_beacons) / 3.0

        num_sin = 0.0
        den_cos = 0.0
        for (rx, ry), (mx, my) in zip(rob_pts, self.map_beacons):
            drx, dry = rx - rx_mean, ry - ry_mean
            dmx, dmy = mx - mx_mean, my - my_mean
            num_sin += drx * dmy - dry * dmx
            den_cos += drx * dmx + dry * dmy

        yaw = math.atan2(num_sin, den_cos)
        x_map = mx_mean - (rx_mean * math.cos(yaw) - ry_mean * math.sin(yaw))
        y_map = my_mean - (rx_mean * math.sin(yaw) + ry_mean * math.cos(yaw))

        return x_map, y_map, yaw

    def _publish_pose(self, x, y, yaw, stamp):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'

        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0

        # Conversión de ángulo Yaw (2D) a cuaternión Z, W
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        # Covarianza estimada (incertidumbre de ~2 cm en X/Y y ~2° en Yaw)
        cov = [0.0] * 36
        cov[0] = 0.0004   # varianza X (0.02^2)
        cov[7] = 0.0004   # varianza Y (0.02^2)
        cov[35] = 0.0012  # varianza Yaw (~2 grados)
        msg.pose.covariance = cov

        self.pose_pub.publish(msg)

    def _publish_markers(self, centros, header):
        marker_array = MarkerArray()
        delete_all = Marker()
        delete_all.action = Marker.DELETEALL
        marker_array.markers.append(delete_all)

        for idx, (bx, by) in enumerate(centros):
            m = Marker()
            m.header = header
            m.ns = 'balizas'
            m.id = idx + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = bx
            m.pose.position.y = by
            m.pose.position.z = 0.0
            m.pose.orientation.w = 1.0
            m.scale.x = 0.12
            m.scale.y = 0.12
            m.scale.z = 0.12
            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 0.2
            m.color.a = 0.9
            marker_array.markers.append(m)

        self.markers_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizacionBalizasNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()