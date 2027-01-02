import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray


class LocalizacionBalizasNode(Node):
    def __init__(self):
        super().__init__('localizacion_balizas_node')

        # Declarar parámetros configurables (se cargan desde config/localizacion.yaml)
        self.declare_parameter('baliza_1', [-0.09, 0.05])
        self.declare_parameter('baliza_2', [-0.09, 1.95])
        self.declare_parameter('baliza_3', [3.09, 1.00])

        self.declare_parameter('beacon_radius', 0.05)
        self.declare_parameter('max_cluster_gap', 0.15)
        self.declare_parameter('max_beacon_width', 0.16)
        self.declare_parameter('min_points', 2)
        self.declare_parameter('match_max_dist', 0.40)

        self.declare_parameter('lidar_offset_x', 0.10)
        self.declare_parameter('lidar_offset_y', 0.00)

        self.declare_parameter('cov_xy_3_beacons', 0.0004)
        self.declare_parameter('cov_yaw_3_beacons', 0.0064)
        self.declare_parameter('cov_xy_2_beacons', 0.0009)

        # Leer parámetros
        b1 = self.get_parameter('baliza_1').value
        b2 = self.get_parameter('baliza_2').value
        b3 = self.get_parameter('baliza_3').value
        self.map_beacons = [
            (float(b1[0]), float(b1[1])),
            (float(b2[0]), float(b2[1])),
            (float(b3[0]), float(b3[1])),
        ]

        self.beacon_radius = float(self.get_parameter('beacon_radius').value)
        self.max_cluster_gap = float(self.get_parameter('max_cluster_gap').value)
        self.max_beacon_width = float(self.get_parameter('max_beacon_width').value)
        self.min_points = int(self.get_parameter('min_points').value)
        self.match_max_dist = float(self.get_parameter('match_max_dist').value)

        self.lidar_offset_x = float(self.get_parameter('lidar_offset_x').value)
        self.lidar_offset_y = float(self.get_parameter('lidar_offset_y').value)

        self.cov_xy_3 = float(self.get_parameter('cov_xy_3_beacons').value)
        self.cov_yaw_3 = float(self.get_parameter('cov_yaw_3_beacons').value)
        self.cov_xy_2 = float(self.get_parameter('cov_xy_2_beacons').value)

        # Pose estimada actual por el EKF
        self.est_x = 0.10
        self.est_y = 1.00
        self.est_yaw = 0.00

        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self._on_odom, 10
        )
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
        self._prev_marker_count = 0
        self.get_logger().info(
            f'Localización por balizas iniciada | Balizas propias: {self.map_beacons}'
        )

    def _on_odom(self, msg: Odometry):
        """Actualiza la estimación continua de pose que mantiene el filtro EKF."""
        self.est_x = msg.pose.pose.position.x
        self.est_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.est_yaw = math.atan2(siny_cosp, cosy_cosp)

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

        # 3. Filtrar clusters por anchura y obtener candidatos en el marco del LiDAR
        candidatos_lidar = []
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
                candidatos_lidar.append((bx, by))

        # 4. Emparejar candidatos con NUESTRAS 3 balizas usando la pose del EKF
        cos_y = math.cos(self.est_yaw)
        sin_y = math.sin(self.est_yaw)

        emparejados = {}
        indices_nuestros = set()

        for cand_idx, (lx, ly) in enumerate(candidatos_lidar):
            bx = lx + self.lidar_offset_x
            by = ly + self.lidar_offset_y

            mx_est = self.est_x + (bx * cos_y - by * sin_y)
            my_est = self.est_y + (bx * sin_y + by * cos_y)

            mejor_idx = None
            mejor_dist = self.match_max_dist
            for idx, (mx_ref, my_ref) in enumerate(self.map_beacons):
                d = math.hypot(mx_est - mx_ref, my_est - my_ref)
                if d < mejor_dist:
                    mejor_dist = d
                    mejor_idx = idx

            if mejor_idx is not None and mejor_idx not in emparejados:
                emparejados[mejor_idx] = (bx, by)
                indices_nuestros.add(cand_idx)

        self._publish_markers(candidatos_lidar, indices_nuestros, msg.header)

        # 5. Calcular pose: triangulación completa (3 balizas) o respaldo (2 balizas + IMU)
        n_visibles = len(emparejados)
        pose_result = None

        if n_visibles == 3:
            pose_result = self._solve_3_beacons(emparejados)
            cov_xy = self.cov_xy_3
            cov_yaw = self.cov_yaw_3
        elif n_visibles == 2:
            pose_result = self._solve_2_beacons(emparejados)
            cov_xy = self.cov_xy_2
            cov_yaw = 1.0

        if pose_result is not None:
            x_map, y_map, yaw_map = pose_result
            if -0.2 <= x_map <= 3.2 and -0.2 <= y_map <= 2.2:
                self._publish_pose(x_map, y_map, yaw_map, cov_xy, cov_yaw, msg.header.stamp)

                now_sec = msg.header.stamp.sec
                if now_sec != self._last_log_sec:
                    self._last_log_sec = now_sec
                    self.get_logger().info(
                        f'[{n_visibles}/3 balizas] X: {x_map:.3f} m | Y: {y_map:.3f} m | '
                        f'Yaw: {math.degrees(yaw_map):.1f}°'
                    )

    def _solve_3_beacons(self, emparejados):
        """Ajuste rígido 2D (Kabsch) usando nuestras 3 balizas emparejadas."""
        rob_pts = [emparejados[0], emparejados[1], emparejados[2]]
        map_pts = self.map_beacons

        rx_mean = sum(p[0] for p in rob_pts) / 3.0
        ry_mean = sum(p[1] for p in rob_pts) / 3.0
        mx_mean = sum(p[0] for p in map_pts) / 3.0
        my_mean = sum(p[1] for p in map_pts) / 3.0

        num_sin = 0.0
        den_cos = 0.0
        for (rx, ry), (mx, my) in zip(rob_pts, map_pts):
            drx, dry = rx - rx_mean, ry - ry_mean
            dmx, dmy = mx - mx_mean, my - my_mean
            num_sin += drx * dmy - dry * dmx
            den_cos += drx * dmx + dry * dmy

        yaw = math.atan2(num_sin, den_cos)
        x_map = mx_mean - (rx_mean * math.cos(yaw) - ry_mean * math.sin(yaw))
        y_map = my_mean - (rx_mean * math.sin(yaw) + ry_mean * math.cos(yaw))
        return x_map, y_map, yaw

    def _solve_2_beacons(self, emparejados):
        """Calcula (X, Y) con 2 balizas visibles apoyándose en el ángulo yaw de la IMU/EKF."""
        cos_y = math.cos(self.est_yaw)
        sin_y = math.sin(self.est_yaw)

        xs, ys = [], []
        for idx, (bx, by) in emparejados.items():
            mx_ref, my_ref = self.map_beacons[idx]
            xs.append(mx_ref - (bx * cos_y - by * sin_y))
            ys.append(my_ref - (bx * sin_y + by * cos_y))

        return sum(xs) / 2.0, sum(ys) / 2.0, self.est_yaw

    def _publish_pose(self, x, y, yaw, cov_xy, cov_yaw, stamp):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'map'

        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0

        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        cov = [0.0] * 36
        cov[0] = cov_xy
        cov[7] = cov_xy
        cov[35] = cov_yaw
        msg.pose.covariance = cov

        self.pose_pub.publish(msg)

    def _publish_markers(self, candidatos, indices_nuestros, header):
        marker_array = MarkerArray()

        nuestros = [c for i, c in enumerate(candidatos) if i in indices_nuestros]
        otros = [c for i, c in enumerate(candidatos) if i not in indices_nuestros]

        # 1. Nuestras balizas: IDs fijos 1..3 para que nunca salten aunque aparezca ruido
        for idx, (bx, by) in enumerate(nuestros):
            m = Marker()
            m.header.frame_id = header.frame_id
            m.header.stamp.sec = 0
            m.header.stamp.nanosec = 0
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
            m.color.r = 1.0
            m.color.g = 0.9
            m.color.b = 0.0
            m.color.a = 0.95
            marker_array.markers.append(m)

        prev_nuestros = getattr(self, '_prev_nuestros_count', 0)
        for old_idx in range(len(nuestros), prev_nuestros):
            m_del = Marker()
            m_del.header.frame_id = header.frame_id
            m_del.header.stamp.sec = 0
            m_del.header.stamp.nanosec = 0
            m_del.ns = 'balizas'
            m_del.id = old_idx + 1
            m_del.action = Marker.DELETE
            marker_array.markers.append(m_del)
        self._prev_nuestros_count = len(nuestros)

        # 2. Balizas rivales / otros objetos: IDs separados a partir de 10
        for idx, (bx, by) in enumerate(otros):
            m = Marker()
            m.header.frame_id = header.frame_id
            m.header.stamp.sec = 0
            m.header.stamp.nanosec = 0
            m.ns = 'balizas'
            m.id = 10 + idx
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = bx
            m.pose.position.y = by
            m.pose.position.z = 0.0
            m.pose.orientation.w = 1.0
            m.scale.x = 0.12
            m.scale.y = 0.12
            m.scale.z = 0.12
            m.color.r = 0.1
            m.color.g = 0.4
            m.color.b = 1.0
            m.color.a = 0.70
            marker_array.markers.append(m)

        prev_otros = getattr(self, '_prev_otros_count', 0)
        for old_idx in range(len(otros), prev_otros):
            m_del = Marker()
            m_del.header.frame_id = header.frame_id
            m_del.header.stamp.sec = 0
            m_del.header.stamp.nanosec = 0
            m_del.ns = 'balizas'
            m_del.id = 10 + old_idx
            m_del.action = Marker.DELETE
            marker_array.markers.append(m_del)
        self._prev_otros_count = len(otros)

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