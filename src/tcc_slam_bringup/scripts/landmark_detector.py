#!/usr/bin/env python3

import math

import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan

from visualization_msgs.msg import Marker, MarkerArray

from mrpt_msgs.msg import (
    ObservationRangeBearing,
    SingleRangeBearingObservation,
)


class LandmarkDetector(Node):

    def __init__(self):

        super().__init__("landmark_detector")

        # ==================================================
        # 1. PARAMETROS DO DETECTOR
        # ==================================================

        self.declare_parameter("max_range", 8.0)
        self.declare_parameter("min_range", 0.20)

        # Distancia maxima entre pontos consecutivos
        self.declare_parameter("cluster_gap", 0.30)

        # Tolerancia do ajuste de retas
        self.declare_parameter("split_threshold", 0.06)

        # Segmentos muito pequenos sao descartados
        self.declare_parameter("min_line_points", 4)
        self.declare_parameter("min_line_length", 0.15)

        # Angulos permitidos entre segmentos
        self.declare_parameter("min_corner_angle", 35.0)
        self.declare_parameter("max_corner_angle", 145.0)

        # Distancia maxima entre intersecao e extremidades
        self.declare_parameter("corner_endpoint_distance", 0.30)

        # Distancia minima entre cantos detectados
        self.declare_parameter("min_corner_separation", 0.15)

        # Incertezas iniciais das observacoes
        self.declare_parameter("sensor_std_range", 0.08)
        self.declare_parameter(
            "sensor_std_yaw",
            math.radians(1.5)
        )
        
        # Distancia maxima entre extremidades
        # de segmentos pertencentes a agrupamentos diferentes

        self.declare_parameter(
            "intercluster_endpoint_gap",
            0.25
        )

        # Distancia maxima da intersecao ate
        # cada extremidade considerada

        self.declare_parameter(
            "intercluster_corner_tolerance",
            0.20
        )

        # ==================================================
        # 2. PUBLICADORES
        # ==================================================

        self.landmark_pub = self.create_publisher(
            ObservationRangeBearing,
            "/landmark_observations",
            10
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            "/landmark_viz",
            10
        )

        # ==================================================
        # 3. ASSINATURA DO LIDAR
        # ==================================================

        self.scan_sub = self.create_subscription(
            LaserScan,
            "/scan",
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.scan_count = 0

        self.get_logger().info(
            "Detector automatico de landmarks iniciado."
        )

    # ======================================================
    # 4. AJUSTE DE UMA RETA POR PCA
    # ======================================================

    def fit_line(self, points):

        center = np.mean(points, axis=0)

        centered = points - center

        covariance = centered.T @ centered

        eigenvalues, eigenvectors = np.linalg.eigh(
            covariance
        )

        direction = eigenvectors[:, np.argmax(eigenvalues)]

        normal = np.array([
            -direction[1],
            direction[0]
        ])

        errors = np.abs(centered @ normal)

        return center, direction, normal, errors

    # ======================================================
    # 5. SEGMENTACAO SPLIT-AND-MERGE
    # ======================================================

    def split_lines(self, points):

        minimum = int(
            self.get_parameter("min_line_points").value
        )

        threshold = float(
            self.get_parameter("split_threshold").value
        )

        min_length = float(
            self.get_parameter("min_line_length").value
        )

        if len(points) < minimum:
            return []

        # Ajuste da reta por PCA
        _, _, _, errors = self.fit_line(points)

        max_error = float(np.max(errors))

        if max_error <= threshold:
            length = np.linalg.norm(points[-1] - points[0])
            return [points] if length >= min_length else []

        # Uma reta invalida precisa ser dividida se houver suporte para
        # duas retas. O maior residuo da PCA pode estar numa extremidade
        # (por exemplo, um canto em L com lados de comprimentos distintos).
        # Nesse caso, o criterio antigo descartava todo o agrupamento.
        if len(points) < 2 * minimum - 1:
            return []

        # Selecionar a divisao admissivel que minimiza a soma dos erros
        # ortogonais quadraticos das duas retas PCA, compartilhando o
        # ponto de divisao. Usamos momentos cumulativos para avaliar
        # todas as divisoes em O(n), sem refazer uma PCA para cada uma.
        x, y = (points - points[0]).T
        moments = np.column_stack((x, y, x*x, y*y, x*y))
        prefix = np.vstack((np.zeros(5), np.cumsum(moments, axis=0)))
        candidates = np.arange(minimum - 1, len(points) - minimum + 1)

        def squared_orthogonal_error(m, count):
            xx = m[:, 2] - m[:, 0]**2 / count
            yy = m[:, 3] - m[:, 1]**2 / count
            xy = m[:, 4] - m[:, 0]*m[:, 1] / count
            # O menor autovalor da matriz de dispersao 2x2 corresponde
            # ao SSE ortogonal da reta PCA. Limitar arredondamento negativo.
            return np.maximum(0.0, 0.5*(xx + yy - np.hypot(xx - yy, 2*xy)))

        left = prefix[candidates + 1]
        right = prefix[-1] - prefix[candidates]
        scores = (
            squared_orthogonal_error(left, candidates + 1)
            + squared_orthogonal_error(right, len(points) - candidates)
        )
        split_index = int(candidates[np.argmin(scores)])
        # A mesma tolerancia e comprimento minimo continuam valendo em
        # cada filho; nenhum segmento invalido e aceito por conveniencia.
        return (
            self.split_lines(points[:split_index + 1])
            + self.split_lines(points[split_index:])
        )

    # ======================================================
    # 6. AGRUPAMENTO DOS PONTOS DO LIDAR
    # ======================================================

    def get_clusters(self, scan):

        ranges = np.asarray(
            scan.ranges,
            dtype=np.float64
        )

        angles = (
            scan.angle_min
            + np.arange(len(ranges)) * scan.angle_increment
        )

        min_range = max(
            scan.range_min,
            float(self.get_parameter("min_range").value)
        )

        max_range = min(
            scan.range_max,
            float(self.get_parameter("max_range").value)
        )

        valid = (
            np.isfinite(ranges)
            & (ranges >= min_range)
            & (ranges < max_range)
        )

        points = np.column_stack((
            ranges * np.cos(angles),
            ranges * np.sin(angles)
        ))

        gap = float(
            self.get_parameter("cluster_gap").value
        )

        clusters = []
        current = []

        for i, point in enumerate(points):

            if not valid[i]:

                if current:
                    clusters.append(np.asarray(current))

                current = []
                continue

            if current:

                distance = np.linalg.norm(
                    point - current[-1]
                )

                if distance > gap:

                    clusters.append(np.asarray(current))
                    current = []

            current.append(point)

        if current:
            clusters.append(np.asarray(current))

        # Em uma varredura de 360 graus, os extremos do vetor angular
        # sao vizinhos fisicos. Unir apenas agrupamentos realmente
        # contiguos, sem atravessar raios invalidos ou saltos geometricos.
        angular_step = abs(float(scan.angle_increment))
        full_circle = (
            angular_step > 0.0
            and angular_step * len(ranges)
            >= 2.0 * math.pi - 1.5 * angular_step
        )
        if (
            full_circle and len(clusters) > 1
            and valid[0] and valid[-1]
            and np.linalg.norm(clusters[-1][-1] - clusters[0][0]) <= gap
        ):
            clusters = [
                np.concatenate((clusters[-1], clusters[0]), axis=0),
                *clusters[1:-1],
            ]

        return clusters

    # ======================================================
    # 7. INTERSECAO ENTRE DUAS RETAS
    # ======================================================

    def line_intersection(self, line_a, line_b):

        center_a, dir_a, _, _ = self.fit_line(line_a)
        center_b, dir_b, _, _ = self.fit_line(line_b)

        matrix = np.column_stack((
            dir_a,
            -dir_b
        ))

        determinant = np.linalg.det(matrix)

        if abs(determinant) < 1e-6:
            return None

        try:

            parameters = np.linalg.solve(
                matrix,
                center_b - center_a
            )

        except np.linalg.LinAlgError:
            return None

        intersection = (
            center_a + parameters[0] * dir_a
        )

        return intersection

    # ======================================================
    # 8. DETECCAO DE CANTOS
    # ======================================================

    def evaluate_corner(
        self,
        line_a,
        line_b,
        endpoint_limit
    ):

        _, direction_a, _, _ = self.fit_line(line_a)
        _, direction_b, _, _ = self.fit_line(line_b)

        dot = abs(
            np.dot(direction_a, direction_b)
        )

        dot = np.clip(dot, -1.0, 1.0)

        angle = math.degrees(
            math.acos(dot)
        )

        min_angle = float(
            self.get_parameter("min_corner_angle").value
        )

        max_angle = float(
            self.get_parameter("max_corner_angle").value
        )

        if not (min_angle <= angle <= max_angle):
            return None

        intersection = self.line_intersection(
            line_a,
            line_b
        )

        if intersection is None:
            return None

        distance_a = np.linalg.norm(
            intersection - line_a[-1]
        )

        distance_b = np.linalg.norm(
            intersection - line_b[0]
        )

        if (
            distance_a > endpoint_limit
            or distance_b > endpoint_limit
        ):
            return None

        return intersection


    def detect_corners(self, clusters, all_cluster_lines=None):

        corners = []

        separation = float(
            self.get_parameter(
                "min_corner_separation"
            ).value
        )

        same_cluster_tolerance = float(
            self.get_parameter(
                "corner_endpoint_distance"
            ).value
        )

        intercluster_gap = float(
            self.get_parameter(
                "intercluster_endpoint_gap"
            ).value
        )

        intercluster_tolerance = float(
            self.get_parameter(
                "intercluster_corner_tolerance"
            ).value
        )

        # ==================================================
        # 1. Identificar linhas de cada agrupamento
        # ==================================================

        if all_cluster_lines is None:
            all_cluster_lines = [self.split_lines(cluster) for cluster in clusters]

        # ==================================================
        # 2. Cantos dentro do mesmo agrupamento
        # ==================================================

        for lines in all_cluster_lines:

            for i in range(len(lines) - 1):

                corner = self.evaluate_corner(
                    lines[i],
                    lines[i + 1],
                    same_cluster_tolerance
                )

                if corner is not None:

                    corners.append(corner)

        # ==================================================
        # 3. Cantos entre agrupamentos adjacentes
        # ==================================================

        for i in range(len(all_cluster_lines) - 1):

            lines_a = all_cluster_lines[i]
            lines_b = all_cluster_lines[i + 1]

            if not lines_a or not lines_b:
                continue

            # Ultima linha do primeiro agrupamento
            line_a = lines_a[-1]

            # Primeira linha do agrupamento seguinte
            line_b = lines_b[0]

            # Proximidade entre extremidades
            endpoint_gap = np.linalg.norm(
                line_a[-1] - line_b[0]
            )

            if endpoint_gap > intercluster_gap:
                continue

            corner = self.evaluate_corner(
                line_a,
                line_b,
                intercluster_tolerance
            )

            if corner is not None:

                corners.append(corner)

        # ==================================================
        # 4. Remover cantos duplicados
        # ==================================================

        unique_corners = []

        for corner in corners:

            duplicate = any(
                np.linalg.norm(corner - previous)
                < separation
                for previous in unique_corners
            )

            if not duplicate:

                unique_corners.append(corner)

        return unique_corners

    # ======================================================
    # 9. PUBLICACAO PARA O MRPT
    # ======================================================

    def publish_landmarks(self, scan, corners):

        # Um scan sem cantos continua sendo uma observacao valida.
        # Publicar lista vazia para permitir a predicao odometrica do EKF.

        msg = ObservationRangeBearing()

        msg.header = scan.header

        # O wrapper MRPT utiliza o TF para obter
        # a pose do lidar em relacao ao base_link.
        msg.sensor_pose_on_robot.orientation.w = 1.0

        msg.min_sensor_distance = float(
            scan.range_min
        )

        msg.max_sensor_distance = float(
            scan.range_max
        )

        msg.sensor_std_range = float(
            self.get_parameter("sensor_std_range").value
        )

        msg.sensor_std_yaw = float(
            self.get_parameter("sensor_std_yaw").value
        )

        msg.sensor_std_pitch = math.radians(0.1)

        for corner in corners:

            x, y = corner
            distance = math.hypot(x, y)
            if not math.isfinite(distance) or not (
                max(float(scan.range_min), float(self.get_parameter("min_range").value))
                <= distance <= min(float(scan.range_max), float(self.get_parameter("max_range").value))
            ):
                continue

            landmark = SingleRangeBearingObservation()

            landmark.range = float(
                math.hypot(x, y)
            )

            landmark.yaw = float(
                math.atan2(y, x)
            )

            landmark.pitch = 0.0

            # -1: landmark ainda nao identificado.
            # A associacao sera tratada posteriormente.
            landmark.id = -1

            msg.sensed_data.append(landmark)

        self.landmark_pub.publish(msg)

    # ======================================================
    # 10. VISUALIZACAO NO RVIZ2
    # ======================================================

    def publish_markers(self, scan, corners):

        markers = MarkerArray()

        clear = Marker()

        clear.header = scan.header
        clear.ns = "landmark_detector"
        clear.action = Marker.DELETEALL

        markers.markers.append(clear)

        for i, corner in enumerate(corners):

            marker = Marker()

            marker.header = scan.header
            marker.ns = "geometric_corners"

            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = float(corner[0])
            marker.pose.position.y = float(corner[1])
            marker.pose.position.z = 0.0

            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.12
            marker.scale.y = 0.12
            marker.scale.z = 0.12

            marker.color.r = 1.0
            marker.color.g = 0.1
            marker.color.b = 0.1
            marker.color.a = 1.0

            markers.markers.append(marker)

        self.marker_pub.publish(markers)

    # ======================================================
    # 11. CALLBACK PRINCIPAL
    # ======================================================

    def scan_callback(self, scan):

        # ==========================================
        # 1. Agrupar pontos
        # ==========================================

        clusters = self.get_clusters(scan)

        # ==========================================
        # 2. Identificar segmentos de reta
        # ==========================================

        all_cluster_lines = [self.split_lines(cluster) for cluster in clusters]
        total_lines = sum(len(lines) for lines in all_cluster_lines)
        clusters_with_multiple_lines = sum(
            len(lines) >= 2 for lines in all_cluster_lines
        )

        # ==========================================
        # 3. Detectar cantos
        # ==========================================

        corners = self.detect_corners(clusters, all_cluster_lines)

        # ==========================================
        # 4. Publicar
        # ==========================================

        self.publish_landmarks(scan, corners)

        self.publish_markers(scan, corners)

        # ==========================================
        # 5. Diagnostico
        # ==========================================

        self.scan_count += 1

        if self.scan_count % 30 == 0:

            self.get_logger().info(
                "\n"
                "========== DIAGNOSTICO ==========\n"
                f"Agrupamentos: {len(clusters)}\n"
                f"Segmentos de reta: {total_lines}\n"
                f"Agrupamentos com 2+ retas: "
                f"{clusters_with_multiple_lines}\n"
                f"Landmarks detectados: {len(corners)}\n"
                "================================="
            )

def main(args=None):

    rclpy.init(args=args)

    node = LandmarkDetector()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
