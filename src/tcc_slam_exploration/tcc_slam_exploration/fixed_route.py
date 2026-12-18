#!/usr/bin/env python3
# TCC_ROUTE_END_V1
"""Controlador de rota de waypoints fixa, para o TCC de SLAM.

Usa as mesmas acoes Nav2 e os mesmos eventos analisados pelo projeto.
O arquivo de pontos e igual para todos os metodos SLAM de um mapa.
Nao le Ground Truth nem publica TF. Nao modifica o algoritmo de SLAM.

Nota cientifica: mesmos waypoints != trajetorias reais identicas.
"""
from __future__ import annotations

import json
import hashlib
import math
import time
import uuid
from pathlib import Path

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rclpy.clock import Clock, ClockType
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from .validacao_chegada import validar_tf_chegada


class RotaFixa(Node):
    def __init__(self) -> None:
        super().__init__('fixed_route_runner')
        self.declare_parameter('map_id', 1)
        self.declare_parameter('route_file', '')
        self.declare_parameter('max_wait_wall_s', 120.0)
        self.declare_parameter('goal_timeout_sim_s', 60.0)
        self.declare_parameter('route_timeout_sim_s', 300.0)
        self.declare_parameter('cancel_timeout_wall_s', 5.0)
        self.declare_parameter('loop', False)

        self.map_id = int(self.get_parameter('map_id').value)
        path_param = str(self.get_parameter('route_file').value).strip()
        if path_param:
            self.route_file = Path(path_param).expanduser().resolve()
        else:
            share = Path(get_package_share_directory('tcc_slam_exploration'))
            self.route_file = share / 'routes' / f'mapa_{self.map_id}.json'
        if not self.route_file.is_file():
            raise FileNotFoundError(
                f'Rota para mapa {self.map_id} nao encontrada: {self.route_file}. '
                'Confirme a instalacao e execute colcon build --symlink-install.')
        raw_route = self.route_file.read_bytes()
        self.route_sha256 = hashlib.sha256(raw_route).hexdigest()
        config = json.loads(raw_route.decode('utf-8'))
        if int(config.get('mapa', -1)) != self.map_id:
            raise ValueError(f'Arquivo de rota nao corresponde ao mapa {self.map_id}.')
        if config.get('referencial') != 'map':
            raise ValueError('As rotas desta etapa devem usar referencial "map".')
        self.points = self._validate_points(config['waypoints'])
        self.loop = bool(self.get_parameter('loop').value or config.get('repetir', False))
        self.max_wait = float(self.get_parameter('max_wait_wall_s').value)
        self.goal_timeout = float(self.get_parameter('goal_timeout_sim_s').value)
        self.route_timeout = float(self.get_parameter('route_timeout_sim_s').value)
        self.cancel_timeout = float(self.get_parameter('cancel_timeout_wall_s').value)
        if (not all(map(math.isfinite, [self.max_wait, self.goal_timeout, self.route_timeout, self.cancel_timeout]))
                or self.max_wait <= 0 or self.goal_timeout < 0
                or self.route_timeout < 0 or self.cancel_timeout <= 0):
            raise ValueError('Tempos de espera devem ser positivos.')

        self.events_pub = self.create_publisher(String, '/exploration/events', 10)
        self.declare_parameter('require_event_ack', False)
        self.event_ack_required = bool(self.get_parameter('require_event_ack').value)
        self.event_token = uuid.uuid4().hex
        self.event_ack = False
        self.create_subscription(String, '/exploration/events_ack', self._event_ack_callback, 10)

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')

        self.map_ready = False
        self.current_index = 0
        self.goal_handle = None
        self.goal_start_sim = None
        self.goal_sent_id = None
        self.goal_cancellation_requested = False
        self.active = False
        self.completed = False
        self.failed = False
        self.failed_since = None
        self.started_sim = None
        self.start_wall = time.monotonic()
        self.last_notice_wall = 0.0
        self.laps = 0
        self.goal_retries = 0
        self.retry_at = None
        self.next_goal_at = None
        self.timeout_reason = None
        self.cancel_deadline = None
        self.goal_response_pending = False
        self.create_timer(0.5, self._tick)
        self.create_timer(0.5, self._wall_watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            f'Rota fixa carregada: mapa={self.map_id}, {len(self.points)} pontos, '
            f'loop={self.loop}, arquivo={self.route_file}')


    @staticmethod
    def _validate_points(raw):
        if not isinstance(raw, list) or not raw:
            raise ValueError('O arquivo precisa de uma lista nao vazia de waypoints.')
        points = []
        for index, item in enumerate(raw, 1):
            if not isinstance(item, dict) or 'x' not in item or 'y' not in item:
                raise ValueError(f'Waypoint {index}: informe x e y numericos.')
            x, y = float(item['x']), float(item['y'])
            yaw = float(item['yaw']) if 'yaw' in item else None
            if not all(map(math.isfinite, [x, y] + ([] if yaw is None else [yaw]))):
                raise ValueError(f'Waypoint {index} possui valor nao finito.')
            points.append((x, y, yaw))
        return points

    def _on_map(self, msg):
        if msg.info.width <= 0 or msg.info.height <= 0:
            return
        if msg.header.frame_id not in ('map', '/map'):
            return
        if not self.map_ready and any(cell >= 0 for cell in msg.data):
            self.map_ready = True
            self.get_logger().info('Mapa de ocupacao recebido e contem celulas conhecidas.')

    def now_sim(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _event(self, name, **details):
        evt = {'event': name, 'timestamp': self.now_sim(), 'mode': 'rota_fixa',
               'map_id': self.map_id, **details}
        msg = String()
        msg.data = json.dumps(evt, ensure_ascii=False)
        self.events_pub.publish(msg)
        self.get_logger().info(f'Evento: {name} | {details}')

    def _notice(self, message):
        now = time.monotonic()
        if now - self.last_notice_wall > 5.0:
            self.get_logger().info(message)
            self.last_notice_wall = now

    def _event_ack_callback(self, msg):
        if msg.data == self.event_token:
            self.event_ack = True

    def _event_ready(self):
        if not self.event_ack_required:
            return True
        if self.events_pub.get_subscription_count() < 2:
            return False
        if not self.event_ack:
            msg = String()
            msg.data = json.dumps({'event': 'EVENTS_READY_PROBE', 'timestamp': self.get_clock().now().nanoseconds / 1e9, 'token': self.event_token})
            self.events_pub.publish(msg)
            return False
        return True

    def _wall_watchdog(self):
        # Wall time is reserved for communication/initialization watchdogs.
        if self.completed:
            if self.failed and time.monotonic()-self.failed_since>2.0 and rclpy.ok():
                rclpy.shutdown()
            return
        if not self.active and time.monotonic()-self.start_wall>self.max_wait:
            self._fail("ROUTE_START_TIMEOUT", f"Nao ficou pronto em {self.max_wait:.0f}s reais.")
        elif self.timeout_reason is not None and time.monotonic()>=self.cancel_deadline:
            self._fail("ROUTE_FAILED", self.timeout_reason+"; cancelamento sem confirmacao")

    def _tick(self):
        if self.completed:
            # Sucesso: permanece vivo ate o executor observar ROUTE_COMPLETED.
            # Falha: sinaliza ao executor com codigo de saida nao zero.
            if self.failed and time.monotonic() - self.failed_since > 2.0:
                if rclpy.ok():
                    rclpy.shutdown()
            return
        now_sim = self.now_sim()
        if not self.active:
            if time.monotonic() - self.start_wall > self.max_wait:
                self._fail('ROUTE_START_TIMEOUT',
                           f'Nao ficou pronto em {self.max_wait:.0f}s reais.')
                return
            if now_sim <= 0.0:
                self._notice('Aguardando /clock...')
                return
            if not self.map_ready:
                self._notice('Aguardando mapa /map conhecido...')
                return
            if not self.nav.server_is_ready():
                self._notice('Aguardando action /navigate_to_pose...')
                return
            if not self.tf_buffer.can_transform('map', 'base_link', Time()):
                self._notice('Aguardando TF map -> base_link...')
                return
            if not self._event_ready():
                self._notice('Aguardando confirmacao de eventos...')
                return
            self._event('ROUTE_LOADED', waypoints=len(self.points), loop=self.loop, route_file=self.route_file.name)
            self.active = True
            self.started_sim = now_sim
            self._event('ROUTE_STARTED', waypoints=len(self.points),
                        route_sha256=self.route_sha256)
            self._send_next_goal()
            return

        if self.timeout_reason is not None:
            if time.monotonic() >= self.cancel_deadline:
                self._fail('ROUTE_FAILED', self.timeout_reason + '; cancelamento sem confirmacao')
            return

        if self.route_timeout > 0 and now_sim - self.started_sim >= self.route_timeout:
            self._begin_timeout('ROUTE_TIMEOUT', 'route_timeout')
            return
        if (self.goal_timeout > 0 and self.goal_start_sim is not None
                and now_sim - self.goal_start_sim >= self.goal_timeout):
            self._begin_timeout('GOAL_TIMEOUT', 'goal_timeout')
            return

        if self.next_goal_at is not None:
            if now_sim >= self.next_goal_at:
                self.next_goal_at = None
                self._send_next_goal()
            return

        if self.retry_at is not None:
            if now_sim >= self.retry_at:
                self.retry_at = None
                self._send_next_goal()
            return

    def _begin_timeout(self, event, reason):
        self.timeout_reason = reason
        self.cancel_deadline = time.monotonic() + self.cancel_timeout
        self.retry_at = None
        self.goal_cancellation_requested = True
        self._event(event, goal_id=self.goal_sent_id,
                    waypoint_index=self.current_index + 1, reason=reason)
        if self.goal_handle is not None:
            self._request_cancel(self.goal_handle)
        elif not self.goal_response_pending:
            self._fail('ROUTE_FAILED', reason + '; sem objetivo ativo')

    def _request_cancel(self, handle):
        try:
            handle.cancel_goal_async()
        except Exception as ex:
            self.get_logger().error(f'Falha ao solicitar cancelamento: {ex}')

    def _pose(self, index):
        x, y, yaw = self.points[index]
        if yaw is None:
            if index + 1 < len(self.points):
                nx, ny, _ = self.points[index + 1]
                yaw = math.atan2(ny-y, nx-x)
            elif len(self.points) >= 2:
                px, py, _ = self.points[index-1]
                yaw = math.atan2(y-py, x-px)
            else:
                yaw = 0.0
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw/2)
        pose.pose.orientation.w = math.cos(yaw/2)
        return pose

    def _send_next_goal(self):
        if self.completed:
            return
        if self.current_index >= len(self.points):
            self.laps += 1
            self._event('ROUTE_LAP_COMPLETED', lap=self.laps,
                        waypoints=len(self.points))
            if not self.loop:
                self.completed = True
                self._event('ROUTE_COMPLETED', lap=self.laps,
                            elapsed_sim_s=self.now_sim()-self.started_sim)
                self.get_logger().info('Rota concluida. Aguardando o executor finalizar a gravacao.')
                return
            self.current_index = 0

        if not self.nav.server_is_ready():
            self._fail('ROUTE_FAILED', 'Action Nav2 indisponivel durante rota.')
            return
        index = self.current_index
        x, y, _ = self.points[index]
        self.goal_sent_id = self.laps * len(self.points) + index + 1
        if self.goal_retries == 0:
            self.goal_start_sim = self.now_sim()
        self.goal_cancellation_requested = False
        goal = NavigateToPose.Goal()
        goal.pose = self._pose(index)
        try:
            fut = self.nav.send_goal_async(goal)
            self.goal_response_pending = True
        except Exception as ex:
            self._fail('GOAL_ERROR', str(ex))
            return
        self._event('GOAL_SENT' if self.goal_retries == 0 else 'GOAL_RETRY_SENT', goal_id=self.goal_sent_id,
                    waypoint_index=index+1, x=x, y=y, lap=self.laps+1)
        fut.add_done_callback(self._on_goal_response)

    def _on_goal_response(self, future):
        self.goal_response_pending = False
        try:
            handle = future.result()
        except Exception as ex:
            self._fail('GOAL_ERROR', str(ex))
            return
        if self.completed or self.timeout_reason is not None:
            if handle.accepted:
                self.goal_handle = handle
                self._request_cancel(handle)
                if not self.completed:
                    handle.get_result_async().add_done_callback(self._on_goal_result)
            elif not self.completed:
                self._fail('ROUTE_FAILED', self.timeout_reason + '; objetivo rejeitado')
            return
        if not handle.accepted:
            self._fail('GOAL_REJECTED', 'Nav2 rejeitou waypoint.')
            return
        self.goal_handle = handle
        self._event('GOAL_ACCEPTED', goal_id=self.goal_sent_id,
                    waypoint_index=self.current_index+1)
        handle.get_result_async().add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future):
        if self.completed:
            return
        try:
            response = future.result()
            status = response.status
            code = int(getattr(response.result, "error_code", 0))
            detail = str(getattr(response.result, "error_msg", ""))
        except Exception as ex:
            self._fail('GOAL_ERROR', str(ex))
            return
        self.goal_handle = None
        if self.timeout_reason is not None:
            self._fail('ROUTE_FAILED', f'{self.timeout_reason}; status terminal={status}')
            return
        x, y, _ = self.points[self.current_index]
        if status == GoalStatus.STATUS_SUCCEEDED:
            ok, evidence = validar_tf_chegada(self, self.tf_buffer, 'map', 'base_link', x, y)
            if not ok:
                # A discrepancia pode ser um erro do Nav2 ou um salto do SLAM.
                # Registrar como inconclusivo; jamais pular o waypoint.
                self._event('NAV2_RESULT_INCONSISTENT', goal_id=self.goal_sent_id,
                            waypoint_index=self.current_index+1, **evidence)
                self._fail('ROUTE_FAILED', evidence['reason'])
                return
            self._event('GOAL_REACHED', goal_id=self.goal_sent_id,
                        waypoint_index=self.current_index+1, **evidence)
            self.goal_retries = 0
            self.current_index += 1
            self.goal_start_sim = None
            if self.current_index >= len(self.points) and not self.loop:
                self._send_next_goal()
            else:
                # Nao encadear nova action no callback anterior: dar tempo ao
                # Nav2 para concluir halt/limpeza do planejamento precedente.
                self.next_goal_at = self.now_sim() + 1.0
        elif status == GoalStatus.STATUS_CANCELED:
            self._fail('GOAL_CANCELLED', 'Nav2 cancelou objetivo.')
        elif status == GoalStatus.STATUS_ABORTED and code in (102, 103) and self.goal_retries < 2:
            self.goal_retries += 1
            self._event('GOAL_TF_RETRY' if code == 102 else 'GOAL_INVALID_PATH_RETRY', goal_id=self.goal_sent_id, waypoint_index=self.current_index+1, attempt=self.goal_retries, error_code=code, error_msg=detail)
            self.retry_at = self.now_sim() + 2.0
        else:
            self._fail('GOAL_FAILED', f'Nav2 status={status}, error_code={code}, error_msg={detail}')

    def _fail(self, event, detail):
        self._event(event, goal_id=self.goal_sent_id,
                    waypoint_index=self.current_index+1, reason=detail)
        if event != 'ROUTE_FAILED':
            self._event('ROUTE_FAILED', goal_id=self.goal_sent_id,
                        waypoint_index=self.current_index+1, reason=detail)
        self.get_logger().error(detail)
        self.completed = True
        self.failed = True
        self.failed_since = time.monotonic()
        # O proprio processo sai com codigo 1 para nao registrar como
        # experimento valido uma rota interrompida.


def main(args=None):
    rclpy.init(args=args)
    node = None
    failed = False
    try:
        node = RotaFixa()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            failed = node.failed
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if failed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
