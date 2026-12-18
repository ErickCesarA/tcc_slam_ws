#!/usr/bin/env python3
# TCC_ROUTE_END_V1
# TCC_AQUISICAO_INTERVALO_MONITOR_V1

import argparse
import json
import hashlib
import os
import math
import xml.etree.ElementTree as ET
import signal
import platform
import sys
import subprocess
import time
from pathlib import Path

from experimento_paths import nome_experimento, checar_id_disponivel

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy,
)

from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose


TOPICOS = [
    "/clock",
    "/scan",
    "/odom",
    "/ground_truth/odom",
    "/imu/data",
    "/tf",
    "/tf_static",
    "/map",
    "/cmd_vel",
    "/cmd_vel_nav",
    "/cmd_vel_smoothed",
    "/exploration/events",
]


# Os topicos de comando continuam sendo gravados, mas nao sao pre-requisitos
# para iniciar a movimentacao (podem surgir somente durante a navegacao).
TOPICOS_PRONTIDAO = (
    "/clock", "/scan", "/odom", "/ground_truth/odom", "/imu/data",
    "/tf", "/tf_static", "/map", "/exploration/events",
)
VERSAO_AQUISICAO = "intervalo_monitor_v1"
TOPICOS_RAW = ("/raw/scan", "/raw/imu/data", "/raw/odom", "/raw/tf", "/sensor_uncertainty/status")


def salvar_json_atomico(caminho, objeto):
    caminho = Path(caminho)
    temporario = caminho.with_name(caminho.name + ".tmp")
    temporario.write_text(
        json.dumps(objeto, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    temporario.replace(caminho)


class MonitorExperimento(Node):

    def __init__(self, movimentacao="fronteiras"):
        super().__init__("monitor_experimento")

        self.tempo_simulado = None
        self.tempo_inicial = None
        self.ultimo_clock = None
        self.erro_clock = False
        self.rota_concluida = False
        self.rota_falhou = False
        self.rota_erro = None
        self.tempo_fim_rota = None
        self.tempo_inicio_exploracao = None
        self.status_incertezas = None
        self.create_subscription(String, "/sensor_uncertainty/status", self.status_sensor_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.movimentacao = movimentacao
        self.coletando_eventos = False
        self.eventos_monitor = []
        self.event_ack_pub = self.create_publisher(String, "/exploration/events_ack", 10)
        self.erro_eventos = None

        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            "/navigate_to_pose",
        )

        clock_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        event_qos = QoSProfile(
            depth=1000,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )

        # Anuncia o tipo do topico ANTES de iniciar a rosbag. Nao publica
        # eventos artificiais: permite ao recorder descobrir a assinatura
        # sem depender do nascimento do Frontier Explorer / fixed_route.
        self.event_probe = self.create_publisher(
            String,
            "/exploration/events",
            QoSProfile(depth=10,
                       reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE),
        )

        self.create_subscription(
            Clock,
            "/clock",
            self.clock_callback,
            clock_qos,
        )

        self.create_subscription(
            String,
            "/exploration/events",
            self.event_callback,
            event_qos,
        )

    def status_sensor_callback(self, msg):
        try:
            status = json.loads(msg.data)
            if isinstance(status, dict): self.status_incertezas = status
        except (ValueError, TypeError):
            self.get_logger().warning("Status sensorial invalido")

    def clock_callback(self, msg):

        atual = (
            msg.clock.sec
            + msg.clock.nanosec / 1e9
        )

        if (
            self.ultimo_clock is not None
            and atual < self.ultimo_clock - 0.001
        ):
            self.erro_clock = True

        self.ultimo_clock = atual
        self.tempo_simulado = atual

    def event_callback(self, msg):

        if not self.coletando_eventos:
            return

        try:
            evento = json.loads(msg.data)
            if not isinstance(evento, dict) or not isinstance(evento.get("event"), str):
                raise ValueError("Evento sem identificador")
        except (ValueError, TypeError):
            self.get_logger().warning("Evento JSON inválido.")
            return

        nome = evento["event"]
        if nome == "EVENTS_READY_PROBE":
            token = evento.get("token")
            if isinstance(token, str) and token:
                ack = String()
                ack.data = token
                self.event_ack_pub.publish(ack)
            return
        try:
            timestamp = float(evento["timestamp"])
            if not math.isfinite(timestamp) or timestamp < 0:
                raise ValueError("Timestamp invalido")
        except (KeyError, ValueError, TypeError):
            if nome in ("GOAL_SENT", "ROUTE_COMPLETED", "ROUTE_FAILED", "ROUTE_START_TIMEOUT"):
                self.erro_eventos = f"Evento {nome} sem timestamp simulado valido."
            self.get_logger().warning(f"Evento {nome} sem timestamp simulado valido.")
            return

        # Registro independente dos eventos reais recebidos pelo monitor.
        # Permite recuperar mensagens ausentes na rosbag sem sintetiza-las.
        self.eventos_monitor.append(evento)

        if nome == "ROUTE_COMPLETED":
            self.rota_concluida = True
            self.tempo_fim_rota = timestamp
            self.get_logger().info("ROTA COMPLETA: todos os waypoints atingidos.")
        elif nome in ("ROUTE_FAILED", "ROUTE_START_TIMEOUT"):
            self.rota_falhou = True
            self.rota_erro = evento.get("reason", nome)
            self.tempo_fim_rota = timestamp
        elif nome == "EXPLORATION_STARTED" and self.tempo_inicio_exploracao is None:
            self.tempo_inicio_exploracao = timestamp

        self.get_logger().info(f"Evento recebido: {nome}")

        if nome == "GOAL_SENT" and self.tempo_inicial is None:
            # No Frontier Explorer fornecido a contagem comeca em 1.
            # Nao iniciar silenciosamente pelo segundo objetivo.
            if timestamp <= 0 or (
                evento.get("goal_id") != 1 or (self.movimentacao == "rota_fixa" and evento.get("waypoint_index") != 1)
            ):
                self.erro_eventos = (
                    f"Primeiro GOAL_SENT invalido: goal_id={evento.get('goal_id')}, "
                    f"timestamp={timestamp}."
                )
                return
            self.tempo_inicial = timestamp
            self.get_logger().info("CRONÔMETRO INICIADO")
            self.get_logger().info(f"Inicio oficial simulado: {timestamp:.9f} s")

    def nav_disponivel(self):
        return self.nav_client.server_is_ready()


def iniciar_processo(comando, log=None):

    kwargs = {
        "start_new_session": True,
    }

    if log is not None:
        kwargs["stdout"] = log
        kwargs["stderr"] = subprocess.STDOUT

    return subprocess.Popen(
        comando,
        **kwargs,
    )


def encerrar_processo(processo):

    if processo is None:
        return

    if processo.poll() is not None:
        return

    try:
        os.killpg(
            processo.pid,
            signal.SIGINT,
        )

        processo.wait(timeout=15)

    except subprocess.TimeoutExpired:

        os.killpg(
            processo.pid,
            signal.SIGTERM,
        )

        try:
            processo.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(
                processo.pid,
                signal.SIGKILL,
            )
            processo.wait()


def aguardar_nav2(node, timeout=120):

    inicio = time.monotonic()

    while rclpy.ok():

        rclpy.spin_once(
            node,
            timeout_sec=0.2,
        )

        if node.nav_disponivel():
            return True

        if time.monotonic() - inicio > timeout:
            return False

    return False


def aguardar_gravador(node, gravador, timeout=30.0, estabilidade=1.0, extras=()):
    """Aguarda assinaturas do recorder no grafo ROS, nao apenas um PID.

    A janela estavel permite pre-gravacao; a cobertura real dos dados e
    conferida depois, na analise. A descoberta DDS de cada publisher real
    ainda pode variar, por isso o monitor tambem conserva os eventos.
    """
    limite = time.monotonic() + timeout
    estavel_desde = None
    ultimo_aviso = 0.0
    topicos = TOPICOS_PRONTIDAO + tuple(extras)
    faltantes = list(topicos)
    correspondencias = 0
    while rclpy.ok():
        if gravador.poll() is not None:
            raise RuntimeError("Rosbag2 encerrou antes da prontidao.")
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.erro_clock:
            raise RuntimeError("Retrocesso do /clock durante prontidao da rosbag.")
        faltantes = [
            topico for topico in topicos
            if not any(
                info.node_name == "rosbag2_recorder"
                for info in node.get_subscriptions_info_by_topic(topico)
            )
        ]
        # O publisher de anuncio deve estar ligado ao monitor e ao recorder.
        correspondencias = node.event_probe.get_subscription_count()
        agora = time.monotonic()
        pronto = not faltantes and correspondencias >= 2
        if pronto:
            if estavel_desde is None:
                estavel_desde = agora
            elif agora - estavel_desde >= estabilidade:
                return
        else:
            estavel_desde = None
        if agora >= limite:
            break
        if agora - ultimo_aviso >= 5.0:
            print(f"Aguardando assinaturas rosbag2: {faltantes}; "
                  f"matches de eventos={correspondencias}", flush=True)
            ultimo_aviso = agora
        # /clock chega em alta frequencia; nao consultar o grafo a cada tick.
        time.sleep(0.05)
    raise RuntimeError(
        f"Prontidao da rosbag nao confirmada em {timeout:g}s reais. "
        f"Topicos faltantes: {faltantes}; matches de eventos={correspondencias}."
    )


def registrar_proveniencia(workspace, sdf):
    """Verifica configuracoes instaladas e registra binarios efetivos.
    A bateria oficial exige commit limpo/tag e assinatura de todos os ensaios.
    """
    from ament_index_python.packages import get_package_share_directory, get_package_prefix
    pairs = {
        "mundo_sdf": ("tcc_slam_description", "worlds/" + sdf.name),
        "modelo_xacro": ("tcc_slam_description", "urdf/tcc_robot.urdf.xacro"),
        "nav2_yaml": ("tcc_slam_bringup", "config/nav2_params.yaml"),
        "navigation_launch": ("tcc_slam_bringup", "launch/navigation.launch.py"),
        "simulation_launch": ("tcc_slam_bringup", "launch/simulation.launch.py"),
        "readiness": ("tcc_slam_bringup", "launch/readiness_monitor.py"),
        "bootstrap": ("tcc_slam_bringup", "scripts/bootstrap_comum.py"),
        "landmark_detector": ("tcc_slam_bringup", "scripts/landmark_detector.py"),
        "ekf_map_builder": ("tcc_slam_bringup", "scripts/ekf_map_builder.py"),
        "ekf_ini": ("tcc_slam_bringup", "config/mrpt/ekf_slam.ini"),
        "rbpf_ini": ("tcc_slam_bringup", "config/mrpt/rbpf_slam.ini"),
        "rbpf_yaml": ("tcc_slam_bringup", "config/mrpt/rbpf_params.yaml"),
        "graph_ini": ("mrpt_graphslam_2d", "config/ros_laser_odometry.ini"),
        "graph_launch": ("mrpt_graphslam_2d", "launch/graphslam.launch.py"),
        "rbpf_launch": ("mrpt_rbpf_slam", "launch/rbpf_slam.launch.py"),
        "ekf_launch": ("mrpt_ekf_slam_2d", "launch/ekf_slam_2d.launch.py"),
        "perfil_sensorial": ("tcc_slam_uncertainty", "config/adverso.json"),
        **{f"rota_{i}": ("tcc_slam_exploration", f"routes/mapa_{i}.json") for i in range(1,5)},
    }
    def sha(p):
        return hashlib.sha256(p.read_bytes()).hexdigest()
    hashes, installed, paths = {}, {}, {}
    for name,(pkg,rel) in pairs.items():
        src = workspace/"src"/pkg/rel
        dst = Path(get_package_share_directory(pkg))/rel
        hashes[name],installed[name] = sha(src),sha(dst)
        paths[name] = str(dst.resolve())
        if hashes[name] != installed[name]:
            raise RuntimeError(f"Arquivo instalado diverge de src: {name}; recompile.")
    for pkg, module in (
        ("tcc_slam_uncertainty", "models"),
        ("tcc_slam_uncertainty", "sensor_uncertainty"),
        ("tcc_slam_exploration", "frontier_explorer"),
        ("tcc_slam_exploration", "fixed_route"),
        ("tcc_slam_exploration", "validacao_chegada"),
    ):
        # find_spec evita importar os modulos e iniciar nos ROS.
        from importlib.util import find_spec
        spec=find_spec(f"{pkg}.{module}")
        src=workspace/"src"/pkg/pkg/(module+".py")
        if spec is None or spec.origin is None:
            raise RuntimeError(f"Modulo instalado ausente: {pkg}.{module}")
        dst=Path(spec.origin)
        hashes[module],installed[module]=sha(src),sha(dst)
        paths[module]=str(dst.resolve())
        if hashes[module] != installed[module]:
            raise RuntimeError(f"Modulo instalado diverge de src: {module}; recompile.")
    binaries={}
    for pkg,exe in (
        ("mrpt_graphslam_2d","mrpt_graphslam_2d_node"),
        ("mrpt_rbpf_slam","mrpt_rbpf_slam"),
        ("mrpt_ekf_slam_2d","mrpt_ekf_slam_2d"),
        ("tcc_slam_ground_truth","ground_truth_odom"),
    ):
        dst=Path(get_package_prefix(pkg))/"lib"/pkg/exe
        binaries[pkg]={"path":str(dst.resolve()),"sha256":sha(dst)}
    git_rev = git_dirty = None
    try:
        git_rev=subprocess.run(["git","-C",str(workspace),"rev-parse","HEAD"],capture_output=True,text=True,check=True,timeout=5).stdout.strip()
        git_dirty=bool(subprocess.run(["git","-C",str(workspace),"status","--porcelain"],capture_output=True,text=True,check=True,timeout=5).stdout.strip())
    except (OSError,subprocess.SubprocessError):
        pass
    return {"git_commit":git_rev,"git_alteracoes_nao_commitadas":git_dirty,
            "hashes_configuracao_sha256":hashes,
            "hashes_configuracao_instalada_sha256":installed,
            "paths_configuracao_instalada":paths,"binarios_instalados":binaries,
            "ambiente":{"ros_distro":os.environ.get("ROS_DISTRO"),"rmw":os.environ.get("RMW_IMPLEMENTATION"),
                        "python":sys.version,"platform":platform.platform()},
            "hash_executor_sha256":sha(Path(__file__))}


def verificar_perfil_sensorial(node, adverso, seed):
    """Confere o perfil real do processo, nao apenas a flag do executor."""
    from ament_index_python.packages import get_package_share_directory
    limite = time.monotonic() + 15.0
    while rclpy.ok() and time.monotonic() < limite:
        rclpy.spin_once(node, timeout_sec=0.2)
        pubs = {t: node.get_publishers_info_by_topic(t) for t in ("/scan", "/odom", "/imu/data")}
        status = node.status_incertezas
        mode = "adverso" if adverso else "nominal"
        if status and all(len(pubs[t])==1 and pubs[t][0].node_name=="sensor_uncertainty" for t in pubs):
            if not all(status.get("count", {}).get(k,0)>0 for k in ("scan","imu","odom","tf_raw_odom")):
                continue
            path=Path(get_package_share_directory("tcc_slam_uncertainty"))/"config/adverso.json"
            sha=hashlib.sha256(path.read_bytes()).hexdigest()
            if status.get("mode")!=mode or status.get("seed")!=seed or status.get("profile_sha256")!=sha:
                raise RuntimeError("Modo/seed/hash do relay diverge do executor.")
            if any(node.count_publishers(t)!=1 for t in ("/raw/scan","/raw/odom","/raw/imu/data","/raw/tf")):
                continue
            return status
    raise RuntimeError('Perfil sensorial nao confirmado: publicadores ausentes, duplicados ou incompativeis.')


def verificar_seed_slam(node, metodo, seed):
    if metodo == "ekf":
        return None  # nao ha gerador estocastico explicitamente configurado
    from rcl_interfaces.srv import GetParameters
    from rcl_interfaces.msg import ParameterType
    target = "mrpt_graphslam_2d" if metodo == "graph" else "mrpt_rbpf_slam"
    client = node.create_client(GetParameters, f"/{target}/get_parameters")
    try:
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f"Servico de parametros ausente: {target}")
        req = GetParameters.Request()
        req.names = ["random_seed"]
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        result = future.result() if future.done() else None
        if (not result or len(result.values)!=1 or
                result.values[0].type!=ParameterType.PARAMETER_INTEGER or
                result.values[0].integer_value!=seed):
            raise RuntimeError(f"Seed efetiva do SLAM {target} diverge do plano.")
        return int(result.values[0].integer_value)
    finally:
        node.destroy_client(client)


def executar(numero, duracao, metodo, mapa, movimentacao, incertezas="nao", seed=None, experimento_nominal=None, somente_gravar=False):

    workspace = Path(__file__).resolve().parent

    adverso = incertezas == "sim"
    if seed is None:
        if adverso:
            raise ValueError("Seed adversa explicita obrigatoria.")
        seed=0
    if not 0 <= seed < 2**32:
        raise ValueError("Seed fora de uint32")
    identificador = f"{numero:03d}"
    checar_id_disponivel(workspace, numero)
    pasta_nome = nome_experimento(numero, metodo,
                                    None if movimentacao == "rota_fixa" else duracao, mapa)

    print(f"Metodo de SLAM informado: {metodo}")
    if movimentacao == "rota_fixa":
        print("Duracao: determinada pelo evento ROUTE_COMPLETED; --duracao ignorada.")
    else:
        print(f"Duracao planejada: {duracao:g} s simulados")
    print(f"Mapa declarado: {mapa}")
    print(f"Pasta do experimento: {pasta_nome}")
    print(f"Movimentacao: {movimentacao}")

    # Confere o arquivo de cenário cadastrado (não verifica o Gazebo em execução).
    nome_sdf = "tcc_world.sdf" if mapa == 1 else f"tcc_world_{mapa}.sdf"
    sdf = workspace / "src" / "tcc_slam_description" / "worlds" / nome_sdf
    if not sdf.is_file():
        raise FileNotFoundError(f"Arquivo SDF do mapa {mapa} não encontrado: {sdf}")
    elem = ET.parse(sdf).find("world")
    if elem is None or not elem.get("name"):
        raise ValueError(f"SDF sem nome interno do mundo: {sdf}")
    world_name = elem.get("name")

    rota_hash = None
    if movimentacao == "rota_fixa":
        rota = (workspace / "src" / "tcc_slam_exploration" / "routes"
                / f"mapa_{mapa}.json")
        if not rota.is_file():
            raise FileNotFoundError(
                f"Rota do mapa {mapa} nao encontrada em {rota}. "
                "Instale os arquivos JSON antes de executar.")
        config_rota = json.loads(rota.read_text(encoding="utf-8"))
        if (int(config_rota.get("mapa", -1)) != mapa
                or config_rota.get("referencial") != "map"
                or not config_rota.get("waypoints")
                or config_rota.get("repetir", False)):
            raise ValueError(f"Arquivo de rota invalido: {rota}")
        rota_hash = hashlib.sha256(rota.read_bytes()).hexdigest()

    pasta = (
        workspace
        / "bags"
        / pasta_nome
        / "dados"
    )

    bag = pasta / "ground_truth"

    if bag.exists():
        raise RuntimeError(
            f"A gravação já existe: {bag}\n"
            "Escolha outro número de experimento."
        )

    pasta.mkdir(
        parents=True,
        exist_ok=True,
    )

    rclpy.init()

    node = MonitorExperimento(movimentacao)

    gravador = None
    explorador = None

    arquivo_log = None
    concluido = False
    fim_oficial = None
    fim_observado = None
    sem_objetivo = False
    status_inicio = None

    try:

        print("\nAguardando Nav2...")

        if not aguardar_nav2(node):
            raise RuntimeError(
                "Nav2 não ficou disponível."
            )

        print("Nav2 disponível.")

        print("Aguardando relógio simulado...")

        inicio_espera = time.monotonic()

        while node.tempo_simulado is None:

            rclpy.spin_once(
                node,
                timeout_sec=0.2,
            )

            if time.monotonic() - inicio_espera > 30:
                raise RuntimeError(
                    "Não foi possível receber /clock."
                )

        print("Relógio recebido.")
        status_inicio = verificar_perfil_sensorial(node, adverso, seed)
        seed_slam = verificar_seed_slam(node, metodo, seed)
        print(f"Perfil sensorial confirmado: {incertezas}; seed={seed if adverso else 'N/A'}", flush=True)

        # Metadata explicita; o rosbag por si so nao informa com seguranca
        # qual metodo estava ativo.
        bootstrap_path=os.environ.get("TCC_BOOTSTRAP_REPORT")
        bootstrap=json.loads(Path(bootstrap_path).read_text()) if bootstrap_path else None
        if bootstrap_path and (bootstrap.get("status")!="ok" or bootstrap.get("method")!=metodo):
            raise RuntimeError("Bootstrap comum nao confirmado.")
        salvar_json_atomico(pasta.parent / "manifest.json", {
                "experimento": identificador,
                "slam_method": metodo,
                "duracao_configurada_s": None if movimentacao == "rota_fixa" else duracao,
                "criterio_encerramento": "route_completed" if movimentacao == "rota_fixa" else "duracao_simulada",
                "map_id": mapa,
                "world_name": world_name,
                "modo_experimento": movimentacao,
                "rota_id": mapa if movimentacao == "rota_fixa" else None,
                "rota_sha256": rota_hash,
                "perfil_sensores": "adverso" if adverso else "nominal",
                "incertezas": adverso,
                "seed_incertezas": seed if adverso else None,
                "seed_experimental": seed,
                "seed_slam_efetiva": seed_slam,
                "bootstrap": bootstrap,
                "versao_protocolo": "relay_sensorial_comum_v1",
                "registro_pre_bootstrap": False,
                "perfil_sensorial_sha256": status_inicio.get("profile_sha256") if adverso else None,
                "perfil_sensorial_parametros": status_inicio.get("profile") if adverso else None,
                "hashes_codigo_incertezas_sha256": {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in (workspace/"src/tcc_slam_uncertainty/tcc_slam_uncertainty").glob("*.py")} if adverso else None,
                "status_sensorial_inicial": status_inicio,
                "consumidores_sensores_antes_gravacao": {t: sorted({info.node_name for info in node.get_subscriptions_info_by_topic(t)}) for t in ("/scan","/odom","/imu/data")},
                "experimento_nominal": experimento_nominal if adverso else None,
                "nome_pasta": pasta_nome,
                "versao_aquisicao": VERSAO_AQUISICAO,
                "estado_execucao": "iniciado",
                **registrar_proveniencia(workspace, sdf),
            })

        arquivo_log = open(
            pasta / "gravacao.log",
            "w",
        )

        comando_bag = [
            "ros2",
            "bag",
            "record",
            "-s", "mcap",
            "--output",
            str(bag),
            "--topics",
            *TOPICOS,
            *TOPICOS_RAW,
            "/plan", "/global_costmap/costmap", "/local_costmap/costmap",
            *(["/feedback/graphslam_stats", "/feedback/robot_position"] if metodo == "graph" else []),
            *(["/particlecloud", "/rbpf/pose_at_update"] if metodo == "rbpf" else []),
            *(["/landmark_observations", "/data_association_viz", "/state_viz", "/ekf/pose_at_update", "/ekf/map_builder_status"] if metodo == "ekf" else []),
        ]

        print("\nIniciando rosbag2...")

        gravador = iniciar_processo(
            comando_bag,
            arquivo_log,
        )

        # Confirmacao do grafo ROS antes de iniciar a movimentacao.
        # O tempo de prontidao nao integra a duracao experimental.
        diagnosticos = {
            "graph": ("/feedback/graphslam_stats","/feedback/robot_position"),
            "rbpf": ("/particlecloud","/rbpf/pose_at_update"),
            "ekf": ("/landmark_observations","/ekf/pose_at_update","/ekf/map_builder_status"),
        }[metodo]
        aguardar_gravador(node, gravador, extras=TOPICOS_RAW+diagnosticos)
        print("Gravador iniciado.", flush=True)
        print("Gravador pronto: assinaturas essenciais confirmadas.", flush=True)

        if movimentacao == "rota_fixa":
            print(f"\nIniciando Rota Fixa do mapa {mapa}...")
            comando_movimentacao = [
                "ros2", "run", "tcc_slam_exploration", "fixed_route",
                "--ros-args", "-p", "use_sim_time:=true", "-p", "require_event_ack:=true",
                "-p", f"map_id:={mapa}",
            ]
        else:
            print("\nIniciando Frontier Explorer...")
            comando_movimentacao = [
                "ros2", "run", "tcc_slam_exploration", "frontier_explorer",
                "--ros-args", "-p", "use_sim_time:=true", "-p", "require_event_ack:=true",
            ]

        node.coletando_eventos = True
        explorador = iniciar_processo(comando_movimentacao)

        inicio_espera = time.monotonic()

        while node.tempo_inicial is None:

            rclpy.spin_once(
                node,
                timeout_sec=0.2,
            )

            if node.erro_clock:
                raise RuntimeError(
                    "Retrocesso detectado no relógio simulado."
                )

            if node.erro_eventos:
                raise RuntimeError(node.erro_eventos)
            if gravador.poll() is not None:
                raise RuntimeError("Rosbag2 encerrou antes do primeiro objetivo.")
            if node.rota_falhou:
                raise RuntimeError(f"Rota fixa falhou antes de iniciar: {node.rota_erro}")
            if explorador.poll() is not None:
                raise RuntimeError(
                    "Controlador de movimentacao encerrou antes do primeiro objetivo."
                )

            # Se a exploracao nao encontra NENHUM objetivo em uma
            # janela de duracao nominal, trata-se de um resultado observado.
            # Usa EXPLORATION_STARTED real como origem somente nesse caso.
            if (movimentacao == "fronteiras" and
                    node.tempo_inicio_exploracao is not None and
                    node.tempo_simulado is not None and
                    node.tempo_simulado >= node.tempo_inicio_exploracao + duracao and
                    (node.tempo_inicial is None or node.tempo_inicial > node.tempo_inicio_exploracao + duracao)) :
                sem_objetivo = True
                node.tempo_inicial = node.tempo_inicio_exploracao
                fim_oficial = node.tempo_inicial + duracao
                fim_observado = node.tempo_simulado
                concluido = True
                print("EXPLORACAO SEM OBJETIVO durante janela completa; preservando dados.", flush=True)
                break
            limite_inicio = max(120., 5*duracao+60) if movimentacao=="fronteiras" else 120.
            if time.monotonic() - inicio_espera > limite_inicio:
                raise RuntimeError("Nenhum inicio experimental verificavel dentro do limite real.")

        if node.erro_eventos:
            raise RuntimeError(node.erro_eventos)
        print(f"\nExperimento {identificador} iniciado.", flush=True)
        print(f"inicio_simulado_s={node.tempo_inicial:.9f}", flush=True)

        if movimentacao == "rota_fixa":
            print("Aguardando evento terminal da rota (limites do fixed_route preservados).")
        else:
            print(f"Duração: {duracao} segundos simulados.")

        ultimo_relatorio = -1

        while rclpy.ok() and not sem_objetivo:

            rclpy.spin_once(
                node,
                timeout_sec=0.2,
            )

            if node.erro_clock:
                raise RuntimeError(
                    "Relógio simulado retrocedeu."
                )

            if node.erro_eventos:
                raise RuntimeError(node.erro_eventos)
            if node.rota_falhou:
                if movimentacao != "rota_fixa":
                    raise RuntimeError(f"Trajetoria fixa interrompida: {node.rota_erro}")
                if gravador.poll() is not None or node.tempo_fim_rota is None:
                    raise RuntimeError("Falha de aquisicao no encerramento da rota.")
                # Intervalo real da tentativa, sem fingir ROUTE_COMPLETED.
                fim_oficial = node.tempo_fim_rota
                final_gravacao = time.monotonic()+1.0
                while rclpy.ok() and time.monotonic()<final_gravacao:
                    rclpy.spin_once(node, timeout_sec=0.1)
                    if gravador.poll() is not None: raise RuntimeError("Gravador encerrou durante drenagem.")
                fim_observado = node.tempo_simulado
                concluido = True # aquisicao encerrada, nao sucesso da rota
                print(f"FALHA FUNCIONAL DE ROTA: {node.rota_erro}; preservando intervalo.", flush=True)
                break
            if movimentacao == "rota_fixa" and node.rota_concluida:
                concluido = True
                print("Todos os waypoints concluídos com sucesso.", flush=True)
                # Pequeno intervalo para rosbag receber e gravar ROUTE_COMPLETED.
                final_gravacao = time.monotonic() + 1.0
                while time.monotonic() < final_gravacao and rclpy.ok():
                    rclpy.spin_once(node, timeout_sec=0.1)
                fim_oficial = node.tempo_fim_rota
                fim_observado = node.tempo_simulado
                if node.erro_clock or node.erro_eventos or node.rota_falhou or gravador.poll() is not None:
                    concluido = False
                    raise RuntimeError("Falha temporal ou de eventos no fim da rota.")
                break
            if explorador.poll() is not None:
                raise RuntimeError(
                    "Controlador de movimentacao encerrou inesperadamente."
                )

            if gravador.poll() is not None:
                raise RuntimeError(
                    "Rosbag2 encerrou inesperadamente."
                )

            if node.tempo_simulado is None:
                continue

            decorrido = (
                node.tempo_simulado
                - node.tempo_inicial
            )

            if decorrido < 0:
                raise RuntimeError(
                    "Tempo experimental negativo."
                )

            intervalo = int(decorrido // 10)

            if intervalo > ultimo_relatorio:

                ultimo_relatorio = intervalo

                if movimentacao == "rota_fixa":
                    print(f"Tempo da rota: {decorrido:.1f} s simulados; "
                          "aguardando waypoint final", flush=True)
                else:
                    print(f"Tempo simulado: {decorrido:.1f}/{duracao:.1f} s", flush=True)

            if movimentacao == "fronteiras" and decorrido >= duracao:
                fim_oficial = node.tempo_inicial + duracao
                fim_observado = node.tempo_simulado
                concluido = True
                break

        print("\nEncerrando movimentação...")

    finally:

        try:
            encerrar_processo(explorador)
            # Drena mensagens que estavam em transito ao encerrar a
            # movimentacao, sem estender o intervalo oficial da analise.
            if concluido and rclpy.ok() and gravador is not None and gravador.poll() is None:
                limite_dreno = time.monotonic() + 0.5
                while rclpy.ok() and time.monotonic() < limite_dreno:
                    rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            try:
                encerrar_processo(gravador)
            finally:
                if arquivo_log is not None:
                    arquivo_log.close()
                node.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()

    if not concluido:
        raise RuntimeError(
            "Experimento interrompido."
        )

    if node.erro_eventos or node.erro_clock:
        raise RuntimeError(node.erro_eventos or "Retrocesso do /clock no encerramento.")
    if not (bag / "metadata.yaml").is_file():
        raise RuntimeError("Rosbag sem metadata.yaml apos encerramento do gravador.")
    if (node.tempo_inicial is None or fim_oficial is None or fim_observado is None
            or not all(math.isfinite(t) for t in (node.tempo_inicial, fim_oficial, fim_observado))
            or fim_oficial <= node.tempo_inicial):
        raise RuntimeError("Intervalo experimental oficial invalido.")

    # Guarda os timestamps reais e a copia independente de eventos ANTES
    # da analise. Nunca inventa um evento GOAL_SENT ausente.
    manifest_path = pasta.parent / "manifest.json"
    journal_path = pasta.parent / "eventos_monitor.json"
    salvar_json_atomico(journal_path, {"versao": 1, "eventos": node.eventos_monitor})
    metadados = json.loads(manifest_path.read_text(encoding="utf-8"))
    metadados.update({
        "estado_execucao": "gravacao_concluida",
        "inicio_simulado_s": node.tempo_inicial,
        "fim_previsto_simulado_s": fim_oficial,
        "fim_observado_simulado_s": fim_observado,
        "duracao_observada_s": (fim_oficial - node.tempo_inicial
                                if movimentacao == "rota_fixa" else duracao),
        "rota_concluida": bool(node.rota_concluida and not node.rota_falhou) if movimentacao == "rota_fixa" else None,
        "inicio_evento_tipo": "EXPLORATION_STARTED" if sem_objetivo else "GOAL_SENT",
        "inicio_exploracao_s": node.tempo_inicio_exploracao,
        "resultado_operacional": ("rota_concluida_nav2" if node.rota_concluida and not node.rota_falhou else "falha_funcional") if movimentacao=="rota_fixa" else ("sem_objetivo" if sem_objetivo else "janela_concluida"),
        "motivo_encerramento": node.rota_erro if node.rota_falhou else ("sem_objetivo" if sem_objetivo else ("ROUTE_COMPLETED" if movimentacao=="rota_fixa" else "duracao_simulada")),
        "criterio_encerramento": "route_failed" if node.rota_falhou else metadados["criterio_encerramento"],
        "causa_raiz": "indeterminada" if node.rota_falhou or sem_objetivo else None,
        "status_sensorial_final": node.status_incertezas,
        "ambiente_ros_domain_id": os.environ.get("ROS_DOMAIN_ID","0"),
        "ambiente_gz_partition": os.environ.get("GZ_PARTITION"),
        "eventos_monitor_quantidade": len(node.eventos_monitor),
        "eventos_monitor_sha256": hashlib.sha256(journal_path.read_bytes()).hexdigest(),
    })
    salvar_json_atomico(manifest_path, metadados)
    print(f"Intervalo oficial: {node.tempo_inicial:.9f} a {fim_oficial:.9f} s; "
          f"clock final={fim_observado:.9f} s; eventos do monitor={len(node.eventos_monitor)}", flush=True)

    if somente_gravar:
        print("Gravacao concluida; analise adiada para apos a bateria.")
        return

    print("\nExecutando análise...")

    subprocess.run(
        [
            str(
                workspace
                / "analisar_experimento.sh"
            ),
            str(numero),
        ],
        check=True,
    )

    subprocess.run(["python3", str(workspace/"validar_incertezas.py"), str(numero)], check=True)
    # Validador escreve em arquivo proprio; nao altera o intervalo original.
    from experimento_paths import localizar_experimento
    _, resdir = localizar_experimento(workspace, numero)
    relatorio = json.loads((resdir/"validacao_sensorial.json").read_text())
    metadados["validacao_sensorial_preliminar"] = relatorio["status"]
    if relatorio["status"] != "ok":
        salvar_json_atomico(manifest_path, metadados)
        raise RuntimeError("Validacao sensorial preliminar falhou; dados preservados para diagnostico.")
    metadados["estado_execucao"] = "analisado"
    salvar_json_atomico(manifest_path, metadados)
    print(f"\nExperimento {identificador} concluído.")


def main():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "numero",
        type=int,
    )

    parser.add_argument(
        "--metodo",
        choices=["graph", "rbpf", "ekf"],
        required=True,
        help="Metodo SLAM ativo no navigation.launch.py",
    )

    parser.add_argument(
        "--duracao",
        type=float,
        default=600.0,
    )

    parser.add_argument(
        "--mapa",
        type=int,
        required=True,
        help="ID do mapa ativo no navigation.launch.py (ex.: 1 ou 2).",
    )

    parser.add_argument(
        "--movimentacao",
        choices=["fronteiras", "rota_fixa"],
        default="fronteiras",
        help="Modo de movimentacao (padrao: fronteiras).",
    )

    parser.add_argument("--incertezas", choices=["sim","nao"], default="nao")
    parser.add_argument("--seed-incertezas", type=int, default=None)
    parser.add_argument("--somente-gravar", action="store_true")
    parser.add_argument("--experimento-nominal", type=int, default=None)
    args = parser.parse_args()
    if args.incertezas == "sim" and args.seed_incertezas is None:
        parser.error("--seed-incertezas obrigatoria no adverso")
    if args.seed_incertezas is not None and not 0 <= args.seed_incertezas < 2**32:
        parser.error("Seed fora de uint32")

    if args.numero < 0:
        parser.error(
            "O número do experimento deve ser não negativo."
        )

    if args.movimentacao == "fronteiras" and (not math.isfinite(args.duracao) or args.duracao <= 0):
        parser.error(
            "A duração deve ser positiva."
        )

    if not 1 <= args.mapa <= 4:
        parser.error("O número do mapa deve estar entre 1 e 4.")

    executar(
        args.numero,
        args.duracao,
        args.metodo,
        args.mapa,
        args.movimentacao,
        args.incertezas,
        args.seed_incertezas,
        args.experimento_nominal,
        args.somente_gravar,
    )


if __name__ == "__main__":

    try:
        main()

    except KeyboardInterrupt:
        print("\nExecução interrompida.")

    except Exception as erro:
        print(f"\nERRO: {erro}")
        raise SystemExit(1)
