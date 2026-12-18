import os
import sys

from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    LogInfo,
    EmitEvent,
    OpaqueFunction,
    SetLaunchConfiguration,
)

from launch.event_handlers import OnProcessExit
from launch.events import Shutdown


from launch.launch_description_sources import (
    PythonLaunchDescriptionSource,
)

from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
)

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from ament_index_python.packages import (
    get_package_share_directory,
)


def generate_launch_description():

    # ============================================================
    # 1. CONFIGURACOES
    # ============================================================

    use_sim_time = LaunchConfiguration("use_sim_time")

    slam_method = LaunchConfiguration("slam_method")

    map_id = LaunchConfiguration("map")

    bringup_share = get_package_share_directory(
        "tcc_slam_bringup"
    )

    monitor_file = os.path.join(
        bringup_share,
        "launch",
        "readiness_monitor.py",
    )

    bootstrap_file = os.path.join(bringup_share, "scripts", "bootstrap_comum.py")
    landmark_detector_file = os.path.join(bringup_share, "scripts", "landmark_detector.py")
    ekf_map_builder_file = os.path.join(bringup_share, "scripts", "ekf_map_builder.py")
    mrpt_config = os.path.join(bringup_share, "config", "mrpt")

    nav2_params = PathJoinSubstitution([
        FindPackageShare("tcc_slam_bringup"),
        "config",
        "nav2_params.yaml",
    ])

    # ============================================================
    # 2. SIMULACAO E METODOS SLAM
    # ============================================================

    # A simulacao e compartilhada por todos os metodos de SLAM.
    # Iniciada uma unica vez neste launch; nao iniciar simulation.launch.py a parte.
    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, "launch", "simulation.launch.py")
        ),
        launch_arguments={
            "map": map_id,
            "incertezas": LaunchConfiguration("incertezas"),
            "uncertainty_seed": LaunchConfiguration("uncertainty_seed"),
            "headless": LaunchConfiguration("headless"),
        }.items(),
    )

    graph_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("mrpt_graphslam_2d"), "launch", "graphslam.launch.py")
        ),
        launch_arguments={
            "config_file": os.path.join(get_package_share_directory("mrpt_graphslam_2d"), "config", "ros_laser_odometry.ini"),
            "random_seed": LaunchConfiguration("slam_seed"),
            "output_directory": LaunchConfiguration("graph_output_directory"),
            "launch_rviz": "false",
        }.items(),
    )

    rbpf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("mrpt_rbpf_slam"), "launch", "rbpf_slam.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "ini_filename": os.path.join(mrpt_config, "rbpf_slam.ini"),
            "random_seed": LaunchConfiguration("slam_seed"),
            "config_file": os.path.join(mrpt_config, "rbpf_params.yaml"),
            "global_frame_id": "map",
            "odom_frame_id": "odom",
            "base_frame_id": "base_link",
            "sensor_source": "/scan",
            "launch_rviz": "false",
        }.items(),
    )

    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("mrpt_ekf_slam_2d"), "launch", "ekf_slam_2d.launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "ini_filename": os.path.join(mrpt_config, "ekf_slam.ini"),
            "global_frame_id": "map",
            "odom_frame_id": "odom",
            "base_frame_id": "base_link",
            "sensor_source": "/landmark_observations",
            "launch_rviz": "false",
        }.items(),
    )

    landmark_detector = ExecuteProcess(
        cmd=[sys.executable, landmark_detector_file, "--ros-args", "-p", "use_sim_time:=true"],
        output="screen", name="landmark_detector",
    )

    ekf_map_builder = ExecuteProcess(
        cmd=[sys.executable, ekf_map_builder_file, "--ros-args", "-p", "use_sim_time:=true"],
        output="screen", name="ekf_map_builder",
    )

    # ============================================================
    # 3. BOOTSTRAP COMUM
    # ============================================================

    bootstrap_process = ExecuteProcess(
        cmd=[
            sys.executable,
            bootstrap_file,
            "--method", slam_method,
        ],
        output="screen",
        name="bootstrap_comum",
    )

    # ============================================================
    # 4. MONITOR PRE-NAV2
    # ============================================================

    pre_nav_monitor = ExecuteProcess(
        cmd=[
            sys.executable,
            monitor_file,
            "--mode",
            "pre_nav",
            "--timeout", "150",
        ],
        output="screen",
        name="readiness_monitor_pre_nav",
    )

    # ============================================================
    # 4B. BLOQUEAR SLAM ATE A SIMULACAO ESTAR PRONTA
    # ============================================================

    # Este monitor espera clock, LiDAR, odometria e TF antes de iniciar qualquer SLAM.
    pre_slam_gate = ExecuteProcess(
        cmd=[
            sys.executable,
            monitor_file,
            "--mode", "pre_slam",
            "--node-name", "navigation_gate_pre_slam",
            "--timeout", "150",
        ],
        output="screen",
        name="navigation_gate_pre_slam",
    )

    # ============================================================
    # 5. SERVIDORES NAV2
    # ============================================================

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare("nav2_bringup"),
                "launch",
                "navigation_launch.py",
            ])
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": nav2_params,
            "autostart": "False",
        }.items(),
    )

    # ============================================================
    # 6. LIFECYCLE MANAGER
    # ============================================================

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": ParameterValue(LaunchConfiguration("autostart_nav2"), value_type=bool),
            "bond_timeout": 30.0,
            "node_names": [
                "controller_server",
                "smoother_server",
                "planner_server",
                "route_server",
                "behavior_server",
                "velocity_smoother",
                "collision_monitor",
                "bt_navigator",
                "waypoint_follower",
            ],
        }],
    )

    # ============================================================
    # 7. CALLBACK: FINALIZACAO DO BOOTSTRAP
    # ============================================================

    def apos_bootstrap(event, context):

        # O script deve retornar codigo 0 em caso de sucesso.
        # Qualquer outro codigo interrompe a inicializacao.

        if event.returncode != 0:

            return [
                LogInfo(
                    msg=(
                        "ERRO: Bootstrap comum falhou. "
                        "Nav2 nao sera iniciado."
                    )
                ),

                EmitEvent(
                    event=Shutdown(
                        reason="Falha no bootstrap comum."
                    )
                ),
            ]

        return [
            LogInfo(
                msg=(
                    "Bootstrap comum concluido. "
                    "Janela de movimento e repouso concluida."
                )
            ),

            LogInfo(
                msg="Iniciando monitor pre-Nav2..."
            ),

            pre_nav_monitor,
        ]

    bootstrap_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=bootstrap_process,
            on_exit=apos_bootstrap,
        )
    )

    # ============================================================
    # 8. CALLBACK: FINALIZACAO DO MONITOR PRE-NAV2
    # ============================================================

    def apos_monitor_pre_nav(event, context):

        if event.returncode != 0:

            return [
                LogInfo(
                    msg=(
                        "ERRO: Monitor pre-Nav2 falhou. "
                        "Inicializacao interrompida."
                    )
                ),

                EmitEvent(
                    event=Shutdown(
                        reason="Monitor pre-Nav2 terminou com erro."
                    )
                ),
            ]

        return [
            LogInfo(
                msg=(
                    "Mapa, relogio e TF verificados. "
                    "Iniciando Nav2..."
                )
            ),

            navigation_launch,

            lifecycle_manager,

        ]

    monitor_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=pre_nav_monitor,
            on_exit=apos_monitor_pre_nav,
        )
    )

    # ============================================================
    # 9. SELECAO DO METODO E FLUXO DE INICIALIZACAO
    # ============================================================

    def selecionar_inicializacao(context):
        metodo = slam_method.perform(context).strip().lower()
        arquivos = {
            "graph": [os.path.join(get_package_share_directory("mrpt_graphslam_2d"),
                                   "config", "ros_laser_odometry.ini")],
            "rbpf": [os.path.join(mrpt_config, "rbpf_slam.ini"),
                     os.path.join(mrpt_config, "rbpf_params.yaml")],
            "ekf": [os.path.join(mrpt_config, "ekf_slam.ini")],
        }
        if metodo not in arquivos:
            return [
                LogInfo(msg=f"ERRO: slam_method={metodo!r} invalido. Use graph, rbpf ou ekf."),
                EmitEvent(event=Shutdown(reason="Metodo SLAM desconhecido.")),
            ]
        ausentes = [arquivo for arquivo in arquivos[metodo] if not os.path.isfile(arquivo)]
        if ausentes:
            return [
                LogInfo(msg="ERRO: configuracoes MRPT ausentes: " + ", ".join(ausentes)),
                EmitEvent(event=Shutdown(reason="Configuracao de SLAM ausente.")),
            ]

        # Uma mesma semente experimental, geradores separados por processo.
        seed = max(0, int(LaunchConfiguration("uncertainty_seed").perform(context)))
        set_seed = SetLaunchConfiguration("slam_seed", str(seed))

        # Importante: apenas o metodo selecionado deve publicar /map e map->odom.
        if metodo == "rbpf":
            return [set_seed, LogInfo(msg="MRPT RBPF-SLAM selecionado"), rbpf_launch, bootstrap_process]
        if metodo == "ekf":
            return [LogInfo(msg="MRPT EKF-SLAM selecionado"),
                    landmark_detector, ekf_launch, ekf_map_builder, bootstrap_process]
        # Todos os metodos executam a MESMA janela de movimento.
        return [set_seed, LogInfo(msg="MRPT GraphSLAM selecionado"),
                graph_launch, bootstrap_process]

    def apos_gate_pre_slam(event, context):
        if event.returncode != 0:
            return [
                LogInfo(msg="ERRO: simulacao nao ficou pronta; SLAM nao sera iniciado."),
                EmitEvent(event=Shutdown(reason="Falha no gate pre-SLAM da navegacao.")),
            ]

        return [
            LogInfo(msg="Gazebo, sensores e TF prontos. Iniciando o SLAM selecionado..."),
            *selecionar_inicializacao(context),
        ]

    gate_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=pre_slam_gate,
            on_exit=apos_gate_pre_slam,
        )
    )

    # ============================================================
    # 10. LAUNCH DESCRIPTION
    # ============================================================

    return LaunchDescription([

        # --------------------------------------------------------
        # Argumentos
        # --------------------------------------------------------

        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="Utilizar relogio da simulacao",
        ),

        DeclareLaunchArgument(
            "slam_method",
            default_value="graph",
            description="Metodo de SLAM: graph, rbpf ou ekf",
        ),

        DeclareLaunchArgument(
            "map",
            default_value="1",
            description="Mapa utilizado na simulacao",
        ),

        # --------------------------------------------------------
        # Registrar eventos
        # --------------------------------------------------------

        DeclareLaunchArgument("incertezas", default_value="nao", choices=["sim", "nao"]),
        DeclareLaunchArgument("uncertainty_seed", default_value="-1"),
        DeclareLaunchArgument("graph_output_directory", default_value=""),
        DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("autostart_nav2", default_value="true", choices=["true", "false"]),

        bootstrap_handler,

        monitor_handler,

        # --------------------------------------------------------
        # Selecionar metodo e fluxo de inicializacao
        # --------------------------------------------------------

        gate_handler,

        simulation_launch,

        pre_slam_gate,

    ])
