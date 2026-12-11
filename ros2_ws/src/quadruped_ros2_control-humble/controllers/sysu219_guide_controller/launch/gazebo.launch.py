import hashlib
import json
import math
import os
import runpy
import subprocess
import sysconfig
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_prefix, get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    LogInfo,
    IncludeLaunchDescription,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def prepend_env_value(name, value):
    current_value = os.environ.get(name, "")
    if not current_value:
        return value
    if value in current_value.split(os.pathsep):
        return current_value
    return value + os.pathsep + current_value


def on_success(*actions):
    def on_exit(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=f'Gazebo 启动步骤失败（退出码 {event.returncode}），停止后续初始化。')]
        return list(actions)
    return on_exit


def optional_sensor_publishers(robot, directories):
    """Drop only unavailable ROS publishers, leaving the Gazebo sensor and ros2_control interfaces in place."""
    optional = {'libgazebo_ros_p3d.so', 'libgazebo_ros_imu_sensor.so'}
    missing = []
    for parent in robot.iter():
        for plugin in parent.findall('plugin'):
            library = plugin.get('filename')
            if library in optional and not any((folder / library).is_file() for folder in directories):
                parent.remove(plugin)
                missing.append(library)
    return missing


def require_hybrid_policy(model):
    manifest = model.with_suffix('.json')
    if not manifest.is_file():
        raise RuntimeError(f'结合版 PPO 缺少导出清单：{manifest}')
    fingerprints = {
        'ef3bfbb7be7b1350eca8b7ef3211e9070947c6635f78384e936877da3fce1825',  # 975 ms, 2/3 support
        '3320576f27f15e63d83b01b13b0f743e3f9c46b4e626a0e8adff40fc345c6d48',  # 650 ms, 1/2 support
        '9f517ad3d0bf8e566e2d365d17c1a3a455db3c4c644ad8711d7eedbb0403c055',  # 975 ms, with velocity
        '4e59ccf367ca6e9de22f18127448059f482187b8da137e26ea765398bc2b61bc',  # 650 ms, with velocity
    }
    try:
        info = json.loads(manifest.read_text(encoding='utf-8'))
        contract = json.dumps(info['contract'], separators=(',', ':'), sort_keys=True).encode()
        valid = (info['contract_sha256'] == hashlib.sha256(contract).hexdigest() in fingerprints
                 and hashlib.sha256(model.read_bytes()).hexdigest() == info['onnx_sha256'])
    except (KeyError, TypeError, ValueError) as error:
        raise RuntimeError(f'无法读取结合版 PPO 导出清单：{manifest}') from error
    if not valid:
        raise RuntimeError(f'结合版 PPO 策略与导出清单不匹配：{model}')


def add_grounded_safety_catch(model):
    # The harness acts at one point over the trunk. Translation and yaw are free.
    # Independent 8-deg stops bound combined tilt to about 11 deg in any direction.
    attach_z = '0.14'
    tilt_stop = str(math.radians(8.0))
    axes = (
        ('x', 'prismatic', '1 0 0'),
        ('y', 'prismatic', '0 1 0'),
        ('z', 'prismatic', '0 0 1'),
        ('yaw', 'revolute', '0 0 1'),
        ('pitch', 'revolute', '0 1 0'),
        ('roll', 'revolute', '1 0 0'),
    )
    parent = 'world'
    for axis_name, joint_type, direction in axes:
        child = 'base' if axis_name == 'roll' else f'harness_{axis_name}_link'
        if child != 'base':
            # Lightweight links are required by Gazebo Classic/ODE. They have no collisions.
            link = ET.SubElement(model, 'link', name=child)
            ET.SubElement(link, 'pose').text = f'0 0 {attach_z} 0 0 0'
            ET.SubElement(link, 'gravity').text = 'false'
            inertial = ET.SubElement(link, 'inertial')
            ET.SubElement(inertial, 'mass').text = '0.05'
            inertia = ET.SubElement(inertial, 'inertia')
            for component in ('ixx', 'iyy', 'izz'):
                ET.SubElement(inertia, component).text = '0.001'
        joint = ET.SubElement(model, 'joint', name=f'harness_{axis_name}', type=joint_type)
        ET.SubElement(joint, 'parent').text = parent
        ET.SubElement(joint, 'child').text = child
        if child == 'base':
            ET.SubElement(joint, 'pose').text = f'0 0 {attach_z} 0 0 0'
        axis = ET.SubElement(joint, 'axis')
        ET.SubElement(axis, 'xyz').text = direction
        if axis_name in ('pitch', 'roll'):
            stop = ET.SubElement(axis, 'limit')
            ET.SubElement(stop, 'lower').text = '-' + tilt_stop
            ET.SubElement(stop, 'upper').text = tilt_stop
        parent = child


def write_suspended_model(description, directory):
    # Keep the original URDF for robot_state_publisher and gazebo_ros2_control.
    urdf = directory / 'robot.urdf'
    urdf.write_text(description, encoding='utf-8')
    conversion = subprocess.run(
        ['gz', 'sdf', '-p', str(urdf)], capture_output=True, text=True, timeout=15,
    )
    if conversion.returncode != 0 or not conversion.stdout.strip():
        raise RuntimeError(f'吊装模型的 SDF 转换失败：{conversion.stderr.strip()}')
    sdf = ET.fromstring(conversion.stdout)
    model = sdf.find('./model')
    if model is None or model.find("./link[@name='base']") is None:
        raise RuntimeError('吊装模型未找到 Gazebo 合并后的 base link')
    add_grounded_safety_catch(model)
    path = directory / 'suspended_sysu219.sdf'
    # Humble's spawn_entity.py parses the file as a Unicode string with lxml.
    path.write_text(ET.tostring(sdf, encoding='unicode'), encoding='utf-8')
    return path


def launch_setup(context, *, suspended_stance_test=False):
    package_description = context.launch_configurations['pkg_description']
    init_height = context.launch_configurations['height']
    com_history_seconds = float(context.launch_configurations['com_history_seconds'])

    pkg_path = os.path.join(get_package_share_directory(package_description))
    leg_pd_prefix = get_package_prefix('leg_pd_controller')
    xacro_file = os.path.join(pkg_path, 'xacro', 'robot.xacro')

    robot_description = xacro.process_file(
        xacro_file,
        mappings={
            'GAZEBO': 'true',
            'CLASSIC': 'true',
        },
    ).toxml()

    root = ET.fromstring(robot_description)
    # Use the same exported Gazebo plugin paths as the Humble gzserver launch.
    from scripts import GazeboRosPaths
    _, exported, _ = GazeboRosPaths.get_paths()
    paths = [exported, os.environ.get('GAZEBO_PLUGIN_PATH', ''), os.environ.get('LD_LIBRARY_PATH', '')]
    plugin_dirs = [Path(part) for value in paths for part in value.split(os.pathsep) if part]
    plugin_dirs.extend([Path(get_package_prefix('gazebo_ros')) / 'lib',
                        Path('/usr/lib') / sysconfig.get_config_var('MULTIARCH') / 'gazebo-11/plugins'])
    missing = optional_sensor_publishers(root, plugin_dirs)

    policy = context.launch_configurations['policy']
    suspended = suspended_stance_test or context.launch_configurations['suspended_stance_test'] == 'true'
    trim_setting = context.launch_configurations['attitude_trim']
    supports_trim = policy == 'hybrid' and not suspended
    attitude_trim = trim_setting
    if trim_setting == 'auto':
        attitude_trim = 'simulate' if supports_trim else 'off'
    if suspended and policy != 'hybrid':
        raise RuntimeError('吊装测试需要 policy:=hybrid')
    guide_policy_args = []
    if policy in ('pure', 'smooth', 'local', 'hybrid', 'tracking', 'stand', 'slow_walk', 'history_slow_walk'):
        model, overlay = {
            'stand': (None, 'gazebo_stand_only.yaml'),
            'pure': ('pure_gait_ppo.onnx', 'pure_gait_ppo.yaml'),
            'smooth': ('pure_smooth_gait_ppo.onnx', 'pure_smooth_gait_ppo.yaml'),
            'local': ('pure_local_gait_ppo.onnx', 'pure_local_gait_ppo.yaml'),
            'hybrid': ('pure_hybrid_gait_ppo.onnx', 'pure_hybrid_gait_ppo.yaml'),
            'slow_walk': ('pure_slow_walk_ppo.onnx', 'pure_slow_walk_ppo.yaml'),
            'history_slow_walk': ('pure_history_slow_walk_ppo.onnx', 'pure_history_slow_walk_ppo.yaml'),
            'tracking': ('mpc_foot_tracker.onnx', 'mpc_tracking.yaml'),
        }[policy]
        policy_share = Path(get_package_share_directory('sysu219_guide_controller'))
        if model:
            model_path = policy_share / 'model' / model
            if not model_path.is_file():
                raise RuntimeError(f'策略 {policy} 尚无已导出的模型 {model}。请先完成对应任务的训练和导出。')
            if policy == 'local' and not model_path.with_suffix('.json').is_file():
                raise RuntimeError(f'策略 {policy} 缺少模型清单：{model_path.with_suffix(".json")}')
            if policy == 'hybrid':
                require_hybrid_policy(model_path)
            if policy in ('slow_walk', 'history_slow_walk'):
                bundle = runpy.run_path(str(Path(__file__).resolve().with_name('slow_walk_bundle.py')))
                bundle['require_slow_walk_bundle'](model_path.parent, policy)
        control = root.find("./gazebo/plugin[@name='gazebo_ros2_control']")
        if control is None:
            raise RuntimeError('SYSU219 description is missing its Gazebo ROS control plugin')
        overlay_path = Path(pkg_path) / 'config' / overlay
        if not overlay_path.is_file():
            raise RuntimeError(f'策略 {policy} 的参数文件缺失：{overlay_path}')
        ET.SubElement(control, 'parameters').text = str(overlay_path)
        if policy in ('smooth', 'local', 'hybrid', 'slow_walk', 'history_slow_walk'):
            guide_policy_args = ['--param-file', str(overlay_path)]

    # The encoder system and the optional physics recorder are separate classes in one library.
    physics_debug_path = os.path.join(get_package_prefix('sysu219_guide_controller'),
                                     'lib', 'sysu219_guide_controller', 'libsysu219_physics_debug.so')
    if root.findtext('./ros2_control/hardware/plugin') == 'sysu219_guide_controller/GazeboEncoderSystem' and not os.path.isfile(physics_debug_path):
        raise RuntimeError(f'机器人描述指定的 GazeboEncoderSystem 插件缺失：{physics_debug_path}。'
                           '请在本工作区启用 BUILD_GAZEBO_PHYSICS_DEBUG 并安装 gazebo_ros2_control 开发包。')
    diagnostics_status = '[PHYSICS_DEBUG] disabled'
    if policy in ('flat', 'tracking') and os.path.isfile(physics_debug_path):
        gazebo = ET.SubElement(root, 'gazebo')
        plugin = ET.SubElement(gazebo, 'plugin',
                               filename=physics_debug_path, name='sysu219_physics_debug')
        ros = ET.SubElement(plugin, 'ros')
        ET.SubElement(ros, 'namespace').text = '/gazebo'
        diagnostics_status = '[PHYSICS_DEBUG] plugin available; enabled by Csv_DebugMode'
    tuner = []
    launch_dir = Path(__file__).resolve().parent
    if supports_trim:
        # The scoring window only needs IMU and motion input, even without the force plugin.
        monitor = runpy.run_path(str(launch_dir / 'monitor_launch.py'))
        tuner = monitor['attitude_trim_tuner_actions']()
    trim_messages = []
    if attitude_trim != 'off':
        if not supports_trim:
            raise RuntimeError('姿态微调仅适用于普通 Hybrid Gazebo 中的 3 号策略。')
        plugin_path = Path(physics_debug_path).with_name('libsysu219_gazebo_trim_contact.so')
        if plugin_path.is_file():
            gazebo = ET.SubElement(root, 'gazebo')
            ET.SubElement(gazebo, 'plugin', filename=str(plugin_path), name='sysu219_gazebo_trim_contact')
            guide_policy_args.extend([
                '--param-file', str(launch_dir / 'attitude_trim_tuning.yaml'),
                '--param-file', str(launch_dir / f'gazebo_attitude_trim_{attitude_trim}.yaml'),
            ])
        elif trim_setting == 'auto':
            trim_messages.append(LogInfo(msg='Gazebo 缺少姿态微调接触插件，本次沿用原步态控制。'))
        else:
            raise RuntimeError('当前安装缺少姿态微调 Gazebo 接触插件。')
    robot_description = ET.tostring(root, encoding='unicode')
    spawn_source = ['-topic', 'robot_description']
    suspended_cleanup = []
    if suspended:
        temporary_model = tempfile.TemporaryDirectory(prefix='sysu219-suspension-')
        directory = Path(temporary_model.name)
        spawn_source = ['-file', str(write_suspended_model(robot_description, directory))]
        arm_params = Path(__file__).resolve().with_name('suspended_stance_test.yaml')
        guide_policy_args.extend(['--param-file', str(arm_params)])
        suspended_cleanup.append(RegisterEventHandler(OnShutdown(on_shutdown=[
            OpaqueFunction(function=lambda _: temporary_model.cleanup()),
        ])))

    rviz_config_file = os.path.join(
        get_package_share_directory(package_description),
        "config",
        "visualize_urdf.rviz"
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz_ocs2',
        output='screen',
        arguments=["-d", rviz_config_file],
        parameters=[{'use_sim_time': True}],
    )

    com_visualizer = Node(
        package='sysu219_guide_controller',
        executable='gazebo_com_visualizer.py',
        output='screen',
        parameters=[{'use_sim_time': True, 'history_seconds': com_history_seconds}],
    )

    gz_spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='both',
        arguments=[
            *spawn_source,
            '-entity', 'sysu219',
            '-reference_frame', 'world',
            '-x', '0.0',
            '-y', '0.0',
            '-z', init_height,
            '-R', '0.0',
            '-P', '0.0',
            '-Y', '0.0',
        ],
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[
            {
                'publish_frequency': 20.0,
                'use_sim_time': True,
                'use_tf_static': True,
                'robot_description': robot_description,
                'ignore_timestamp': True,
            }
        ],
    )

    def spawner(controller, *arguments):
        return Node(
            package='controller_manager', executable='spawner',
            arguments=[controller, '--controller-manager', '/controller_manager', *arguments],
        )

    startup_chain = [
        gz_spawn_entity,
        spawner('joint_state_broadcaster'),
        spawner('imu_sensor_broadcaster'),
        spawner('leg_pd_controller'),
        spawner('sysu219_guide_controller', *guide_policy_args),
    ]

    # 与界面 Reset Model Poses 相同的模型复位；控制器启动成功后只调用一次。
    # 不重置仿真时钟，不在控制循环中复位，不添加常驻进程。
    reset_model_poses = ExecuteProcess(
        cmd=['timeout', '--kill-after=2s', '15s',
             'ros2', 'service', 'call', '/reset_world', 'std_srvs/srv/Empty', '{}'],
        name='reset_model_poses',
        output='screen',
    )

    def report_reset_result(event, context):
        if event.returncode == 0:
            return [LogInfo(msg='Gazebo 启动复位完成：已执行一次 Reset Model Poses。')]
        return [LogInfo(msg=f'Gazebo 启动复位失败（退出码 {event.returncode}），请查看复位服务输出。')]

    glx = runpy.run_path(str(Path(__file__).resolve().with_name('gazebo_glx.py')))
    plugin_libraries = prepend_env_value('LD_LIBRARY_PATH', os.path.join(leg_pd_prefix, 'lib'))
    render_environment, render_message = glx['select_renderer'](
        context.launch_configurations['software_rendering'], plugin_libraries)
    process_environment = {'LD_LIBRARY_PATH': plugin_libraries, **render_environment}
    return [
        *suspended_cleanup,
        *trim_messages,
        *([LogInfo(msg='跳过未安装的附加 Gazebo 话题发布器：' + ', '.join(missing)
                       + '。原生 IMU 传感器和 ROS2 Control 接口仍启用。')] if missing else []),
        LogInfo(msg=diagnostics_status),
        LogInfo(msg=(f'Gazebo 单点限位测试：支撑腿落地，机身接近 10° 倾斜时限位。站稳后按 0。' if suspended
                     else f'Gazebo 生成位置：world，x=0，y=0，z={init_height}，姿态角均为 0。')),
        SetEnvironmentVariable(
            'AMENT_PREFIX_PATH',
            prepend_env_value('AMENT_PREFIX_PATH', leg_pd_prefix),
        ),

        LogInfo(msg=render_message),
        *(SetEnvironmentVariable(name, value) for name, value in process_environment.items()),

        rviz,
        *([com_visualizer] if policy in ('flat', 'tracking') and 'libgazebo_ros_p3d.so' not in missing else []),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [
                    PathJoinSubstitution(
                        [
                            FindPackageShare('gazebo_ros'),
                            'launch',
                            'gazebo.launch.py',
                        ]
                    )
                ]
            ),
            launch_arguments={
                'verbose': 'true',
                'world': str(Path(__file__).resolve().with_name('slippery_ground.world')),
            }.items(),
        ),

        robot_state_publisher,

        *(RegisterEventHandler(OnProcessExit(target_action=current, on_exit=on_success(following)))
          for current, following in zip(startup_chain, startup_chain[1:])),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=startup_chain[-1],
                on_exit=on_success(LogInfo(msg='吊装控制器已启动。')) if suspended else on_success(
                    LogInfo(msg='Gazebo 控制器已启动，执行一次模型位姿复位。'), reset_model_poses, *tuner),
            )
        ),

        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=reset_model_poses,
                on_exit=report_reset_result,
            )
        ),
        gz_spawn_entity,
    ]


def make_launch_description(*, suspended_stance_test=False):
    monitor = runpy.run_path(str(Path(__file__).resolve().with_name('monitor_launch.py')))
    pkg_description = DeclareLaunchArgument(
        'pkg_description',
        default_value='sysu219_description',
        description='package for robot description',
    )

    height = DeclareLaunchArgument(
        'height',
        # 零角几何的脚底在 base 下方 0.587 m；保留约 6 cm 离地间隙。
        default_value='0.65',
        description='Spawn height in simulation; sysu219 zero-angle geometry needs more than 0.587 m',
    )

    return LaunchDescription(
        [
            pkg_description,
            DeclareLaunchArgument(
                'policy', default_value='hybrid',
                choices=['pure', 'smooth', 'local', 'hybrid', 'stand', 'flat', 'tracking', 'slow_walk', 'history_slow_walk'],
                description='SYSU219 gait PPO, hybrid PPO with InEKF, standing check or MPC-backed PPO'),
            height,
            DeclareLaunchArgument(
                'software_rendering', default_value='auto', choices=['auto', 'true', 'false'],
                description='Prefer system GLX by default; use Mesa fallback only when needed',
            ),
            DeclareLaunchArgument(
                'suspended_stance_test', default_value='false', choices=['true', 'false'],
                description='Enable the grounded stance test with an overhead tilt stop',
            ),
            DeclareLaunchArgument('attitude_trim', default_value='auto', choices=['auto', 'off', 'shadow', 'simulate'],
                                  description='Use key 3 attitude trim in regular Hybrid Gazebo by default'),
            *monitor['cpu_monitor_actions'](),
            DeclareLaunchArgument(
                'com_history_seconds', default_value='10.0',
                description='Duration of COM comparison traces in simulation seconds'),
            OpaqueFunction(function=launch_setup, kwargs={'suspended_stance_test': suspended_stance_test}),
        ]
    )


def generate_launch_description():
    return make_launch_description()
