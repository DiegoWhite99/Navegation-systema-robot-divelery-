import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


# Sin puerto del LIDAR se usa esta ruta inexistente: el driver falla limpio en vez de abrir otro
# aparato. Ojo: la ESP32 conectada por USB (chip CH340/CH341) TAMBIÉN es un /dev/ttyUSB*.
SIN_LIDAR = '/dev/lidar_no_conectado'


def puerto_lidar():
    """Ruta estable del YDLIDAR X2: su adaptador USB usa un chip CP2102 de Silicon Labs."""
    for ruta in sorted(glob.glob('/dev/serial/by-id/*')):
        nombre = os.path.basename(ruta).lower()
        if 'silicon_labs' in nombre or 'cp210' in nombre:
            return ruta
    return SIN_LIDAR


def generate_launch_description():
    serial_port = LaunchConfiguration('serial_port')
    serial_baudrate = LaunchConfiguration('serial_baudrate')
    frame_id = LaunchConfiguration('frame_id')
    lidar = LaunchConfiguration('lidar')
    odometria = LaunchConfiguration('odometria')
    slam = LaunchConfiguration('slam')
    camara = LaunchConfiguration('camara')

    # slam:=false = solo el LIDAR y su odometría (sin slam_toolbox): el mapa lo hace RTAB-Map con la
    # cámara (mapeo «Cámara + LIDAR» de comandos/robot_mapeo.py).
    declare_slam_cmd = DeclareLaunchArgument(
        'slam', default_value='true', description='true = slam_toolbox hace el mapa 2D')
    # camara:=true publica dónde va la cámara en el robot (base_footprint -> camera_link):
    # camara_x adelante, camara_y izquierda, camara_z arriba (m) y camara_cabeceo (rad, + = mira abajo).
    declare_camara_cmd = DeclareLaunchArgument(
        'camara', default_value='false', description='true = TF base_footprint -> camera_link')
    declare_camara_pos = [DeclareLaunchArgument(n, default_value=v) for n, v in
                          (('camara_x', '0.0'), ('camara_y', '0.0'), ('camara_z', '0.25'),
                           ('camara_cabeceo', '0.0'))]

    # lidar:=false no lanza el driver: el /scan lo da otro (navegacion/sim_lidar.py, un rosbag).
    declare_lidar_cmd = DeclareLaunchArgument(
        'lidar', default_value='true',
        description='true = driver del YDLIDAR; false = /scan de otro lado (simulador)')
    # odometria:=laser calcula odom->base_footprint con el mismo LIDAR (ICP de RTAB-Map), así el
    # mapa no se deforma al mover el robot; fija = la TF quieta de antes (solo LIDAR quieto o a mano).
    declare_odometria_cmd = DeclareLaunchArgument(
        'odometria', default_value='laser',
        description='laser = odometría ICP con el LIDAR (robot en movimiento); fija = TF quieta')
    # Los parámetros de slam_toolbox dependen de la odometría: con la del LIDAR se confía en ella
    # (ajustado con navegacion/probar_mapeo2d.py); con la TF quieta hay que procesar cada escaneo.
    config_dir = os.path.join(get_package_share_directory('slam_toolbox_bringup'), 'config')
    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=PythonExpression([
            "'", os.path.join(config_dir, 'mapper_params_online_async.yaml'), "' if '", odometria,
            "' == 'laser' else '", os.path.join(config_dir, 'mapper_params_fija.yaml'), "'"]),
        description='parámetros de slam_toolbox (por defecto, según la odometría)')

    declare_serial_port_cmd = DeclareLaunchArgument(
        'serial_port', default_value=puerto_lidar(),
        description='Puerto serie del LIDAR (por defecto, el del chip CP2102; nunca ttyUSB0 '
                    'a ciegas)')
    declare_serial_baudrate_cmd = DeclareLaunchArgument(
        'serial_baudrate', default_value='115200',
        description='Baudrate del LIDAR. YDLIDAR X2/X2L: 115200')
    declare_frame_id_cmd = DeclareLaunchArgument(
        'frame_id', default_value='laser',
        description='TF frame del laser')

    # El hardware conectado es un YDLIDAR X2/X2L (protocolo distinto a
    # RPLIDAR, confirmado analizando los bytes crudos del puerto serie:
    # header 0xAA 0x55 y no 0xA5 0x5A). Parametros basados en el
    # params/X2.yaml de referencia de ydlidar_ros2_driver.
    ydlidar_node = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar_ros2_driver_node',
        output='screen',
        condition=IfCondition(lidar),
        parameters=[{
            'port': serial_port,
            'baudrate': serial_baudrate,
            'frame_id': frame_id,
            'ignore_array': '',
            'lidar_type': 1,
            'device_type': 0,
            'sample_rate': 3,
            'abnormal_check_count': 4,
            'fixed_resolution': True,
            'reversion': False,
            'inverted': False,
            'auto_reconnect': True,
            'isSingleChannel': True,
            'intensity_bit': 0,
            'intensity': False,
            'support_motor_dtr': True,
            'angle_max': 180.0,
            'angle_min': -180.0,
            'range_max': 12.0,
            'range_min': 0.1,
            'frequency': 10.0,
            'invalid_range_is_inf': False,
        }]
    )

    # --- TFs minimas para poder mapear sin un robot movil completo ---
    # laser va fijo sobre la base del robot (ajusta el offset si tu
    # LIDAR no esta justo en el centro de la base).
    tf_base_to_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_to_laser',
        arguments=['0', '0', '0.1', '0', '0', '0', 'base_footprint', 'laser']
    )

    # PLACEHOLDER: mientras no haya odometria real (encoders de las
    # ruedas), se publica odom->base_footprint fija. Esto permite ver
    # el mapeo con el LIDAR quieto o moviendolo con cuidado a mano,
    # pero para mapear bien moviendo un robot real hay que reemplazar
    # este nodo por el driver de odometria real del robot.
    tf_odom_to_base = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_odom_to_base_placeholder',
        arguments=['0', '0', '0', '0', '0', '0', 'odom', 'base_footprint'],
        condition=IfCondition(PythonExpression(["'", odometria, "' == 'fija'"])),
    )

    # Odometría con el LIDAR: ICP de cada escaneo contra un mapa local (RTAB-Map, ya instalado).
    # Publica odom->base_footprint (TF) y /odom (con la velocidad, que usa el agente). Robot de
    # ruedas diferenciales: Odom/Holonomic=false. En pasillos sin detalles el ICP se apoya en la
    # estimación anterior (PointToPlaneLowComplexityStrategy=1). Si pierde el rastro unos escaneos,
    # sigue desde la última pose buena (ResetCountdown).
    icp_odometria = Node(
        package='rtabmap_odom',
        executable='icp_odometry',
        name='icp_odometry',
        output='screen',
        condition=IfCondition(PythonExpression(["'", odometria, "' == 'laser'"])),
        parameters=[{
            'frame_id': 'base_footprint',
            'odom_frame_id': 'odom',
            'publish_tf': True,
            'wait_for_transform': 0.2,
            'Reg/Force3DoF': 'true',
            'Reg/Strategy': '1',
            'Odom/Strategy': '0',
            'Odom/Holonomic': 'false',
            'Odom/ResetCountdown': '3',
            'Odom/ScanKeyFrameThr': '0.7',
            'OdomF2M/ScanMaxSize': '3000',
            'OdomF2M/ScanSubtractRadius': '0.05',
            'Icp/Strategy': '1',
            'Icp/PointToPlane': 'true',
            'Icp/PointToPlaneK': '10',
            'Icp/VoxelSize': '0.05',
            'Icp/Iterations': '20',
            'Icp/Epsilon': '0.001',
            'Icp/MaxTranslation': '0.3',
            'Icp/MaxCorrespondenceDistance': '0.15',
            'Icp/OutlierRatio': '0.7',
            'Icp/CorrespondenceRatio': '0.2',
            'Icp/RangeMin': '0.12',
            'Icp/RangeMax': '10.0',
        }],
        remappings=[('scan', '/scan')],
    )

    tf_base_a_camara = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_a_camara',
        arguments=['--x', LaunchConfiguration('camara_x'), '--y', LaunchConfiguration('camara_y'),
                   '--z', LaunchConfiguration('camara_z'), '--pitch', LaunchConfiguration('camara_cabeceo'),
                   '--frame-id', 'base_footprint', '--child-frame-id', 'camera_link'],
        condition=IfCondition(camara),
    )

    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('slam_toolbox_bringup'),
                'launch',
                'online_async_launch.py'
            )
        ),
        condition=IfCondition(slam),
    )

    ld = LaunchDescription()
    ld.add_action(declare_serial_port_cmd)
    ld.add_action(declare_serial_baudrate_cmd)
    ld.add_action(declare_frame_id_cmd)
    ld.add_action(declare_lidar_cmd)
    ld.add_action(declare_odometria_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_camara_cmd)
    for d in declare_camara_pos:
        ld.add_action(d)
    ld.add_action(tf_base_a_camara)
    ld.add_action(ydlidar_node)
    ld.add_action(tf_base_to_laser)
    ld.add_action(tf_odom_to_base)
    ld.add_action(icp_odometria)
    ld.add_action(slam_toolbox_launch)

    return ld
