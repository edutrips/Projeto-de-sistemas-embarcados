"""Único módulo que importa ROS; transporte concreto e inspeção SITL fail-closed."""
import os
import re
import subprocess
import threading
import time
from pathlib import Path

TOPICS = {
    'position': ('out', 'vehicle_local_position', 'VehicleLocalPosition'),
    'status': ('out', 'vehicle_status', 'VehicleStatus'),
    'land': ('out', 'vehicle_land_detected', 'VehicleLandDetected'),
    'ack': ('out', 'vehicle_command_ack', 'VehicleCommandAck'),
    'sync': ('out', 'timesync_status', 'TimesyncStatus'),
    'heartbeat': ('in', 'offboard_control_mode', 'OffboardControlMode'),
    'reference': ('in', 'trajectory_setpoint', 'TrajectorySetpoint'),
    'command': ('in', 'vehicle_command', 'VehicleCommand'),
}


def resolve_topic(graph, direction, base, type_name, version):
    expected = f'/fmu/{direction}/{base}' + (f'_v{version}' if version else '')
    candidates = [name for name, types in graph if re.fullmatch(
        rf'/fmu/{direction}/{base}(?:_v\d+)?', name)]
    if candidates != [expected] or dict(graph).get(expected) != [f'px4_msgs/msg/{type_name}']:
        raise RuntimeError(f'tópico incompatível/ambíguo: {expected}: {candidates}')
    return expected


def message_hash(definition):
    """FNV-1a dos campos conforme px4_ros2_cpp/message_compatibility_check.cpp.

    Somente tipos primitivos: todas as mensagens usadas nesta etapa são planas.
    """
    fields = ''
    primitive = {'bool', 'byte', 'char', 'float32', 'float64', 'int8', 'uint8',
                 'int16', 'uint16', 'int32', 'uint32', 'int64', 'uint64'}
    for kind, array, name, constant in re.findall(
            r'(?:^|\n)\s*([a-zA-Z0-9_/]+)(\[[^\]]*\])?\s+(\w+)[ \t]*(=)?', definition):
        if constant:
            continue
        if kind not in primitive:
            raise ValueError(f'tipo composto não suportado: {kind}')
        fields += f'{kind}{array} {name}\n'
    value = 0x811c9dc5
    for byte in fields.encode():
        value = ((value ^ byte) * 0x1000193) & 0xffffffff
    return value


def inspect_sitl(*, dds_timesync=True):
    def read(command):
        return subprocess.check_output(command, text=True, timeout=5, stderr=subprocess.STDOUT)
    binary = '/opt/px4-gazebo/bin/px4-'
    version = read([binary + 'ver', 'all'])
    pids = read(['pgrep', '-x', 'px4']).split()
    agents = read(['pgrep', '-x', 'MicroXRCEAgent']).split()
    if (not Path('/.dockerenv').exists() or 'HW arch: PX4_SITL' not in version
            or os.environ.get('PX4_SIM_MODEL') != 'gz_x500'
            or len(pids) != 1 or len(agents) != 1
            or list(Path('/dev').glob('ttyACM*')) or list(Path('/dev').glob('ttyUSB*'))):
        raise RuntimeError('ambiente exclusivamente Docker/PX4 SITL X500 não confirmado')
    if str(Path(f'/proc/{pids[0]}/exe').resolve()) != '/opt/px4-gazebo/bin/px4':
        raise RuntimeError('executável PX4 inesperado')
    params = {k: read([binary + 'param', 'show', k]) for k in
              ('SYS_AUTOSTART', 'SIM_GZ_EN', 'COM_OF_LOSS_T', 'COM_OBL_RC_ACT',
               'COM_DISARM_LAND', 'MPC_LAND_SPEED', 'UXRCE_DDS_SYNCT')}
    for key, value in [('SYS_AUTOSTART', '4001'), ('SIM_GZ_EN', '1'), ('UXRCE_DDS_SYNCT', '1' if dds_timesync else '0')]:
        if not re.search(rf'{key}.*:\s*{value}\s*\n', params[key]):
            raise RuntimeError(f'{key} incompatível com SITL sincronizado X500')
    bridge = read([binary + 'gz_bridge', 'status'])
    if 'SIM_GZ_EC' not in bridge:
        raise RuntimeError('ponte Gazebo não confirmada')
    sync = read([binary + 'uxrce_dds_client', 'status'])
    if (dds_timesync and 'timesync converged: true' not in sync) or '127.0.0.1' not in sync or 'Running, connected' not in sync:
        raise RuntimeError('XRCE local/sincronizado não confirmado')
    return dict(version=version, parameters=params, ros_distro=os.environ.get('ROS_DISTRO'),
                px4_instances=len(pids), agents=len(agents), model='gz_x500', timesync=sync)


class RosTransport:
    def __init__(self, *, extra_topics=None):
        import rclpy
        import px4_msgs.msg as messages
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        self.ros, self.messages = rclpy, messages
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node('p2_drone_sitl')
        self.qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE)
        self.publishers, self.topics, self.endpoint_report = {}, {}, {}
        self.thread = None
        self.stop = threading.Event()
        self.error = None
        self.receiver = None
        self.specifications = dict(TOPICS)
        if extra_topics:
            if set(extra_topics) & set(TOPICS):
                raise ValueError('extra topics must not replace Q1 interfaces')
            if any(spec[0] != 'out' for spec in extra_topics.values()):
                raise ValueError('extra topics must be read-only')
            self.specifications.update(extra_topics)

    def discover(self):
        end = time.monotonic() + 5
        while time.monotonic() < end:
            self.ros.spin_once(self.node, timeout_sec=.1)
            graph = self.node.get_topic_names_and_types()
            if all(any(t == 'px4_msgs/msg/' + spec[2] for _, ts in graph for t in ts)
                   for spec in self.specifications.values()):
                break
        participant = None
        for key, (direction, base, type_name) in self.specifications.items():
            typ = getattr(self.messages, type_name)
            name = resolve_topic(graph, direction, base, type_name, getattr(typ, 'MESSAGE_VERSION', 0))
            endpoints = (self.node.get_publishers_info_by_topic(name) if direction == 'out'
                         else self.node.get_subscriptions_info_by_topic(name))
            if len(endpoints) != 1:
                raise RuntimeError(f'{name}: esperado exatamente um endpoint PX4')
            endpoint = endpoints[0]
            gid = bytes(endpoint.endpoint_gid[:12]).hex()
            if participant is not None and gid != participant:
                raise RuntimeError('mais de um participante PX4: voo bloqueado')
            participant = gid
            if endpoint.qos_profile.reliability != self.qos.reliability:
                raise RuntimeError(f'QoS inesperado: {name}')
            self.topics[key] = name
            self.endpoint_report[key] = dict(topic=name, type=type_name,
                version=getattr(typ, 'MESSAGE_VERSION', 0), participant=gid,
                qos=str(endpoint.qos_profile))
            if direction == 'out':
                self.node.create_subscription(typ, name,
                    lambda m, k=key: self.receiver(k, m) if self.receiver else None, self.qos)
            else:
                if self.node.get_publishers_info_by_topic(name):
                    raise RuntimeError(f'publicador de controle concorrente: {name}')
                self.publishers[key] = self.node.create_publisher(typ, name, self.qos)
        self.check_formats()

    def check_formats(self):
        from ament_index_python.packages import get_package_share_directory
        responses = {}
        def receive(m):
            responses[bytes(m.topic_name).split(b'\0')[0].decode()] = m
        sub = self.node.create_subscription(self.messages.MessageFormatResponse,
            '/fmu/out/message_format_response', receive, self.qos)
        pub = self.node.create_publisher(self.messages.MessageFormatRequest,
            '/fmu/in/message_format_request', self.qos)
        directory = Path(get_package_share_directory('px4_msgs')) / 'msg'
        try:
            for key, name in self.topics.items():
                expected = message_hash((directory / (self.specifications[key][2] + '.msg')).read_text())
                req = self.messages.MessageFormatRequest()
                req.timestamp = 0  # protocolo oficial: PX4 preenche o timestamp
                req.protocol_version = 1
                query_name = re.sub(r'_v\d+$', '', name)  # consulta usa nome uORB não versionado
                req.topic_name = list(query_name.encode().ljust(50, b'\0'))
                deadline = time.monotonic() + 3
                next_send = 0
                while query_name not in responses and time.monotonic() < deadline:
                    if time.monotonic() >= next_send:
                        pub.publish(req); next_send = time.monotonic() + .3
                    self.ros.spin_once(self.node, timeout_sec=.05)
                response = responses.get(query_name)
                if (response is None or not response.success or response.protocol_version != 1
                        or response.message_hash != expected):
                    raise RuntimeError(f'formato firmware/px4_msgs incompatível: {name}; esperado={expected}; recebido={response}')
                self.endpoint_report[key]['message_hash'] = expected
        finally:
            self.node.destroy_subscription(sub)
            self.node.destroy_publisher(pub)

    def publish(self, key, **fields):
        message = getattr(self.messages, self.specifications[key][2])()
        for field, value in fields.items():
            setattr(message, field, value)
        self.publishers[key].publish(message)

    def start(self, callback):
        self.node.create_timer(.05, callback)
        def spin():
            try:
                while not self.stop.is_set():
                    self.ros.spin_once(self.node, timeout_sec=.05)
            except Exception as exc:
                self.error = str(exc)
        self.thread = threading.Thread(target=spin, name='px4-heartbeat', daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=2)
        if self.thread and self.thread.is_alive():
            raise RuntimeError('executor ROS não encerrou em 2 s')
        self.node.destroy_node()
        self.ros.shutdown()
