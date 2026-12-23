"""
Gedeelde launch-hulpfuncties om camera en RViz over twee computers te verdelen.

Het launch-argument `mode` bepaalt welk deel van een launchfile start:

* `local`  - alles op een computer (standaard),
* `camera` - alleen de camerakant (bv. Raspberry Pi), zonder RViz,
* `rviz`   - alleen RViz (bv. development computer), zonder cameranodes.
"""

import os
import tempfile

from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, EqualsSubstitution
from launch.substitutions import LaunchConfiguration, NotEqualsSubstitution
from launch.substitutions import NotSubstitution
from launch_ros.actions import Node
import yaml

COMPRESSED_SUFFIX = '/compressed'


def mode_arguments():
    """Geef de launch-argumenten `mode` en `image_transport` terug."""
    return [
        DeclareLaunchArgument(
            'mode',
            default_value='local',
            choices=['local', 'camera', 'rviz'],
            description='local: everything on this computer; camera: camera side only '
                        '(e.g. Raspberry Pi); rviz: RViz only (remote PC)',
        ),
        DeclareLaunchArgument(
            'image_transport',
            default_value='compressed',
            choices=['compressed', 'raw'],
            description='Image transport between the computers in camera/rviz mode. '
                        'Not used in local mode',
        ),
    ]


def detections_only_argument():
    """Geef het launch-argument `detections_only` terug, voor launchfiles met detecties."""
    return DeclareLaunchArgument(
        'detections_only',
        default_value='false',
        choices=['true', 'false'],
        description='true: publish only detection results (and markers/TF), no images. '
                    'Set this on the camera side',
    )


def camera_condition(enable_argument=None):
    """Conditie voor de camerakant, optioneel gecombineerd met een start_* argument."""
    camera_side = NotEqualsSubstitution(LaunchConfiguration('mode'), 'rviz')
    if enable_argument is None:
        return IfCondition(camera_side)
    return IfCondition(AndSubstitution(camera_side, LaunchConfiguration(enable_argument)))


def compressed_image_nodes(*image_topics):
    """
    Maak per beeldtopic een node die `<topic>/compressed` publiceert.

    De nodes starten alleen met mode=camera en image_transport=compressed,
    en niet met detections_only=true.
    """
    condition = IfCondition(
        AndSubstitution(
            EqualsSubstitution(LaunchConfiguration('mode'), 'camera'),
            AndSubstitution(
                EqualsSubstitution(LaunchConfiguration('image_transport'), 'compressed'),
                # Niet elke launchfile heeft dit argument, vandaar de default.
                NotSubstitution(LaunchConfiguration('detections_only', default='false')),
            ),
        )
    )
    return [
        Node(
            package='image_transport',
            executable='republish',
            name=f'image_compressor_{index}',
            output='screen',
            parameters=[{'in_transport': 'raw', 'out_transport': 'compressed'}],
            remappings=[
                ('in', topic),
                ('out/compressed', [topic, COMPRESSED_SUFFIX]),
            ],
            condition=condition,
        )
        for index, topic in enumerate(image_topics)
    ]


def _use_compressed_images(displays):
    """Laat alle Image-displays (ook in groepen) het gecomprimeerde topic gebruiken."""
    for display in displays or []:
        _use_compressed_images(display.get('Displays'))
        if display.get('Class') != 'rviz_default_plugins/Image':
            continue
        topic = display.get('Topic') or {}
        value = topic.get('Value')
        if value and not value.endswith(COMPRESSED_SUFFIX):
            topic['Value'] = value + COMPRESSED_SUFFIX
            # Over (wifi)netwerken liever een frame missen dan achterlopen.
            topic['Reliability Policy'] = 'Best Effort'


def compressed_rviz_config(config_path):
    """Schrijf een tijdelijke kopie van een RViz-config met gecomprimeerde beelden."""
    with open(config_path, encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file)
    _use_compressed_images(config['Visualization Manager']['Displays'])

    prefix = os.path.splitext(os.path.basename(config_path))[0] + '_remote_'
    with tempfile.NamedTemporaryFile(
        'w', prefix=prefix, suffix='.rviz', delete=False, encoding='utf-8'
    ) as remote_file:
        yaml.safe_dump(config, remote_file, sort_keys=False)
    return remote_file.name


def _start_rviz(context):
    config_path = LaunchConfiguration('rviz_config').perform(context)
    mode = LaunchConfiguration('mode').perform(context)
    transport = LaunchConfiguration('image_transport').perform(context)
    if mode == 'rviz' and transport == 'compressed':
        config_path = compressed_rviz_config(config_path)
    return [
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', config_path],
        )
    ]


def rviz_action():
    """Start RViz, behalve met mode=camera of start_rviz=false."""
    return OpaqueFunction(
        function=_start_rviz,
        condition=IfCondition(
            AndSubstitution(
                NotEqualsSubstitution(LaunchConfiguration('mode'), 'camera'),
                LaunchConfiguration('start_rviz'),
            )
        ),
    )
