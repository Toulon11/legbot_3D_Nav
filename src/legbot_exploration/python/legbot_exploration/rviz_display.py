"""PCT display sizing follows the physical map, independently of SCAN voxels."""
import math
from pathlib import Path
import tempfile
import yaml


def sized_pct_config(template,resolution):
    resolution=float(resolution)
    if not math.isfinite(resolution) or resolution<=0:raise ValueError('invalid PCT display resolution')
    value=yaml.safe_load(Path(template).read_text())
    found=False
    for display in value['Visualization Manager']['Displays']:
        topic=display.get('Topic',{})
        topic=topic.get('Value') if isinstance(topic,dict) else topic
        if display.get('Class')=='rviz_default_plugins/PointCloud2' and topic=='/exploration/layers/surfaces':
            display['Size (m)']=resolution
            found=True
    if not found:raise ValueError('RViz template has no PCT surface display')
    return value


def layer_rviz_actions(template,map_config,resolution=''):
    """Generate a per-run view; never overwrite a saved user's RViz template."""
    if resolution=='':
        configured=yaml.safe_load(Path(map_config).read_text())
        resolution=configured['/online_layer_map']['ros__parameters']['xy_resolution']
    value=sized_pct_config(template,resolution)
    from launch.actions import OpaqueFunction,RegisterEventHandler
    from launch.event_handlers import OnShutdown
    from launch_ros.actions import Node
    with tempfile.NamedTemporaryFile(mode='w',prefix='legbot_pct_display_',suffix='.rviz',delete=False) as handle:
        yaml.safe_dump(value,handle)
        generated=handle.name
    def cleanup(_context):
        Path(generated).unlink(missing_ok=True)
        return []
    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        Node(package='rviz2',executable='rviz2',name='multi_layer_map_rviz',output='screen',
             arguments=['-d',generated],parameters=[{'use_sim_time':True}])]
