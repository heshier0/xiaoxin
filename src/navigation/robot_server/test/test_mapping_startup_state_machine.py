from pathlib import Path

ROOT = Path(__file__).parents[2]
SLAM_MANAGER = ROOT / 'robot_server' / 'robot_server' / 'slam_process_manager.py'
HTTP_SERVER = ROOT / 'robot_server' / 'robot_server' / 'http_server.py'
POSE_GRAPH = (
    ROOT / 'localization' / 'cartographer' / 'cartographer' / 'mapping'
    / 'internal' / '2d' / 'pose_graph_2d.cc'
)


def test_start_mapping_is_async_and_idempotent():
    manager = SLAM_MANAGER.read_text(encoding='utf-8')
    server = HTTP_SERVER.read_text(encoding='utf-8')
    assert 'def request_start_mapping(self):' in manager
    assert "'MAPPING_STARTING'" in manager
    assert "'MAPPING_WAIT_FIRST_NODE'" in manager
    assert "'MAPPING'" in manager
    assert 'wait_for_first_mapping_node' in manager
    assert "'/slam_state'" in server
    # The HTTP handler must call the asynchronous request, not block in the
    # synchronous start_mapping_launch path.
    handler = server.split('def _handle_start_mapping(self):', 1)[1].split(
        'def _handle_update_mapping', 1)[0]
    assert 'request_start_mapping()' in handler
    assert 'start_mapping_launch()' not in handler


def test_fresh_mapping_zero_node_path_is_not_fatal():
    source = POSE_GRAPH.read_text(encoding='utf-8')
    # Fresh trajectory 0 must not get a synthetic self-parent initial pose.
    add_node = source.split('NodeId PoseGraph2D::AddNode', 1)[1].split(
        'void PoseGraph2D::AddWorkItem', 1)[0]
    assert 'requested_initial_pose =\n        initial_trajectory_poses_[trajectory_id].relative_pose' not in add_node
    assert 'initial_trajectory_poses_.find(trajectory_id)' in add_node
    interpolated = source.split(
        'transform::Rigid3d PoseGraph2D::GetInterpolatedGlobalTrajectoryPose', 1
    )[1].split('transform::Rigid3d PoseGraph2D::GetLocalToGlobalTransform', 1)[0]
    assert 'CHECK_GT' not in interpolated
    assert 'node_count == 0' in interpolated


def test_mapping_output_forwarding(capsysbinary):
    import io
    import threading

    from robot_server.slam_process_manager import SimpleCartographerStarter

    ready = threading.Event()
    failed = threading.Event()
    SimpleCartographerStarter._forward_output(
        io.BytesIO(b'Adding submap to PoseGraph\n'), ready, failed)
    assert ready.is_set() and not failed.is_set()
    assert capsysbinary.readouterr().out == b'Adding submap to PoseGraph\n'

    SimpleCartographerStarter._forward_output(io.BytesIO(b'FATAL\n'), ready, failed)
    assert failed.is_set()
