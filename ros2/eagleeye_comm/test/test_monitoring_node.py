"""ROS callback integration, with backend HTTP replaced by a local test stub."""
import uuid
import json
import time

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('eagleeye_msgs.msg')
from eagleeye_msgs.msg import PatrolState
from eagleeye_comm.comm_node import CommNode
from nav_msgs.msg import Odometry
from std_msgs.msg import String


def test_operator_start_stop_drives_ros_telemetry_without_decision_state():
    rclpy.init(args=['--ros-args', '-p', 'backend.enabled:=false',
                    '-p', 'patrol.monitoring_only:=true',
                    '-p', "patrol.state_path:=':memory:'", '-p', "command_log.path:=':memory:'"])
    node = CommNode()
    sent, results = [], []
    node._send = sent.append
    node.monitoring_patrol.post = lambda cid, body: results.append((cid, body)) or 200
    session = str(uuid.uuid4())
    def request(kind):
        return {'type': 'command.request', 'data': {
            'command_id': str(uuid.uuid4()), 'session_id': session,
            'command_type': kind, 'vehicle_code': 'PV_001'}}
    try:
        node.on_telemetry()
        assert [m for m in sent if m['type'] == 'vehicle.telemetry'][-1]['data']['operating_status'] == 'IDLE'
        start = request('START_PATROL')
        foreign = request('START_PATROL')
        foreign['data']['vehicle_code'] = 'PV_002'
        node.on_backend_command(foreign)
        node.on_command_result()
        assert results == []
        node.on_backend_command(start)
        node.on_command_result()
        assert results[-1][1]['result'] == 'COMPLETED'
        assert sent[-1]['type'] == 'vehicle.status_changed'
        node.on_telemetry()
        assert [m for m in sent if m['type'] == 'vehicle.telemetry'][-1]['data']['operating_status'] == 'PATROLLING'
        # Missing/stale decision data must not end a monitoring session.
        node.state_at = -100000
        node.on_telemetry()
        assert [m for m in sent if m['type'] == 'vehicle.telemetry'][-1]['data']['operating_status'] == 'PATROLLING'
        node.on_backend_command(request('STOP_PATROLLING'))
        node.on_command_result()
        node.on_telemetry()
        assert [m for m in sent if m['type'] == 'vehicle.telemetry'][-1]['data']['operating_status'] == 'IDLE'
        # A retained autonomous decision state cannot restart monitoring.
        node.on_state(PatrolState())
        node.on_backend_command(start)
        node.on_command_result()
        node.on_telemetry()
        assert [m for m in sent if m['type'] == 'vehicle.telemetry'][-1]['data']['operating_status'] == 'IDLE'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_camera_speed_score_and_expiry_reach_wire_payload():
    rclpy.init(args=['--ros-args', '-p', 'backend.enabled:=false',
                    '-p', 'patrol.monitoring_only:=true',
                    '-p', "patrol.state_path:=':memory:'", '-p', "command_log.path:=':memory:'"])
    node = CommNode()
    sent = []
    node._send = sent.append
    try:
        node.on_telemetry()
        assert sent[-1]['data']['targets'] == []
        pose = Odometry()
        pose.pose.pose.orientation.w = 1.0
        pose.twist.twist.linear.x = 99.0  # Must never be used for the target.
        node.on_pose(pose)
        node.on_camera_targets(String(data=json.dumps({
            'image_width': 640, 'image_height': 480,
            'targets': [{'track_id': 'CAM-1', 'bbox': [250, 200, 390, 350]}]})))
        node.on_risk_scores(String(data=json.dumps({'tracks': [{
            'track_id': 7, 'x': 20, 'y': 0, 'speed_kph': 36,
            'risk_score': 42, 'ready': True}]})))
        node.on_telemetry()
        target = sent[-1]['data']['targets'][0]
        assert target['speed_kph'] == 36
        assert target['risk_score'] == 42
        assert target['behavior'].startswith('룰 기반 위험도')
        node.on_risk_scores(String(data=json.dumps({'tracks': [{
            'track_id': 7, 'x': 20, 'y': 0, 'speed_kph': None,
            'risk_score': 78, 'ready': True, 'score_source': 'AI', 'score_status': 'READY'}]})))
        node.on_telemetry()
        target = sent[-1]['data']['targets'][0]
        assert target['speed_kph'] == 36
        assert target['risk_score'] == 78
        assert target['behavior'] == 'AI 이상주행 점수 / 마지막 수신값: 속도'
        node.on_risk_scores(String(data=json.dumps({'tracks': [{
            'track_id': 7, 'x': 20, 'y': 0, 'speed_kph': None,
            'risk_score': 0, 'ready': False, 'score_source': 'NONE', 'score_status': 'AI_STALE'}]})))
        node.on_telemetry()
        assert sent[-1]['data']['targets'][0]['risk_score'] == 78
        assert '마지막 수신값' in sent[-1]['data']['targets'][0]['behavior']
        node.pose_at = time.monotonic() - 2
        node.on_telemetry()
        assert sent[-1]['data']['targets'][0]['speed_kph'] == 36
        node.camera_targets_at = time.monotonic() - 3
        node.on_telemetry()
        assert sent[-1]['data']['targets'] == []
    finally:
        node.destroy_node()
        rclpy.shutdown()
