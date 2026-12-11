"""区分消费链异常、障碍和无路，不能以新鲜的原始扫描代替地图可用性。"""
import math
import threading
import time


def classify_nav2_fault(node, message):
    text = message.lower()
    if not any(part in node.lower() for part in ('controller', 'planner', 'smoother', 'costmap', 'bt_navigator')):
        return None
    if any(part in text for part in (
            'extrapolation', 'unable to transform', 'failed to obtain robot pose',
            'observation buffer has not been updated', 'costmap is not current',
            'timed out waiting for transform', 'transform timeout')):
        return 'data'
    if 'detected collision ahead' in text:
        return 'obstacle'
    if 'smoothed path leads to a collision' in text or 'failed to smooth' in text:
        return 'path'
    if 'no valid path' in text or 'failed to create plan' in text:
        return 'path'
    if 'controller patience exceeded' in text or 'failed to make progress' in text:
        return 'system'
    return None


class NavigationDataHealth:
    """保存消费节点的心跳、地图更新时间及原始故障，所有读写均加锁。"""

    def __init__(self):
        self._lock = threading.Lock()
        self._maps = {}
        self._consumer = None
        self._faults = {}

    def map_update(self, name, header_stamp, update_stamp, current=True, tf_ready=True):
        with self._lock:
            self._maps[name] = {
                'received': time.monotonic(), 'stamp': header_stamp,
                'update_stamp': update_stamp, 'current': current, 'tf_ready': tf_ready}

    def consumer_update(self, payload):
        if (not isinstance(payload, dict) or
                not isinstance(payload.get('stamp'), (int, float)) or
                not math.isfinite(payload['stamp']) or
                not isinstance(payload.get('costmap_current'), bool) or
                not isinstance(payload.get('tf_ready'), bool)):
            return
        with self._lock:
            self._consumer = {**payload, 'received': time.monotonic()}

    def fault(self, node, message):
        kind = classify_nav2_fault(node, message)
        if kind:
            with self._lock:
                self._faults[kind] = {
                    'kind': kind, 'node': node, 'message': message,
                    'received': time.monotonic()}
        return kind

    def snapshot(self, after=None):
        mono, wall = time.monotonic(), time.time()
        with self._lock:
            maps = {key: dict(value) for key, value in self._maps.items()}
            consumer = dict(self._consumer) if self._consumer else None
            faults = {key: dict(value) for key, value in self._faults.items()}
        reason = ''
        for name in ('local', 'global'):
            value = maps.get(name)
            if value is None:
                reason = f'{name}_costmap_unavailable'
                break
            if after is not None and value['received'] <= after:
                reason = f'{name}_costmap_not_refreshed'
                break
            if value['current'] is not True or value['tf_ready'] is not True:
                reason = f'{name}_costmap_processing_unavailable'
                break
            stamp = value['update_stamp'] or value['stamp']
            if (not math.isfinite(stamp) or not -0.1 <= wall - stamp <= 1.5 or
                    not 0.0 <= mono - value['received'] <= 1.5):
                reason = f'{name}_costmap_stale'
                break
        if not reason:
            if (consumer is None or not 0.0 <= mono - consumer['received'] <= 1.5 or
                    not -0.1 <= wall - consumer.get('stamp', 0.0) <= 1.5):
                reason = 'controller_health_unavailable_or_stale'
            elif after is not None and consumer['received'] <= after:
                reason = 'controller_health_not_refreshed'
            elif consumer.get('costmap_current') is not True:
                reason = 'controller_costmap_not_current'
            elif consumer.get('tf_ready') is not True:
                reason = 'controller_tf_unavailable'
        data_fault = faults.get('data')
        if not reason and data_fault and mono - data_fault['received'] < 2.0:
            reason = 'nav2_data_fault_settling'
        return {'ready': not reason, 'reason': reason, 'maps': maps,
                'consumer': consumer, 'faults': faults}

    def failure_kind(self):
        snapshot = self.snapshot()
        if not snapshot['ready']:
            return 'data'
        now = time.monotonic()
        recent = [value for value in snapshot['faults'].values()
                  if 0.0 <= now - value['received'] <= 10.0]
        if not recent:
            return 'system'
        specific = [value for value in recent if value['kind'] != 'system']
        return max(specific or recent, key=lambda value: value['received'])['kind']

    def latest_collision_time(self):
        """读取控制器碰撞原始时间，后续的通用超时不覆盖它。"""
        with self._lock:
            return self._faults.get('obstacle', {}).get('received', -math.inf)
