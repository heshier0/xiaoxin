"""写入现有服务输出的结构化导航事件，不单独创建日志文件。"""

import json
import math
import time


def motion_summary(fields):
    """只描述实测结果和本次安全采样，不把指令输出当成底盘已执行。"""
    def measured(value, unit):
        return f'{value:.3f}{unit}' if value is not None and math.isfinite(value) else '未知'

    outcome = {'succeeded': '完成', 'failed': '失败', 'canceled': '取消',
               'exception': '异常'}.get(fields['outcome'], fields['outcome'])
    text = (f"动作={fields['label']}，结果={outcome}；里程计位移="
            f"{measured(fields.get('odom_displacement_m'), 'm')}，转角="
            f"{measured(fields.get('odom_yaw_delta_rad'), 'rad')}")
    age = (fields.get('motion') or {}).get('odom_age_sec')
    if age is None or age > 0.5:
        text += '（里程计新鲜度未确认）'
    safety = fields.get('safety') or {}
    if fields.get('safety_current'):
        text += (f"；末次安全采样输出 vx={measured(safety.get('output_vx'), 'm/s')}"
                 f" wz={measured(safety.get('output_wz'), 'rad/s')}，"
                 f"拦截原因={safety.get('reason') or '无'}")
    else:
        text += '；无本次有效安全采样'
    return text


def failure_summary(code, reason, last_motion_failure=None):
    names = {
        'RECOVERY_EXHAUSTED': '恢复预算耗尽',
        'LOCAL_MOTION_BLOCKED': '当前方向恢复未成功',
        'NAV2_SYSTEM_ERROR': '导航执行未完成',
        'NAV2_DATA_UNAVAILABLE': '导航数据不可用',
        'GOAL_UNREACHABLE': '当前目标无可用路径',
        'GOAL_HEADING_BLOCKED': '目标最终朝向未完成',
        'GOAL_POSE_BLOCKED': '目标最终位置未完成',
        'LEAVE_CHARGER_FAILED': '离桩未完成',
    }
    text = f"{names.get(code, reason or '导航未完成')}（{code}）；原始原因={reason}"
    if last_motion_failure:
        text += '；此前最近动作异常：' + last_motion_failure['summary']
    return text


def tf_change(previous, current):
    """比较同一任务的相邻 TF 快照，区分变化幅度和采样间隔。"""
    elapsed = (current['stamp_ns'] - previous['stamp_ns']) * 1e-9
    changes = {}
    descriptions = []
    for key, label in (('odom_to_base_link', 'odom → base_link'),
                       ('map_to_odom', 'map → odom')):
        x0, y0, yaw0 = previous[key]
        x1, y1, yaw1 = current[key]
        distance = math.hypot(x1 - x0, y1 - y0)
        yaw = abs(math.remainder(yaw1 - yaw0, math.tau))
        status, description = 'stable', '基本稳定'
        if distance >= 0.02 or yaw >= 0.02:
            status, description = 'changed', '变化'
        if key == 'map_to_odom' and (distance >= 0.20 or yaw >= 0.20):
            status, description = ('jump', '跳变') if elapsed <= 2.5 else (
                'changed', '明显变化（采样间隔较长）')
        changes[key] = {'status': status, 'translation_m': distance, 'yaw_rad': yaw}
        descriptions.append(f'{label} {description}（{distance:.3f}m / {yaw:.3f}rad）')
    return changes, f'间隔 {elapsed:.2f}s，' + '，'.join(descriptions)


def emit_event(logger, event, context=None, **fields):
    def finite(value):
        if isinstance(value, float) and not math.isfinite(value):
            return None
        if isinstance(value, dict):
            return {key: finite(item) for key, item in value.items()}
        if isinstance(value, (list, tuple)):
            return [finite(item) for item in value]
        return value

    payload = {'event': event, 'stamp': time.time(), 'monotonic': time.monotonic(),
               **(context or {}), **fields}
    failed = event == 'navigation_failure' or (
        event == 'task_finished' and fields.get('status') in {'FAILED', 'INTERRUPTED'})
    log = logger.error if failed else logger.info
    if event == 'motion_feedback_mismatch':
        log = logger.warning
    if fields.get('summary'):
        log('导航说明 task=%s point=%s attempt=%s：%s',
            payload.get('task_id'), payload.get('task_point_name'),
            payload.get('attempt_id'), fields['summary'])
    log('NAV_EVENT %s', json.dumps(
        finite(payload), ensure_ascii=False, separators=(',', ':'), allow_nan=False))
