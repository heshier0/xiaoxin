"""写入现有服务输出的结构化导航事件，不单独创建日志文件。"""

import json
import math
import time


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
    log('NAV_EVENT %s', json.dumps(
        finite(payload), ensure_ascii=False, separators=(',', ':'), allow_nan=False))
