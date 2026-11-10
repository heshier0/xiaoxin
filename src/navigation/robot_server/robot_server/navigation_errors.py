class PoseUnavailableError(TimeoutError):
    """当前地图位姿不可用，不能作为目标受阻或移动进展的证据。"""
