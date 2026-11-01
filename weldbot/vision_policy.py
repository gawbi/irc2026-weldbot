"""T-plate demo requires visual seam observations; CAD remains an explicit sim test."""


def planning_error(kind, source, detected, detected_source, real_connected):
    if kind not in ('t_plate_pac','corner3_pac') or source not in ('auto', 'vision'):
        return None
    if not detected:
        return '공작물 자동 계획에는 카메라 용접선 검출이 필요합니다. 먼저 실물 카메라 보정과 스캔을 완료하세요. CAD 좌표로 대체하지 않습니다.'
    if real_connected and detected_source != 'camera':
        return '공작물 실기 계획은 실물 카메라 검출만 사용합니다. 가상 카메라/CAD로 대체하지 않습니다.'
    return None


def execution_error(kind, target, seam_source):
    if kind in ('t_plate_pac','corner3_pac') and target == 'real' and seam_source != 'vision_camera':
        return '공작물 실기 실행에는 실물 카메라로 검출한 용접선이 필요합니다. CAD/가상 카메라 계획은 시뮬레이션 전용입니다.'
    return None
