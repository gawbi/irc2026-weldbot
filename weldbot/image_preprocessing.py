"""Shared dataset/live preprocessing; letterbox keeps the full camera view."""
import cv2
import numpy as np


def training_image(image, size, method='area'):
    width, height = size
    if image.shape[1] == width and image.shape[0] == height:
        return image
    if method == 'area':
        return cv2.resize(image, (width, height), interpolation=cv2.INTER_AREA)
    if method != 'letterbox':
        raise ValueError(f'Unknown training resize method: {method}')
    h, w = image.shape[:2]
    scale = min(width / w, height / h)
    rw, rh = max(1, round(w * scale)), max(1, round(h * scale))
    result = np.zeros((height, width, 3), dtype=image.dtype)
    x, y = (width-rw)//2, (height-rh)//2
    result[y:y+rh, x:x+rw] = cv2.resize(image, (rw, rh), interpolation=cv2.INTER_AREA)
    return result


# Clockwise display rotation per camera (config/imitation_setup.json
# cameras.<role>.training_rotation_deg). Raw recordings stay in sensor
# orientation; dataset export and live policies rotate through policy_image so
# training and inference always see the same picture as web/cameras_zmq.html.
_ROTATE = {90: cv2.ROTATE_90_CLOCKWISE, 180: cv2.ROTATE_180, 270: cv2.ROTATE_90_COUNTERCLOCKWISE}


def camera_rotation(profile, role):
    degrees = int(profile.get('cameras', {}).get(role, {}).get('training_rotation_deg', 0)) % 360
    if degrees not in (0, *_ROTATE):
        raise ValueError(f'{role}: training_rotation_deg must be 0, 90, 180 or 270')
    return degrees


def camera_training_size(profile, role):
    """training_resize "native" keeps each camera's own recorded resolution."""
    size = profile['training_resize']
    if size == 'native':
        size = profile.get('cameras', {}).get(role, {}).get('resolution', profile['raw_resolution'])
    width, height = size
    return (height, width) if camera_rotation(profile, role) in (90, 270) else (width, height)


def policy_image(image, profile, role):
    """Recorded/live BGR frame -> rotated, resized RGB policy input."""
    degrees = camera_rotation(profile, role)
    if degrees:
        image = cv2.rotate(image, _ROTATE[degrees])
    resized = training_image(image, camera_training_size(profile, role), profile.get('training_resize_method', 'area'))
    return cv2.cvtColor(resized, cv2.COLOR_BGR2RGB)
