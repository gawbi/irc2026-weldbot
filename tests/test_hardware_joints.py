import json
import os

from weldbot.hardware import ALL_JOINTS, CALIB_PATH, ROOT


def test_joint_names_match_calibration():
    # hardware.py 가 scene.py 없이 관절 이름을 직접 들고 있으므로 보정 파일과 어긋나지 않는지 본다
    with open(CALIB_PATH, encoding="utf-8") as f:
        d = json.load(f)
    names = [j["name"] for j in d["joints"]]
    assert names == ALL_JOINTS
    assert os.path.isdir(os.path.join(ROOT, "weldbot"))
