"""lerobot-train + 무작위 조명 변형(LightField, weldbot/light_aug.py). 인자는 lerobot-train 과 같다.

    .venv/bin/python scripts/train_act_lightfield.py --dataset.root=datasets/real_corner3_v4_mark ... \
        --dataset.image_transforms.enable=true --dataset.image_transforms.tfs="$(tr -d '\n' < scripts/remote_act/aug_lightfield.json)"

lerobot 은 torchvision.transforms.v2 에 있는 변형 이름만 받는다. 여기서 LightField 를 v2 에 넣은 뒤 학습을 시작한다.
이어 학습(--resume=true)도 이 스크립트로 해야 한다(저장된 train_config.json 에 LightField 가 적혀 있음).
이 노트북에서 띄우기: scripts/train_lightfield_local.sh
"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from weldbot.light_aug import register  # noqa: E402

register()

from lerobot.scripts.lerobot_train import main  # noqa: E402

if __name__ == "__main__":
    sys.exit(main())
