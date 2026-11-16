import torch

from weldbot.light_aug import LightField, register


def test_shapes_dtypes_and_limits():
    torch.manual_seed(0)
    lf = LightField()
    top = torch.randint(0, 235, (3, 480, 640), dtype=torch.uint8)
    out = lf(top)
    assert out.shape == top.shape and out.dtype == torch.uint8
    assert not torch.equal(out, top)
    f = lf(top.float() / 255)
    assert f.dtype == torch.float32 and 0 <= float(f.min()) and float(f.max()) <= 1
    for _ in range(50):
        g = lf.field(72, 128)
        assert g.shape == (1, 72, 128) and 0.7 - 1e-6 <= float(g.min()) and float(g.max()) <= 1.4 + 1e-6


def test_field_is_smooth_and_position_dependent():
    torch.manual_seed(1)
    g = torch.stack([LightField().field(480, 640) for _ in range(200)])
    step = (g[..., 1:] - g[..., :-1]).abs().max()
    assert float(step) < 0.01                      # 이웃 화소 사이 배율 차 1% 미만 (물체 모양을 안 건드림)
    ratio = g.amax((1, 2, 3)) / g.amin((1, 2, 3))
    assert 1.15 < float(ratio.median()) < 1.6      # 한 화면 안에서 밝은 곳/어두운 곳 배율


def test_blown_out_pixels_are_not_darkened():
    torch.manual_seed(2)
    lf = LightField(level=(0.7, 0.7), tilt=0.0, ripple=0.0, color=(1.0, 1.0))
    img = torch.full((3, 40, 40), 100, dtype=torch.uint8)
    img[:, 10:20, 10:20] = 255
    out = lf(img)
    assert int(out[:, 10:20, 10:20].min()) == 255   # 레이저 점처럼 날아간 곳은 그대로
    assert int(out[0, 0, 0]) == 70                  # 나머지는 0.7배


def test_register_makes_lerobot_find_it():
    register()
    from lerobot.transforms.transforms import ImageTransformConfig, make_transform_from_config
    tf = make_transform_from_config(ImageTransformConfig(weight=1.0, type="LightField", kwargs={}))
    assert isinstance(tf, LightField)
