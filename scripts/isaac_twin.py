"""Isaac Sim 5.1 URDF/PhysX twin; HTTP observations in, browser images out.

This process never opens a servo port or issues robot commands.
Run: bash scripts/run_isaacsim.sh [--seconds 30] [--gui]
"""
from __future__ import annotations

import argparse
import base64
import json
import math
import os
from pathlib import Path
import signal
import shutil
import time
import urllib.error
import urllib.request
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_yaw", "wrist_roll", "gripper"]


def atomic_bytes(path, content):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(content)
    tmp.replace(path)


def get_json(base, path):
    with urllib.request.urlopen(base + path, timeout=1.0) as r:
        return json.load(r)


def prepare_urdf(output, tcp):
    from weldbot.laser_tool import urdf_text
    tree = ET.ElementTree(ET.fromstring(urdf_text(ROOT / "soarm101_7dof_description/urdf/soarm101_7dof.urdf")))
    for mesh in tree.iter("mesh"):
        prefix = "package://soarm101_7dof_description/"
        name = mesh.attrib["filename"]
        if name.startswith(prefix):
            mesh.set("filename", str(ROOT / "soarm101_7dof_description" / name[len(prefix):]))
    # USD identifiers may not start with digits; preserve source assets and only
    # rename the generated import copies (e.g. 0_sts3215.stl).
    for mesh in tree.iter("mesh"):
        path = Path(mesh.attrib["filename"])
        if path.stem[0].isdigit():
            dest = output / ("mesh_" + path.name)
            shutil.copyfile(path, dest)
            mesh.set("filename", str(dest.resolve()))
    for i, element in enumerate(tree.iter("visual")):
        element.set("name", f"visual_{i}")
    # The source URDF excludes the replaceable torch; mirror the active TCP length.
    from weldbot.scene import tool_mount
    from scipy.spatial.transform import Rotation as Rot
    tool = tool_mount()
    length = float(tool['length'])
    link = ET.SubElement(tree.getroot(), "link", name="torch")
    visual = ET.SubElement(link, "visual")
    ET.SubElement(visual, "origin", xyz=f"{length / 2} 0 0", rpy=f"0 {math.pi / 2} 0")
    geometry = ET.SubElement(visual, "geometry")
    ET.SubElement(geometry, "cylinder", radius=str(tool.get("radius", .006)), length=str(length))
    joint = ET.SubElement(tree.getroot(), "joint", name="isaac_torch_fixed", type="fixed")
    ET.SubElement(joint, "parent", link="gripper_link")
    ET.SubElement(joint, "child", link="torch")
    q=tool['quat']
    rpy=Rot.from_quat([q[1],q[2],q[3],q[0]]).as_euler('xyz')
    ET.SubElement(joint, "origin", xyz=" ".join(map(str,tool['pos'])),rpy=" ".join(map(str,rpy)))
    path = output / "soarm101_isaac.urdf"
    tree.write(path, encoding="unicode", xml_declaration=True)
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--server", default="http://127.0.0.1:8765")
    ap.add_argument("--output", type=Path, default=Path(os.environ.get("WELDBOT_ISAAC_OUTPUT", ROOT / "outputs/isaacsim")))
    ap.add_argument("--seconds", type=float, default=0)
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--rtx", action="store_true", help="Use NVIDIA RTX camera instead of browser rendering")
    args = ap.parse_args()
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=True)
    import fcntl
    lock = (args.output / "process.lock").open("a+")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        lock.seek(0)
        lock.truncate()
        lock.write(str(os.getpid()))
        lock.flush()
    except BlockingIOError:
        raise SystemExit("Isaac twin is already using this output directory")
    source = get_json(args.server, "/api/status")
    geometry = get_json(args.server, "/api/model")
    frames = get_json(args.server, "/api/frames")
    geometry['robot_base_world_m']=frames['base_link']['xyz']
    atomic_bytes(args.output / "model.json", json.dumps(geometry).encode())
    urdf = prepare_urdf(args.output, frames["tcp"]["xyz"])

    from isaacsim import SimulationApp
    render = args.rtx or args.gui
    app = SimulationApp({"headless": not args.gui, "width": 640, "height": 480,
                         "renderer": "RayTracedLighting", "anti_aliasing": 0,
                         "physics_gpu": 0, "active_gpu": 0, "multi_gpu": False},
                         experience="" if render else str(ROOT / "scripts/isaac-app/weldbot.headless.kit"))
    import numpy as np
    from PIL import Image
    from io import BytesIO
    import omni.kit.commands
    import omni.usd
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics, UsdShade, Sdf
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.types import ArticulationAction
    if render:
        from isaacsim.sensors.camera import Camera
    from isaacsim.core.utils.rotations import euler_angles_to_quat
    enable_extension("isaacsim.asset.importer.urdf")
    from isaacsim.asset.importer.urdf import _urdf

    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    try:
        world = World(stage_units_in_meters=1.0, physics_dt=1 / 60, rendering_dt=1 / 30)
        world.get_physics_context().set_gravity(0.0)  # observation mirror; avoid artificial gravity sag
        config = _urdf.ImportConfig()
        config.fix_base = True
        config.merge_fixed_joints = False
        config.self_collision = False  # observational twin; not a collision validation gate
        config.distance_scale = 1.0
        ok, robot_model = omni.kit.commands.execute("URDFParseFile", urdf_path=str(urdf), import_config=config)
        if not ok:
            raise RuntimeError("Isaac URDF parsing failed")
        for joint in robot_model.joints.values():
            joint.drive.strength = 1000.0
            joint.drive.damping = 20.0
        ok, robot_path = omni.kit.commands.execute("URDFImportRobot", urdf_path=str(urdf), urdf_robot=robot_model, import_config=config, get_articulation_root=True)
        if not ok:
            raise RuntimeError("Isaac URDF import failed")
        robot = world.scene.add(SingleArticulation(prim_path=robot_path, name="weldbot"))
        stage = omni.usd.get_context().get_stage()
        light = UsdLux.DomeLight.Define(stage, "/World/Light")
        ambient=geometry['workpiece'].get('booth',{}).get('ambient_lighting',{})
        light.CreateIntensityAttr(ambient.get('dome_intensity_usd',1000))

        def box(path, center, half, color, yaw=0):
            cube = UsdGeom.Cube.Define(stage, path)
            cube.CreateSizeAttr(1.0)
            cube.AddTranslateOp().Set(Gf.Vec3d(*center))
            if yaw:
                cube.AddRotateZOp().Set(math.degrees(yaw))
            cube.AddScaleOp().Set(Gf.Vec3f(*(np.asarray(half) * 2)))
            cube.CreateDisplayColorAttr([Gf.Vec3f(*color[:3])])

        box("/World/Table", [0.275, 0, -0.015], [0.375, 0.9, 0.015], [0.25, 0.29, 0.32])

        def bind_pbr(prim, tag, rgba, pbr):
            material = UsdShade.Material.Define(stage, f"/World/Workpiece/Materials/{tag}")
            shader = UsdShade.Shader.Define(stage, f"/World/Workpiece/Materials/{tag}/Surface")
            shader.CreateIdAttr("UsdPreviewSurface")
            shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgba[:3]))
            shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(pbr.get("metallic",0)))
            shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(pbr.get("roughness",.5)))
            if "emissive" in pbr:
                shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*pbr["emissive"]))
            material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)

        def workpiece(model):
            if stage.GetPrimAtPath("/World/Workpiece"):
                stage.RemovePrim("/World/Workpiece")
            wp = model["workpiece"]
            ambient=wp.get('booth',{}).get('ambient_lighting',{})
            if ambient.get('enabled'):
                room=UsdLux.RectLight.Define(stage,'/World/Workpiece/RoomOpeningLight')
                room.AddTranslateOp().Set(Gf.Vec3d(*ambient['position_m']))
                room.AddRotateYOp().Set(-90)
                room.CreateWidthAttr(ambient['size_m'][0]);room.CreateHeightAttr(ambient['size_m'][1])
                room.CreateNormalizeAttr(False);room.CreateIntensityAttr(ambient['intensity_usd'])
                room.CreateEnableColorTemperatureAttr(True);room.CreateColorTemperatureAttr(ambient['color_temperature_k'])
            for i, item in enumerate(wp.get("lights", [])):
                positions = item.get("led_positions_m", [item["position_m"]])
                for j, position in enumerate(positions):
                    panel = UsdLux.RectLight.Define(stage, f"/World/Workpiece/Light{i}/Diode{j}")
                    panel.AddTranslateOp().Set(Gf.Vec3d(*position))
                    size = item.get("chip_size_m", item["size_m"])
                    panel.CreateWidthAttr(size[0]); panel.CreateHeightAttr(size[1])
                    panel.CreateNormalizeAttr(False)
                    panel.CreateIntensityAttr(item["intensity_usd"] if item.get("enabled",True) else 0)
                    panel.CreateEnableColorTemperatureAttr(True)
                    panel.CreateColorTemperatureAttr(item["color_temperature_k"])
            for i, item in enumerate(([] if wp.get("meshes") else wp.get("boxes", [])) + wp.get("environment", [])):
                box(f"/World/Workpiece/B{i}", item["center"], item["half"], item["rgba"], item.get("yaw", 0))
                if item.get("pbr"):
                    bind_pbr(stage.GetPrimAtPath(f"/World/Workpiece/B{i}"), f"Box{i}", item["rgba"], item["pbr"])
            for i, item in enumerate(wp.get("colliders", [])):
                path = f"/World/Workpiece/Collider{i}"
                box(path, item["pos"], item["half"], [0.3, 0.3, 0.3])
                prim = stage.GetPrimAtPath(path)
                w, x, y, z = item["quat"]
                UsdGeom.Xformable(prim).AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
                UsdGeom.Imageable(prim).CreateVisibilityAttr("invisible")
                UsdPhysics.CollisionAPI.Apply(prim)
            for i, item in enumerate(model["workpiece"].get("cyls", [])):
                cyl = UsdGeom.Cylinder.Define(stage, f"/World/Workpiece/C{i}")
                cyl.CreateRadiusAttr(item["radius"])
                cyl.CreateHeightAttr(item["half_h"] * 2)
                cyl.AddTranslateOp().Set(Gf.Vec3d(*item["center"]))
                cyl.CreateDisplayColorAttr([Gf.Vec3f(*item["rgba"][:3])])
            for i, item in enumerate(model["workpiece"].get("jig", []) + model["workpiece"].get("meshes", [])):
                mesh = UsdGeom.Mesh.Define(stage, f"/World/Workpiece/Jig{i}")
                vertices = np.frombuffer(base64.b64decode(item["v"]), dtype=np.float32).reshape(-1, 3)
                faces = np.frombuffer(base64.b64decode(item["f"]), dtype=np.uint32).reshape(-1, 3)
                mesh.CreatePointsAttr(vertices.tolist())
                mesh.CreateFaceVertexCountsAttr([3] * len(faces))
                mesh.CreateFaceVertexIndicesAttr(faces.flatten().tolist())
                mesh.AddTranslateOp().Set(Gf.Vec3d(*item["pos"]))
                w, x, y, z = item["quat"]
                mesh.AddOrientOp().Set(Gf.Quatf(w, Gf.Vec3f(x, y, z)))
                mesh.CreateDisplayColorAttr([Gf.Vec3f(*item["rgba"][:3])])
                mesh.CreateSubdivisionSchemeAttr("none")
                if item.get("pbr"):
                    pbr = item["pbr"]
                    triangles = vertices[faces]
                    normals = np.cross(triangles[:,1]-triangles[:,0], triangles[:,2]-triangles[:,0])
                    normals /= np.maximum(np.linalg.norm(normals,axis=1,keepdims=True),1e-12)
                    mesh.CreateNormalsAttr(np.repeat(normals,3,axis=0).tolist())
                    mesh.SetNormalsInterpolation("faceVarying")
                    bind_pbr(mesh.GetPrim(), f"Pbr{i}", item["rgba"], pbr)

        workpiece(geometry)
        from weldbot.sim_surfaces import apply_usd_surfaces
        apply_usd_surfaces(stage,geometry)
        if render:
            camera = Camera(prim_path="/World/Camera", position=np.array([-.08, -.38, .38]),
                            orientation=euler_angles_to_quat(np.array([0, 28, 40]), degrees=True),
                            resolution=(640, 480), frequency=15)
        world.reset()
        robot.set_world_pose(position=np.array(frames["base_link"]["xyz"]))
        if render:
            camera.initialize()
        indices = [robot.get_dof_index(name) for name in JOINTS]
        q = np.asarray(source["q"], float)
        robot.set_joint_positions(q, joint_indices=indices)
        stage.GetRootLayer().Export(str(args.output / "weldbot_scene.usda"))
        count, version, last_input, last_frame, last_poll = 0, source["wp_version"], 0.0, 0.0, 0.0
        started = time.monotonic()
        while running and app.is_running() and (not args.seconds or time.monotonic() - started < args.seconds):
            now = time.monotonic()
            connected = now - last_input < 2
            if now - last_poll >= 1 / 30:
                last_poll = now
                try:
                    source = get_json(args.server, "/api/status")
                    real = source.get("real", {})
                    is_real = real.get("connected") or real.get("teleop")
                    candidate = np.asarray(real["q"] if is_real else source["q"], float)
                    if candidate.shape != (7,) or not np.isfinite(candidate).all():
                        raise ValueError("Invalid joint observation")
                    q = candidate
                    last_input, connected = now, True
                    if source["wp_version"] != version:
                        geometry = get_json(args.server, "/api/model")
                        workpiece(geometry)
                        apply_usd_surfaces(stage,geometry)
                        stage.GetRootLayer().Export(str(args.output / "weldbot_scene.usda"))
                        f = get_json(args.server, "/api/frames")
                        geometry['robot_base_world_m']=f['base_link']['xyz']
                        atomic_bytes(args.output / "model.json", json.dumps(geometry).encode())
                        robot.set_world_pose(position=np.array(f["base_link"]["xyz"]))
                        version = source["wp_version"]
                except (OSError, ValueError, KeyError, urllib.error.URLError) as e:
                    print(f"Input unavailable: {e}", flush=True)
            robot.apply_action(ArticulationAction(joint_positions=q, joint_indices=np.array(indices)))
            # Two 60 Hz physics substeps per 30 Hz observation cycle.
            world.step(render=False)
            world.step(render=render)
            if now - last_frame >= 0.1:
                last_frame = now
                if render:
                    rgba = camera.get_rgba()
                    if rgba is not None and rgba.size:
                        buf = BytesIO()
                        Image.fromarray(rgba[:, :, :3].astype(np.uint8)).save(buf, format="JPEG", quality=80)
                        atomic_bytes(args.output / "frame.jpg", buf.getvalue())
                count += 1
                actual = robot.get_joint_positions(joint_indices=indices)
                view = robot._articulation_view
                transforms = view._physics_view.get_link_transforms()[0]
                # PhysX tensors use xyzw; browser/model payload uses wxyz.
                poses = {name: {"pos": t[:3].tolist(), "quat": [float(t[6]), *t[3:6].tolist()]}
                         for name, t in zip(view.body_names, transforms)}
                state = {"time": time.time(), "engine": "Isaac Sim 5.1.0 / PhysX", "frames": count,
                         "visualization": "rtx" if render else "browser_3d", "poses": poses,
                         "workpiece_name": geometry["workpiece"]["name"],
                         "lighting": {"bars": len(geometry["workpiece"].get("lights",[])),
                                      "emitters": sum(len(l.get("led_positions_m",[])) for l in geometry["workpiece"].get("lights",[])),
                                      "enabled": any(l.get("enabled",True) for l in geometry["workpiece"].get("lights",[]))},
                         "workpiece_meshes": [item["name"] for item in geometry["workpiece"].get("meshes", [])],
                         "joint_names": JOINTS, "q": actual.tolist(), "target_q": q.tolist(),
                         "source": "follower" if source.get("real", {}).get("teleop") or source.get("real", {}).get("connected") else "web_twin",
                         "input_connected": connected, "scene_version": version,
                         "max_joint_error_deg": float(np.rad2deg(np.max(np.abs(actual - q))))}
                atomic_bytes(args.output / "status.json", json.dumps(state).encode())
                if count == 1:
                    print("Isaac twin ready: http://localhost:8765/isaac", flush=True)
            time.sleep(max(0, 1 / 30 - (time.monotonic() - now)))
    finally:
        app.close()


if __name__ == "__main__":
    main()
