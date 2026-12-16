# SPDX-License-Identifier: MIT
"""Camera fields of view in the model each simulator loads, for the parity report.

The base camera is the one camera with a sensor in both Gazebo and MuJoCo: Gazebo's `camera_sensor` (platform-sw, on `camera_link`;
provisional, platform-sw #53) and MuJoCo's `base_camera`. MuJoCo's head and wrist cameras have no Gazebo sensor to compare with, and
Isaac's import takes no sensors (the import job lists "gazebo plugins and sensors: not imported"). A disagreement is reported as a
declared difference, never hidden: the MuJoCo base camera may take its angle from the datasheet of the real camera (#100) while
Gazebo's sensor is still provisional.

Angles: Gazebo states the horizontal angle and the image size, so its vertical angle is 2 atan(tan(h/2) * height / width). MuJoCo
states the vertical angle (fovy) and, when the camera carries a resolution, its horizontal angle follows the same way.
"""
import math

# MuJoCo camera -> the frames a Gazebo sensor of the same camera is mounted on, and the legacy sensor used when none is. platform-sw
# #53 (merged 7 Dec 2026; in the pin since 19c62eb, not in 8e7a454 or 2ac4070) adds the Gemini 336L as `gemini_rgbd_sensor` (type
# rgbd_camera) on base_camera_link; before it, the base camera's only Gazebo sensor is `camera_sensor` on the legacy camera_link.
PAIRS = {"base_camera": {"frames": ("base_camera_link", "base_camera_color_optical_frame"), "legacy": "camera_sensor"}}
CAMERA_TYPES = ("CAMERA", "RGBD_CAMERA", "DEPTH_CAMERA")


def _vertical(horizontal, width, height):
    return 2 * math.atan(math.tan(horizontal / 2) * height / width)


def _horizontal(vertical, width, height):
    return 2 * math.atan(math.tan(vertical / 2) * width / height)


def gazebo(sdf_text):
    """{sensor name: {...}} for every camera sensor in the SDF sdformat makes of the expansion."""
    from .gazebo_parity import load_sdf_model, sdformat
    sdf = sdformat()
    _, model = load_sdf_model(sdf_text)
    out = {}
    for i in range(model.link_count()):
        link = model.link_by_index(i)
        for k in range(link.sensor_count()):
            sensor = link.sensor_by_index(k)
            kind = next((t for t in CAMERA_TYPES if sensor.type() == getattr(sdf.Sensortype, t)), None)
            if kind is None:
                continue
            c = sensor.camera_sensor()
            h, w, hh = c.horizontal_fov().radian(), c.image_width(), c.image_height()
            out[sensor.name()] = {"type": kind.lower(), "frame": sensor.pose_relative_to() or link.name(), "horizontal_rad": h,
                                  "width": w, "height": hh,
                                  "vertical_rad": _vertical(h, w, hh)}
    return out


def mujoco(m):
    """{camera name: {...}} for every camera of the compiled model."""
    out = {}
    for i in range(m.ncam):
        w, h = (int(v) for v in m.cam_resolution[i])
        vertical = math.radians(float(m.cam_fovy[i]))
        sized = (w, h) != (1, 1)  # MuJoCo's default resolution is 1 x 1: no image size stated
        out[m.camera(i).name] = {"frame": m.body(m.cam_bodyid[i]).name, "vertical_rad": vertical,
                                 "width": w if sized else None, "height": h if sized else None,
                                 "horizontal_rad": _horizontal(vertical, w, h) if sized else None}
    return out


def pair(camera, gz):
    """The Gazebo sensor of MuJoCo camera `camera`: one mounted on the camera's own frames if there is one, else the legacy sensor."""
    spec = PAIRS.get(camera)
    if spec is None:
        return None
    mounted = sorted(n for n, g in gz.items() if g["frame"] in spec["frames"])
    if mounted:
        return mounted[0]
    return spec["legacy"] if spec["legacy"] in gz else None


def compare(gz, mj, tolerance_rad):
    """Per MuJoCo camera: the Gazebo sensor it pairs with and whether the vertical angles agree within tolerance_rad."""
    rows = {}
    for name, cam in sorted(mj.items()):
        sensor = pair(name, gz)
        if sensor is None:
            rows[name] = {"mujoco": cam, "gazebo": None, "same": None, "note": "no Gazebo camera sensor"}
            continue
        g = gz[sensor]
        rows[name] = {"mujoco": cam, "gazebo": {"sensor": sensor, **g},
                      "vertical_difference_rad": cam["vertical_rad"] - g["vertical_rad"],
                      "same": abs(cam["vertical_rad"] - g["vertical_rad"]) <= tolerance_rad}
    return rows
