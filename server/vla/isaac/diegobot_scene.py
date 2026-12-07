"""Isaac Lab scene pieces of diegobot at its workplace, with the head and wrist cameras placed as on the real robot.

Import only after the simulation app has started (``launch_simulation``).
"""

import math
import os
import re

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg, AssetBaseCfg, RigidObjectCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import CameraCfg
from isaaclab.utils import configclass

ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
# The converter keeps every URDF link as a nested prim, so links are given by their full path.
BASE = '{ENV_REGEX_NS}/Robot/Geometry/base_footprint/base_link'
GRIPPER_LINK = (f'{BASE}/arm_mount_link/arm_base_link/shoulder_link/upper_arm_link/lower_arm_link/wrist_link/'
                'gripper_link')
HEAD_CAMERA_LINK = f'{BASE}/head_base_link/head_pan_link/head_tilt_link/head_camera_link'
WRIST_CAMERA_LINK = f'{GRIPPER_LINK}/arm_camera_mount_link/hp60c_link/hp60c_calib_link/hp60c_upright_link'
# Head pose the episodes are recorded and run with (make vla-collect-manual, policy_runner).
HEAD_PAN = -0.077
HEAD_TILT = -0.86
# Arm pose the real episodes start from (the policy runner's home pose).
HOME_JOINTS = (0.0, -1.6, 1.33, 1.39, -1.46, 0.0)
BLOCK_SIZE = (0.06, 0.03, 0.03)

# Real-robot looks by mesh, each (linear colour, roughness, specular colour level): the printed SO-101 parts are white,
# the plates mounting the arm and the head to the chassis ivory, the printed head arm and the arm's driver board
# plate orange, the wrist camera silver, the rest (servos, chassis, head camera) black.
LOOKS = {
    'arm_white': ((0.82, 0.82, 0.80), 0.9, 0.02),
    # Ivory mounting plates; linear RGB of about sRGB (238, 231, 216).
    'ivory': ((0.85, 0.80, 0.69), 0.9, 0.02),
    # Bambu Lab PLA Tough+ Orange (12301), sRGB #DC3A27 in linear RGB.
    'orange': ((0.716, 0.042, 0.020), 0.6, 0.04),
    # Brushed-metal look of the wrist camera's casing: grey base with a strong, slightly blurred reflection.
    'silver': ((0.40, 0.40, 0.41), 0.35, 0.55),
    # Slightly glossy like the real plastic, so edges and screw heads show instead of a flat silhouette.
    'part_black': ((0.02, 0.02, 0.02), 0.35, 0.06),
}
# Linear RGB of the real block's blue.
BLOCK_BLUE = (0.012, 0.12, 0.70)


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


# Real cameras by scene entity: URDF link, prim name, colour intrinsics (fx, fy, cx, cy) from camera_info, image size,
# and the drivers' static TF from the link to the colour optical frame.
CAMERAS = {
    'head_camera': (HEAD_CAMERA_LINK, 'head_cam', (406.371, 406.475, 419.607, 237.234), (848, 480),
                    (0.0, -0.024, 0.0), (0.5, -0.5, 0.5, -0.5)),
    'wrist_camera': (WRIST_CAMERA_LINK, 'wrist_cam', (594.288, 593.767, 301.633, 240.482), (640, 480),
                     (0.002, -0.012, 0.0), (-0.501, 0.502, -0.496, 0.501)),
}


def render_window(intrinsics, size):
    """Rendered size and crop offset that put the real principal point where it is in the real image.

    Omniverse cameras always look through the image centre, so a larger image centred on the principal point is
    rendered and the real-sized window is cut from it (the remaining offset is under half a pixel).
    """
    (_, _, cx, cy), (w, h) = intrinsics, size
    rw, rh = math.ceil(2 * max(cx, w - cx)), math.ceil(2 * max(cy, h - cy))
    ox = min(max(round(rw / 2 - cx), 0), rw - w)
    oy = min(max(round(rh / 2 - cy), 0), rh - h)
    return (rw, rh), (ox, oy)


def camera(name):
    link, prim, (fx, fy, _, _), _, pos, rot = CAMERAS[name]
    (rw, rh), _ = render_window(CAMERAS[name][2], CAMERAS[name][3])
    k = [fx, 0.0, rw / 2, 0.0, fy, rh / 2, 0.0, 0.0, 1.0]
    return CameraCfg(
        prim_path=f'{link}/{prim}',
        update_period=0.0,
        width=rw,
        height=rh,
        data_types=['rgb'],
        spawn=sim_utils.PinholeCameraCfg.from_intrinsic_matrix(
            intrinsic_matrix=k, width=rw, height=rh, clipping_range=(0.01, 20.0)),
        offset=CameraCfg.OffsetCfg(pos=pos, rot=rot, convention='ros'),
    )


def camera_rgb(scene, name):
    """(num_envs, H, W, 3) uint8 image of the real camera's size and principal point."""
    (w, h), ((ox, oy)) = CAMERAS[name][3], render_window(CAMERAS[name][2], CAMERAS[name][3])[1]
    return scene[name].data.output['rgb'].torch[:, oy:oy + h, ox:ox + w, :3]


def head_camera():
    return camera('head_camera')


def wrist_camera():
    return camera('wrist_camera')


def robot_cfg(usd, joints=HOME_JOINTS):
    return ArticulationCfg(
        prim_path='{ENV_REGEX_NS}/Robot',
        spawn=sim_utils.UsdFileCfg(usd_path=os.path.abspath(usd)),
        init_state=ArticulationCfg.InitialStateCfg(
            joint_pos={**dict(zip(ARM_JOINTS, joints)), 'head_pan': HEAD_PAN, 'head_tilt': HEAD_TILT, 'wheel_.*': 0.0}),
        actuators={
            'arm': ImplicitActuatorCfg(joint_names_expr=ARM_JOINTS, stiffness=400.0, damping=20.0),
            # The head only holds a fixed pose; a softer drive lets it sag and shifts the head camera view.
            'head': ImplicitActuatorCfg(joint_names_expr=['head_pan', 'head_tilt'], stiffness=5000.0, damping=100.0),
            'wheels': ImplicitActuatorCfg(joint_names_expr=['wheel_.*'], stiffness=0.0, damping=10.0),
        },
    )


def block_cfg(x=0.25, y=0.10, yaw=0.0, ghost=False):
    return RigidObjectCfg(
        prim_path='{ENV_REGEX_NS}/Block',
        spawn=sim_utils.CuboidCfg(
            size=BLOCK_SIZE,
            rigid_props=sim_utils.RigidBodyPropertiesCfg(kinematic_enabled=ghost),
            mass_props=sim_utils.MassPropertiesCfg(mass=0.02),
            collision_props=sim_utils.CollisionPropertiesCfg(collision_enabled=not ghost),
            visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=BLOCK_BLUE),
        ),
        init_state=RigidObjectCfg.InitialStateCfg(pos=(x, y, BLOCK_SIZE[2] / 2), rot=yaw_quat(yaw)),
    )


@configclass
class DiegobotSceneCfg(InteractiveSceneCfg):
    """Robot, block and cameras; ``robot`` has to be filled in with :func:`robot_cfg`."""

    # The ground plane only collides; the floor look comes from the textured mesh made by Floor.
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg(visible=False))
    dome_light = AssetBaseCfg(prim_path='/World/dome_light',
                              spawn=sim_utils.DomeLightCfg(intensity=600.0, color=(1.0, 0.97, 0.92)))
    # Ceiling light: a directional light from above and slightly in front gives the shading the dome light lacks.
    ceiling_light = AssetBaseCfg(prim_path='/World/ceiling_light',
                                 spawn=sim_utils.DistantLightCfg(intensity=0.0, angle=20.0, color=(1.0, 0.97, 0.92)),
                                 init_state=AssetBaseCfg.InitialStateCfg(rot=(0.0, 0.2588, 0.0, 0.9659)))
    robot: ArticulationCfg = None
    block = block_cfg()
    head_camera = head_camera()
    wrist_camera = wrist_camera()


class Floor:
    """Textured square floor at z=0 whose image, rotation and repeat length can be changed while running."""

    def __init__(self, stage, path, texture, tile, yaw=0.0, size=6.0):
        from pxr import Sdf, UsdGeom, UsdShade

        self.size = size
        h = size / 2
        self.mesh = UsdGeom.Mesh.Define(stage, path)
        self.mesh.CreatePointsAttr([(-h, -h, 0.0), (h, -h, 0.0), (h, h, 0.0), (-h, h, 0.0)])
        self.mesh.CreateFaceVertexCountsAttr([4])
        self.mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        self.mesh.CreateNormalsAttr([(0.0, 0.0, 1.0)] * 4)
        self.st = UsdGeom.PrimvarsAPI(self.mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray,
                                                               UsdGeom.Tokens.vertex)
        material = UsdShade.Material.Define(stage, f'{path}_material')
        shader = UsdShade.Shader.Define(stage, f'{path}_material/surface')
        shader.CreateIdAttr('UsdPreviewSurface')
        shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.55)
        reader = UsdShade.Shader.Define(stage, f'{path}_material/st_reader')
        reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        image = UsdShade.Shader.Define(stage, f'{path}_material/image')
        image.CreateIdAttr('UsdUVTexture')
        self.file = image.CreateInput('file', Sdf.ValueTypeNames.Asset)
        image.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('repeat')
        image.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('repeat')
        image.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(image.ConnectableAPI(), 'rgb')
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
        UsdShade.MaterialBindingAPI.Apply(self.mesh.GetPrim()).Bind(material)
        self.set(texture, tile, yaw)

    def set(self, texture, tile, yaw):
        """``tile``: floor length one texture image covers [m]; ``yaw``: rotation of the pattern [rad]."""
        from pxr import Gf, UsdGeom

        n = self.size / tile
        self.file.Set(texture)
        self.st.Set([(0.0, 0.0), (n, 0.0), (n, n), (0.0, n)])
        UsdGeom.XformCommonAPI(self.mesh).SetRotate(Gf.Vec3f(0.0, 0.0, math.degrees(yaw)))


def floor_textures(folder):
    return [os.path.abspath(os.path.join(folder, f)) for f in sorted(os.listdir(folder))
            if f.lower().endswith(('.png', '.jpg', '.jpeg'))]


def floor_texture(folder, name):
    return next(f for f in floor_textures(folder) if os.path.splitext(os.path.basename(f))[0] == name)


def make_looks(stage):
    from pxr import Gf, Sdf, UsdShade

    for name, (color, roughness, specular) in LOOKS.items():
        sim_utils.spawn_preview_surface(f'/World/Looks/{name}',
                                        sim_utils.PreviewSurfaceCfg(diffuse_color=color, roughness=roughness))
        # The default dielectric reflection adds a grey sheen that turns black parts mid-grey under the dome light.
        shader = UsdShade.Shader(stage.GetPrimAtPath(f'/World/Looks/{name}/Shader'))
        shader.CreateInput('useSpecularWorkflow', Sdf.ValueTypeNames.Int).Set(1)
        shader.CreateInput('specularColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(specular, specular, specular))


IVORY_MESHES = ('arm_mount', 'base_chassis_linker')
SILVER_MESHES = ('camera_NUWA_HP60C',)
BLACK_PRINTED_MESHES = ('moving_jaw_so101_v1',)
ORANGE_MESHES = ('base', 'pan_base_linker', 'pan_arm_bottom', 'pan_arm_pillar', 'pan_arm_top', 'tilt_arm',
                 'waveshare_mounting_plate_so101_v2')


def look_of(mesh_holder):
    # The converter appends _1, _2 ... when one link uses the same mesh twice.
    name = re.sub(r'_\d+$', '', mesh_holder)
    if name in IVORY_MESHES:
        return 'ivory'
    if name in ORANGE_MESHES:
        return 'orange'
    if name in SILVER_MESHES:
        return 'silver'
    if name in BLACK_PRINTED_MESHES:
        return 'part_black'
    if 'so101' in name:
        return 'arm_white'
    return 'part_black'


def paint_robot(stage, robot_path):
    import isaaclab.sim.utils.prims as prim_utils
    from pxr import Usd

    # Each URDF visual becomes an Xform named after its mesh file under the link Xform that owns it.
    for prim in list(Usd.PrimRange(stage.GetPrimAtPath(f'{robot_path}/Geometry'))):
        mesh_holder = prim.GetName()
        if prim.GetTypeName() != 'Xform' or mesh_holder.endswith('_link') or mesh_holder == 'base_footprint':
            continue
        # Visuals are instanceable references whose meshes carry their own URDF colours; un-instance to override.
        prim.SetInstanceable(False)
        look = look_of(mesh_holder)
        prim_utils.bind_visual_material(prim.GetPath(), f'/World/Looks/{look}', stage=stage)


def dress_scene(stage, num_envs, texture, tile, yaw, floor_size=6.0):
    """Real-robot colours and a textured floor under each env; the robot USD and the ground plane alone look different.

    Returns the floors, one per env, so their look can be changed per episode.
    """
    make_looks(stage)
    floors = []
    for i in range(num_envs):
        paint_robot(stage, f'/World/envs/env_{i}/Robot')
        floors.append(Floor(stage, f'/World/envs/env_{i}/Floor', texture, tile, yaw, floor_size))
    return floors


def block_shader(stage, env_index):
    """UsdPreviewSurface of the block in one env, to recolour that env's block only."""
    from pxr import Usd, UsdShade

    for prim in Usd.PrimRange(stage.GetPrimAtPath(f'/World/envs/env_{env_index}/Block')):
        shader = UsdShade.Shader(prim)
        if shader and shader.GetInput('diffuseColor'):
            return shader
    return None
