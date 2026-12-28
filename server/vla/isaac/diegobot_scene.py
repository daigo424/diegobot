"""Isaac Labの場面の部品。作業場所に置いたdiegobotで、頭部・手首カメラは実機と同じ位置に付ける。

シミュレーターのアプリが起動してから(`launch_simulation`の後に)importする。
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
# 変換ツールはURDFのリンクを入れ子のprimのまま残すため、リンクは全部のパスで指定する。
BASE = '{ENV_REGEX_NS}/Robot/Geometry/base_footprint/base_link'
GRIPPER_LINK = (f'{BASE}/arm_mount_link/arm_base_link/shoulder_link/upper_arm_link/lower_arm_link/wrist_link/'
                'gripper_link')
HEAD_CAMERA_LINK = f'{BASE}/head_base_link/head_pan_link/head_tilt_link/head_camera_link'
WRIST_CAMERA_LINK = f'{GRIPPER_LINK}/arm_camera_mount_link/hp60c_link/hp60c_calib_link/hp60c_upright_link'
# 記録するときも動かすときも使う、頭部の向き(make vla-collect-manual・policy_runnerと同じ)。
HEAD_PAN = -0.077
HEAD_TILT = -0.86
# 実機のエピソードが始まるアームの姿勢(policy_runnerの始めの姿勢)。
HOME_JOINTS = (0.0, -1.6, 1.33, 1.39, -1.46, 0.0)
BLOCK_SIZE = (0.06, 0.03, 0.03)

# 実機に合わせた、メッシュごとの見た目(線形RGBの色、粗さ、鏡面反射の強さ)。SO-101の印刷部品は白、アームと頭部を車体に
# 付ける板はアイボリー、頭部アームとアームのドライバー基板の板はオレンジ、手首カメラは銀、残り(サーボ・車体・頭部カメラ)は黒。
LOOKS = {
    'arm_white': ((0.82, 0.82, 0.80), 0.9, 0.02),
    # アイボリーの取り付け板。sRGBの(238, 231, 216)あたりを線形RGBに直した値。
    'ivory': ((0.85, 0.80, 0.69), 0.9, 0.02),
    # Bambu LabのPLA Tough+ Orange(12301)。sRGBの#DC3A27を線形RGBに直した値。
    'orange': ((0.716, 0.042, 0.020), 0.6, 0.04),
    # 手首カメラの外装の、つや消し金属の見た目。灰色の地に、少しぼけた強い反射を付ける。
    'silver': ((0.40, 0.40, 0.41), 0.35, 0.55),
    # 実物の樹脂のように少しつやを付ける。つやが無いと、縁やねじの頭が見えず、のっぺりした影になる。
    'part_black': ((0.02, 0.02, 0.02), 0.35, 0.06),
}
# 実物の積み木の青(線形RGB)。
BLOCK_BLUE = (0.012, 0.12, 0.70)


def yaw_quat(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


# 場面での名前ごとの実機のカメラ: URDFのリンク、primの名前、camera_infoのカラーの内部パラメータ(fx, fy, cx, cy)、
# 画像の大きさ、ドライバーが出すリンク→カラーの光学フレームの固定TF。
CAMERAS = {
    'head_camera': (HEAD_CAMERA_LINK, 'head_cam', (406.371, 406.475, 419.607, 237.234), (848, 480),
                    (0.0, -0.024, 0.0), (0.5, -0.5, 0.5, -0.5)),
    'wrist_camera': (WRIST_CAMERA_LINK, 'wrist_cam', (594.288, 593.767, 301.633, 240.482), (640, 480),
                     (0.002, -0.012, 0.0), (-0.501, 0.502, -0.496, 0.501)),
}


def render_window(intrinsics, size):
    """実機の画像と同じ所に光軸の中心(主点)が来るようにする、描く画像の大きさと切り出す位置。

    Omniverseのカメラは必ず画像の真ん中を光軸が通る。そのため、主点が真ん中になる大きめの画像を描き、
    そこから実機と同じ大きさを切り出す(残るずれは1画素より小さい)。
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
    """実機のカメラと同じ大きさ・主点の画像。(num_envs, H, W, 3)のuint8。"""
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
            # 頭部は決まった姿勢を保つだけ。駆動を弱くすると重さで下がり、頭部カメラの写る範囲がずれる。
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
    """ロボット・積み木・カメラ。`robot`は`robot_cfg`で作って入れる。"""

    # この地面は当たり判定だけに使う。床の見た目は、Floorが作る画像付きのメッシュで出す。
    ground = AssetBaseCfg(prim_path='/World/ground', spawn=sim_utils.GroundPlaneCfg(visible=False))
    dome_light = AssetBaseCfg(prim_path='/World/dome_light',
                              spawn=sim_utils.DomeLightCfg(intensity=600.0, color=(1.0, 0.97, 0.92)))
    # 天井の照明。真上より少し前からの平行な光で、ドームライトだけでは出ない陰影を付ける。
    ceiling_light = AssetBaseCfg(prim_path='/World/ceiling_light',
                                 spawn=sim_utils.DistantLightCfg(intensity=0.0, angle=20.0, color=(1.0, 0.97, 0.92)),
                                 init_state=AssetBaseCfg.InitialStateCfg(rot=(0.0, 0.2588, 0.0, 0.9659)))
    robot: ArticulationCfg = None
    block = block_cfg()
    head_camera = head_camera()
    wrist_camera = wrist_camera()


class Floor:
    """z=0に置く、画像を貼った四角い床。画像・回転・模様の大きさを、動かしている間に変えられる。"""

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
        """`tile`は画像1枚分が床で占める長さ[m]、`yaw`は模様の回転[rad]。"""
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
        # 既定の反射のままだと、ドームライトの下で灰色のてかりが付き、黒い部品が灰色に見える。
        shader = UsdShade.Shader(stage.GetPrimAtPath(f'/World/Looks/{name}/Shader'))
        shader.CreateInput('useSpecularWorkflow', Sdf.ValueTypeNames.Int).Set(1)
        shader.CreateInput('specularColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(specular, specular, specular))


IVORY_MESHES = ('arm_mount', 'base_chassis_linker')
SILVER_MESHES = ('camera_NUWA_HP60C',)
BLACK_PRINTED_MESHES = ('moving_jaw_so101_v1',)
ORANGE_MESHES = ('base', 'pan_base_linker', 'pan_arm_bottom', 'pan_arm_pillar', 'pan_arm_top', 'tilt_arm',
                 'waveshare_mounting_plate_so101_v2')


def look_of(mesh_holder):
    # 同じリンクで同じメッシュを2回使うと、変換ツールが名前の後ろに_1、_2…を付ける。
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

    # URDFのvisualはそれぞれ、持ち主のリンクのXformの下に、メッシュのファイル名が付いたXformになる。
    for prim in list(Usd.PrimRange(stage.GetPrimAtPath(f'{robot_path}/Geometry'))):
        mesh_holder = prim.GetName()
        if prim.GetTypeName() != 'Xform' or mesh_holder.endswith('_link') or mesh_holder == 'base_footprint':
            continue
        # visualは共有された参照(インスタンス)で、メッシュがURDFの色を持っている。色を上書きできるよう共有をやめる。
        prim.SetInstanceable(False)
        look = look_of(mesh_holder)
        prim_utils.bind_visual_material(prim.GetPath(), f'/World/Looks/{look}', stage=stage)


def dress_scene(stage, num_envs, texture, tile, yaw, floor_size=6.0):
    """実機に合わせた色をロボットに塗り、環境ごとに画像を貼った床を敷く。ロボットのUSDと地面だけでは、実機と見た目が違うため。

    エピソードごとに床の見た目を変えられるよう、環境ごとの床を並べて返す。
    """
    make_looks(stage)
    floors = []
    for i in range(num_envs):
        paint_robot(stage, f'/World/envs/env_{i}/Robot')
        floors.append(Floor(stage, f'/World/envs/env_{i}/Floor', texture, tile, yaw, floor_size))
    return floors


def block_shader(stage, env_index):
    """1つの環境の積み木のUsdPreviewSurface。その環境の積み木だけ色を変えるために使う。"""
    from pxr import Usd, UsdShade

    for prim in Usd.PrimRange(stage.GetPrimAtPath(f'/World/envs/env_{env_index}/Block')):
        shader = UsdShade.Shader(prim)
        if shader and shader.GetInput('diffuseColor'):
            return shader
    return None
