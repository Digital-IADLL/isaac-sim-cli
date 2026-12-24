"""迁移 tea_demo 的空腔茶具。保留各环的分段、材质与碰撞，不引入本机运行入口或粒子系统。"""

import math

from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics, UsdShade

from geometry.tea import COM, CUP_HEIGHT, CUP_RADIUS, INERTIA, MASS


def surface(stage, path, color, roughness=0.25, metallic=0.0):
    """用同一套 PreviewSurface 着色器给茶具和桌面着色，不引入外部材质依赖。"""
    material = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(metallic)
    material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return material


def _bind(prim, material):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)


def _collider(prim, contact=0.001):
    UsdPhysics.CollisionAPI.Apply(prim)
    px = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    px.CreateContactOffsetAttr(contact)
    px.CreateRestOffsetAttr(0.0)


def _mesh(stage, path, points, faces, material, collision=True):
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in points])
    mesh.CreateFaceVertexCountsAttr([len(f) for f in faces])
    mesh.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    _bind(mesh.GetPrim(), material)
    if collision:
        _collider(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
    return mesh


_BOX_FACES = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4),
              (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]


def _box(stage, path, center, size, material, collision=True):
    x, y, z = center
    a, b, c = (v * 0.5 for v in size)
    points = [(x-a, y-b, z-c), (x+a, y-b, z-c),
              (x+a, y+b, z-c), (x-a, y+b, z-c),
              (x-a, y-b, z+c), (x+a, y-b, z+c),
              (x+a, y+b, z+c), (x-a, y+b, z+c)]
    return _mesh(stage, path, points, _BOX_FACES, material, collision)


def _ring_band(stage, path, z0, z1, inner0, outer0, inner1, outer1,
               material, sectors=40, front_opening=False):
    """将环壁逐片做成凸体，杯腔和壶嘴开口不会被单一碰撞凸包封死。"""
    for i in range(sectors):
        a0 = 2.0 * math.pi * (i - 0.5) / sectors
        a1 = 2.0 * math.pi * (i + 0.5) / sectors
        amid = math.atan2(math.sin((a0+a1)/2), math.cos((a0+a1)/2))
        if front_opening and abs(amid) < math.radians(23.0):
            continue
        points = []
        for z, inner, outer in [(z0, inner0, outer0), (z1, inner1, outer1)]:
            points.extend([(inner*math.cos(a0), inner*math.sin(a0), z),
                           (outer*math.cos(a0), outer*math.sin(a0), z),
                           (outer*math.cos(a1), outer*math.sin(a1), z),
                           (inner*math.cos(a1), inner*math.sin(a1), z)])
        _mesh(stage, f"{path}_{i:02d}", points, _BOX_FACES, material)


def _cylinder(stage, path, radius, height, z, material, collision=True):
    cylinder = UsdGeom.Cylinder.Define(stage, path)
    cylinder.CreateRadiusAttr(radius)
    cylinder.CreateHeightAttr(height)
    cylinder.CreateAxisAttr("Z")
    cylinder.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, z))
    _bind(cylinder.GetPrim(), material)
    if collision:
        _collider(cylinder.GetPrim())
    return cylinder


def create_teapot(stage, path, position):
    """壶体、盖、壶嘴与 D 形把手组成同一个自由刚体，位置参数为壶底中心。"""
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(*position))
    root.AddOrientOp().Set(Gf.Quatf(1.0))
    rigid = UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    rigid.CreateKinematicEnabledAttr(False)
    mass = UsdPhysics.MassAPI.Apply(root.GetPrim())
    mass.CreateMassAttr(MASS)
    mass.CreateCenterOfMassAttr(Gf.Vec3f(*COM))
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*INERTIA))
    px = PhysxSchema.PhysxRigidBodyAPI.Apply(root.GetPrim())
    px.CreateEnableCCDAttr(True)
    px.CreateSolverPositionIterationCountAttr(32)
    px.CreateSolverVelocityIterationCountAttr(1)
    material = surface(stage, path + "/Looks/Celadon", (0.07, 0.36, 0.29), 0.2)
    trim = surface(stage, path + "/Looks/Brass", (0.55, 0.31, 0.10), 0.3, 0.65)
    friction = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    friction.CreateStaticFrictionAttr(1.2)
    friction.CreateDynamicFrictionAttr(1.0)
    friction.CreateRestitutionAttr(0.0)
    UsdShade.MaterialBindingAPI.Apply(root.GetPrim()).Bind(material, materialPurpose="physics")

    _cylinder(stage, path + "/Base", 0.049, 0.010, 0.005, material)
    # 壶腹逐段变径，肩部和上口在 +X 方向留出壶嘴通道。
    _ring_band(stage, path + "/Lower", 0.007, 0.035, 0.042, 0.049, 0.052, 0.061, material)
    _ring_band(stage, path + "/Belly", 0.035, 0.070, 0.052, 0.061, 0.050, 0.059, material)
    _ring_band(stage, path + "/Shoulder", 0.070, 0.103, 0.050, 0.059, 0.043, 0.052,
               material, front_opening=True)
    _ring_band(stage, path + "/Rim", 0.101, 0.105, 0.043, 0.053, 0.043, 0.053,
               trim, front_opening=True)
    # 壶盖与壶身固连，前端与出水通道相接。
    _cylinder(stage, path + "/Lid", 0.046, 0.005, 0.107, material)
    knob = UsdGeom.Sphere.Define(stage, path + "/LidKnob")
    knob.CreateRadiusAttr(0.009)
    knob.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 0.117))
    _bind(knob.GetPrim(), trim)
    _collider(knob.GetPrim())

    # 壶嘴由斜底与两侧壁围成，出口底面亦用作对准基准。
    floor = [(0.044,-0.025,0.065), (0.120,-0.017,0.086),
             (0.120,0.017,0.086), (0.044,0.025,0.065),
             (0.044,-0.025,0.073), (0.120,-0.017,0.094),
             (0.120,0.017,0.094), (0.044,0.025,0.073)]
    _mesh(stage, path + "/SpoutFloor", floor, _BOX_FACES, material)
    for sign, label in [(-1, "Right"), (1, "Left")]:
        points = [(0.044,sign*0.025,0.065), (0.120,sign*0.017,0.086),
                  (0.120,sign*0.023,0.086), (0.044,sign*0.032,0.065),
                  (0.044,sign*0.025,0.103), (0.120,sign*0.017,0.112),
                  (0.120,sign*0.023,0.112), (0.044,sign*0.032,0.103)]
        _mesh(stage, path + "/Spout" + label, points, _BOX_FACES, material)

    # 从后方夹持竖柄，22 毫米的宽度沿 Y 方向。
    _box(stage, path + "/HandleGrip", (-0.103, 0.0, 0.068), (0.020, 0.022, 0.068), material)
    _box(stage, path + "/HandleUpper", (-0.077, 0.0, 0.101), (0.067, 0.022, 0.012), material)
    _box(stage, path + "/HandleLower", (-0.077, 0.0, 0.034), (0.067, 0.022, 0.012), material)
    return root.GetPrim()


def create_cup(stage, path, position):
    """固定空杯仍有杯底、杯壁、杯沿、杯托和侧把手的碰撞形状。"""
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(*position))
    material = surface(stage, path + "/Looks/Ivory", (0.88, 0.83, 0.70), 0.24)
    trim = surface(stage, path + "/Looks/CeladonTrim", (0.07, 0.30, 0.24), 0.20)
    _cylinder(stage, path + "/Base", 0.068, 0.012, 0.006, material)
    _ring_band(stage, path + "/Wall", 0.008, CUP_HEIGHT, CUP_RADIUS,
               0.068, CUP_RADIUS, 0.068, material)
    _ring_band(stage, path + "/Rim", CUP_HEIGHT-0.003, CUP_HEIGHT+0.002,
               CUP_RADIUS, 0.069, CUP_RADIUS, 0.069, trim)
    _cylinder(stage, path + "/Saucer", 0.087, 0.006, -0.002, trim)
    # 杯柄朝外，不封闭杯口。
    _box(stage, path + "/HandleTop", (0.0, 0.080, 0.074), (0.016, 0.048, 0.014), material)
    _box(stage, path + "/HandleSide", (0.0, 0.100, 0.052), (0.016, 0.014, 0.050), material)
    _box(stage, path + "/HandleBottom", (0.0, 0.080, 0.029), (0.016, 0.048, 0.014), material)
    return root.GetPrim()
