#!/usr/bin/env python3
"""
svj_usd.py - the OpenUSD model of a car, written straight from the game's mesh data (SVJ spec 22.10)
===================================================================================================

meb_to_glb.build_scene() reads the car's meshes, materials and textures once. The GLB and the USD
are then each written from that scene: the USD is not converted from the GLB (and the GLB is not
converted from the USD). Both carry the same shapes, placements, SVJ binding names and materials.

What goes in the USD (spec 22.10, 22.11):

  * metersPerUnit = 1 and upAxis = Y (the axes of the GLB; the SVJ file declares them in
    `_metadata.coordinate_system`),
  * one Xform per SVJ node (`SVJ__category__id`, with the attribute `svj:node = "SVJ::category::id"`),
    the car's parts below it with their placement, each part a UsdGeomMesh per material,
  * UsdPreviewSurface materials: base colour, metallic and roughness, with the textures baked in as
    UsdUVTexture shaders (base colour, normal, roughness/metallic packed as in glTF). The images are
    packed inside the .usdz, or written to `<name>_textures/` beside a loose .usd/.usda/.usdc,
  * the first UV set as the primvar `st`, V flipped (USD's V runs up).

Only shapes and appearance are in the file; every physical datum stays in the SVJ JSON.

Needs the usd-core library (pip install usd-core). Without it no USD is written and the GLB stays
the model asset.

    python svj_usd.py <car folder from meb_to_glb --dir> ...   (library use: write_usd(scene, "car.usdz"))
"""

from __future__ import annotations

import os
import re
import shutil
import tempfile
from pathlib import Path
from typing import Dict, Optional

import numpy as np


def available() -> bool:
    """True when the usd-core library is installed."""
    try:
        import pxr  # noqa: F401
    except ImportError:
        return False
    return True


def _name(raw: str, fallback: str, taken: set) -> str:
    """A legal, unique prim name: letters, digits and underscore, not starting with a digit."""
    m = re.match(r"^SVJ::([a-z]+)::(.+)$", raw or "")
    base = f"SVJ__{m.group(1)}__{m.group(2)}" if m else re.sub(r"[^A-Za-z0-9_]", "_", raw or "") or fallback
    if not re.match(r"^[A-Za-z_]", base):
        base = "_" + base
    cand, k = base, 2
    while cand in taken:
        cand, k = f"{base}_{k}", k + 1
    taken.add(cand)
    return cand


def write_usd(scene: dict, dst: str, root_name: str = "Car") -> dict:
    """Write `scene` (meb_to_glb.build_scene) as the OpenUSD file `dst` (.usdz, .usdc, .usda or .usd).

    Returns {"meshes", "triangles", "named", "textures"}.
    """
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdUtils, Vt

    dst = str(dst)
    ext = Path(dst).suffix.lower()
    work = Path(tempfile.mkdtemp(prefix="svj_usd_"))
    try:
        stem = Path(dst).stem
        # A .usdz is packed from a stage written in a scratch folder; a loose file keeps its textures beside it.
        stage_path = str(work / f"{stem}.usdc") if ext == ".usdz" else dst
        tex_dir = Path(stage_path).with_suffix("")
        tex_dir = tex_dir.with_name(tex_dir.name + "_textures")
        stage = Usd.Stage.CreateNew(stage_path)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, "Y")
        stage.GetRootLayer().customLayerData = {"svj": {"source": "meb", "tool": "svj_usd.py"}}
        root = UsdGeom.Xform.Define(stage, "/" + root_name)
        stage.SetDefaultPrim(root.GetPrim())

        stats = {"meshes": 0, "triangles": 0, "named": 0, "textures": 0}
        image_files: Dict[int, str] = {}

        def image_file(i: int) -> str:
            if i not in image_files:
                tex_dir.mkdir(parents=True, exist_ok=True)
                (tex_dir / f"image_{i}.png").write_bytes(scene["images"][i])
                image_files[i] = f"./{tex_dir.name}/image_{i}.png"
            return image_files[i]

        F1, F3 = Sdf.ValueTypeNames.Float, Sdf.ValueTypeNames.Float3
        materials: Dict[int, UsdShade.Material] = {}

        def material(i: int) -> UsdShade.Material:
            if i in materials:
                return materials[i]
            s = scene["materials"][i]
            col = s["color"]
            mat = UsdShade.Material.Define(stage, f"/{root_name}/Materials/mat_{i}_{re.sub(r'[^A-Za-z0-9_]', '_', s['name'])}")
            sh = UsdShade.Shader.Define(stage, f"{mat.GetPath()}/Surface")
            sh.CreateIdAttr("UsdPreviewSurface")
            sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*col[:3]))
            sh.CreateInput("opacity", F1).Set(float(col[3]))
            sh.CreateInput("metallic", F1).Set(float(s["metallic"]))
            sh.CreateInput("roughness", F1).Set(float(s["roughness"]))
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            reader = UsdShade.Shader.Define(stage, f"{mat.GetPath()}/st_reader")
            reader.CreateIdAttr("UsdPrimvarReader_float2")
            reader.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
            reader.CreateOutput("result", Sdf.ValueTypeNames.Float2)

            def texture(slot, image, outputs, scale, bias=None, srgb=False):
                t = UsdShade.Shader.Define(stage, f"{mat.GetPath()}/tex_{slot}")
                t.CreateIdAttr("UsdUVTexture")
                t.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(image_file(image)))
                t.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), "result")
                t.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB" if srgb else "raw")
                t.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
                t.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
                t.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*scale))
                if bias:
                    t.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*bias))
                for o, typ in outputs.items():
                    t.CreateOutput(o, typ)
                stats["textures"] += 1
                return t

            def wire(name, tex, out, typ):
                (sh.GetInput(name) or sh.CreateInput(name, typ)).ConnectToSource(tex.ConnectableAPI(), out)

            if s.get("base_image") is not None:
                t = texture("baseColor", s["base_image"], {"rgb": F3, "a": F1}, (*col[:3], col[3] if s["blend"] else 1.0), srgb=True)
                wire("diffuseColor", t, "rgb", Sdf.ValueTypeNames.Color3f)
                if s["blend"]:
                    wire("opacity", t, "a", F1)
            if s.get("rough_image") is not None:                  # glTF packing: roughness in G, metallic in B
                t = texture("metallicRoughness", s["rough_image"], {"g": F1, "b": F1}, (1.0, float(s["roughness"]), float(s["metallic"]), 1.0))
                wire("roughness", t, "g", F1)
                wire("metallic", t, "b", F1)
            if s.get("normal_image") is not None:
                t = texture("normal", s["normal_image"], {"rgb": F3}, (2.0, 2.0, 2.0, 1.0), bias=(-1.0, -1.0, -1.0, 0.0))
                wire("normal", t, "rgb", Sdf.ValueTypeNames.Normal3f)
            materials[i] = mat
            return mat

        taken_root = {"Materials"}
        group_prims: Dict[str, str] = {}
        for gname in sorted(scene["groups"]):
            path = f"/{root_name}/{_name(gname, 'group', taken_root)}"
            g = UsdGeom.Xform.Define(stage, path)
            g.GetPrim().CreateAttribute("svj:node", Sdf.ValueTypeNames.String, custom=True).Set(gname)
            stats["named"] += 1
            group_prims[gname] = path
            taken = set()
            for pi in scene["groups"][gname]:
                part = scene["parts"][pi]
                ppath = f"{path}/{_name(part['name'], f'part_{pi}', taken)}"
                x = UsdGeom.Xform.Define(stage, ppath)
                if part["translation"] or part["rotation"] or part["scale"]:
                    q = part["rotation"] or [0.0, 0.0, 0.0, 1.0]
                    sc = part["scale"] or 1.0
                    rot = Gf.Rotation(Gf.Quatd(q[3], Gf.Vec3d(q[0], q[1], q[2])).GetNormalized())
                    x.AddTransformOp().Set(Gf.Transform(Gf.Vec3d(*(part["translation"] or [0.0, 0.0, 0.0])), rot,
                                                        Gf.Vec3d(sc, sc, sc)).GetMatrix())
                for j, p in enumerate(part["prims"]):
                    tris = p["tris"].astype(np.int64)
                    used, inv = np.unique(tris, return_inverse=True)       # only the vertices this material uses
                    inv = inv.reshape(-1).astype(np.int32)
                    pts = part["pos"][used]
                    mesh = UsdGeom.Mesh.Define(stage, f"{ppath}/mesh_{j}")
                    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(pts, dtype=np.float32)))
                    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tris), 3, dtype=np.int32)))
                    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(inv))
                    mesh.CreateSubdivisionSchemeAttr("none")
                    mesh.CreateDoubleSidedAttr(True)                       # the glTF materials are double sided
                    lo, hi = pts.min(axis=0), pts.max(axis=0)
                    mesh.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*map(float, lo)), Gf.Vec3f(*map(float, hi))]))
                    if part["nrm"] is not None:
                        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(part["nrm"][used], dtype=np.float32)))
                        mesh.SetNormalsInterpolation("vertex")
                    uv = part["uv_livery"] if p["livery"] else part["uv"]
                    if uv is not None:
                        st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
                        flipped = np.ascontiguousarray(uv[used] * np.array([1.0, -1.0], np.float32) + np.array([0.0, 1.0], np.float32),
                                                       dtype=np.float32)       # glTF's V runs down, USD's up
                        st.Set(Vt.Vec2fArray.FromNumpy(flipped))
                    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material(p["material"]))
                    mesh.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*scene["materials"][p["material"]]["color"][:3])]))
                    stats["meshes"] += 1
                    stats["triangles"] += len(tris)
        stage.GetRootLayer().Save()
        del stage
        if ext == ".usdz":
            tmp = Path(dst).with_suffix(".tmp.usdz")
            UsdUtils.CreateNewUsdzPackage(stage_path, str(tmp))
            os.replace(tmp, dst)
        return stats
    finally:
        shutil.rmtree(work, ignore_errors=True)
