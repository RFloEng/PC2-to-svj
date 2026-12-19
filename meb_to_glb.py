#!/usr/bin/env python3
"""
pCARS2 MEB → GLB Converter  (with texture support)
=====================================================
Combines multiple decrypted .meb mesh parts from a pCARS2 vehicle into a
single GLB (binary glTF 2.0) file.

Each .meb file → one glTF Mesh, with one Primitive per material submesh.
When a texture directory is supplied, DDS diffuse textures are embedded as
PNG images (loaded via Pillow) and assigned to each Primitive via PBR materials.

Usage
-----
  # Geometry only (no textures):
  python meb_to_glb.py --dir extracted/Toyota_GT86 --car toyota_gt86 --out gt86.glb

  # With textures (extracted BFF directory):
  python meb_to_glb.py --dir extracted/Toyota_GT86 --car toyota_gt86 --out gt86.glb

  # The tool auto-discovers BMT/DDS files under --dir.

Requires: pygltflib, numpy
Optional: Pillow (for texture embedding — pip install Pillow)
"""

from __future__ import annotations

import argparse
import importlib.util
import io
import os
import re
import struct
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import pygltflib as gltf

# ── Pillow (optional — for texture support) ──────────────────────────────────
try:
    from PIL import Image as _PILImage
    HAS_PIL = True
except ImportError:
    HAS_PIL = False

# ── Load meb_reader sibling ───────────────────────────────────────────────────
_HERE = Path(__file__).parent
_MEB_PATH = _HERE / "meb_reader.py"
if not _MEB_PATH.exists():
    sys.exit("[ERROR] meb_reader.py not found next to this script")
_spec = importlib.util.spec_from_file_location("meb_reader", str(_MEB_PATH))
_meb_mod = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_meb_mod)
MebFile = _meb_mod.MebFile


# ─────────────────────────────────────────────────────────────────────────────
# LOD-A part selection
# ─────────────────────────────────────────────────────────────────────────────

_SKIP_PATTERNS = ["_shadow", "_blur", "_dmg", "glow", "flare", "_lodc", "_lodb", "_lodd"]

def _should_include(fname: str) -> bool:
    fn = fname.lower()
    if any(p in fn for p in _SKIP_PATTERNS):
        return False
    return "_loda" in fn


# ─────────────────────────────────────────────────────────────────────────────
# Part placement (VHF node transforms)
# ─────────────────────────────────────────────────────────────────────────────

# (translation xyz, rotation quaternion xyzw, uniform scale), pCARS2 raw space
Transform = Tuple[List[float], List[float], float]


def _quat_mul(a: List[float], b: List[float]) -> List[float]:
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz]


def _quat_rotate(q: List[float], v: List[float]) -> List[float]:
    r = _quat_mul(_quat_mul(q, [v[0], v[1], v[2], 0.0]), [-q[0], -q[1], -q[2], q[3]])
    return r[:3]


def parse_vhf_transforms(vhf_path: Path) -> Dict[str, Transform]:
    """
    Map each mesh resource (lowercase .meb stem) to its world transform.

    The .vhf is the car's scene hierarchy: every OBJECT node names its .meb
    RESOURCE and a MatrixNumber; each MATRIX has Offset / Orientation (xyzw
    quaternion) / Scale and an optional parent. Body panels sit on the
    identity matrix, but wheels, tyres, discs, calipers, the steering wheel
    etc. are modelled around their own pivot and placed only by this
    transform — without it they all end up stacked at the origin.
    """
    text = vhf_path.read_bytes().decode("utf-8", errors="replace")
    text = text[text.find("<"):]

    mats: Dict[int, Tuple[List[float], List[float], float, Optional[int]]] = {}
    for m in re.finditer(r"<MATRIX\b([^>]*)/?>", text):
        attrs = dict(re.findall(r'(\w+)="([^"]*)"', m.group(1)))
        try:
            mid = int(attrs["id"])
            off = [float(v) for v in attrs.get("Offset", "0 0 0").split()[:3]]
            rot = [float(v) for v in attrs.get("Orientation", "0 0 0 1").split()[:4]]
            scl = float(attrs.get("Scale", "1"))
        except (KeyError, ValueError):
            continue
        parent = int(attrs["parent"]) if attrs.get("parent", "").isdigit() else None
        mats[mid] = (off, rot, scl, parent)

    world_cache: Dict[int, Transform] = {}

    def world(mid: int, depth: int = 0) -> Transform:
        if mid in world_cache:
            return world_cache[mid]
        off, rot, scl, parent = mats.get(mid, ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0], 1.0, None))
        if parent is not None and parent != mid and parent in mats and depth < 32:
            p_off, p_rot, p_scl = world(parent, depth + 1)
            moved = _quat_rotate(p_rot, [c * p_scl for c in off])
            result: Transform = ([p_off[i] + moved[i] for i in range(3)],
                                 _quat_mul(p_rot, rot), p_scl * scl)
        else:
            result = (off, rot, scl)
        world_cache[mid] = result
        return result

    out: Dict[str, Transform] = {}
    # Each OBJECT node opens with its MatrixNumber; its RESOURCE follows inside
    for m in re.finditer(r'<NODE type="OBJECT"[^>]*MatrixNumber="(\d+)"[^>]*>\s*'
                         r'<RESOURCE Filename="([^"]+)"', text):
        stem = Path(m.group(2).replace("\\", "/")).stem.lower()
        out.setdefault(stem, world(int(m.group(1))))
    return out


_CORNER = {"lf": "fl", "rf": "fr", "lr": "rl", "rr": "rr"}   # game -> SVJ station
_CORNER_PART = re.compile(r"_(wheel|tire|tyre|disc|caliper)_(lf|rf|lr|rr)(?:_|$)")


def svj_node_for(part_name: str) -> str:
    """
    SVJ glTF node (spec §22.5) a game mesh part belongs to.

    Wheels and tyres group under the wheel node, discs and calipers get brake
    nodes, the steering wheel its steering node; everything else (panels,
    interior, lights, the combined suspension mesh...) is part of the body.
    """
    n = part_name.lower()
    m = _CORNER_PART.search(n)
    if m:
        kind, corner = m.group(1), _CORNER[m.group(2)]
        if kind in ("wheel", "tire", "tyre"):
            return f"SVJ::wheel::wheel_{corner}"
        return f"SVJ::brake::{kind}_{corner}"
    if "steeringwheel" in n or "steering_wheel" in n:
        return "SVJ::steering::wheel"
    return "SVJ::body::chassis"


def _find_vhf(meb_dir: str) -> Optional[Path]:
    d = Path(meb_dir)
    for cand in (d, d.parent, d.parent.parent):
        hits = sorted(cand.glob("*.vhf"))
        if hits:
            return hits[0]
    return None


# ─────────────────────────────────────────────────────────────────────────────
# Texture / material helpers
# ─────────────────────────────────────────────────────────────────────────────

# Default PBR colors for materials without available textures
# Keyed by lowercase substrings in the material/part name
_DEFAULT_COLORS: Dict[str, Tuple[float, float, float, float]] = {
    "paint":    (0.45, 0.45, 0.50, 1.0),   # neutral silver-gray (no livery)
    "plastic":  (0.20, 0.20, 0.20, 1.0),   # dark gray plastic
    "tyre":     (0.08, 0.08, 0.08, 1.0),   # near-black rubber
    "tire":     (0.08, 0.08, 0.08, 1.0),
    "tread":    (0.08, 0.08, 0.08, 1.0),
    "disc":     (0.30, 0.30, 0.32, 1.0),   # brake disc gray
    "caliper":  (1.00, 0.10, 0.10, 1.0),   # red calipers
    "glass":    (0.80, 0.90, 1.00, 0.35),  # semi-transparent glass
    "window":   (0.80, 0.90, 1.00, 0.35),
    "light":    (0.95, 0.95, 0.95, 1.0),   # light cluster off-white
    "glow":     (1.00, 1.00, 0.80, 1.0),   # warm glow
    "chrome":   (0.80, 0.80, 0.85, 1.0),
    "wheel":    (0.55, 0.55, 0.60, 1.0),   # alloy wheel
    "rim":      (0.55, 0.55, 0.60, 1.0),
    "interior": (0.18, 0.15, 0.13, 1.0),   # dark interior
    "badge":    (0.85, 0.85, 0.85, 1.0),
    "misc":     (0.50, 0.50, 0.52, 1.0),
}
_DEFAULT_COLOR_FALLBACK = (0.50, 0.50, 0.50, 1.0)

_MAX_TEXTURE_SIZE  = 512   # max pixel dimension for embedded textures
_MIN_TEXTURE_SIZE  = 32    # textures smaller than this are replaced with PBR baseColorFactor
_NEUTRAL_PAINT    = (0.80, 0.80, 0.82, 1.0)   # un-liveried body colour
_PAINT_METALLIC    = 0.7   # car paint metallic factor for solid-color materials
_PAINT_ROUGHNESS   = 0.2   # car paint roughness for solid-color materials


def _default_color_for(name: str) -> Tuple[float, float, float, float]:
    n = name.lower()
    for key, col in _DEFAULT_COLORS.items():
        if key in n:
            return col
    return _DEFAULT_COLOR_FALLBACK


# Texture slots read from .bmt materials and used in the GLB
_SLOTS = ("diffuseTexture", "normalTexture", "specularTexture")


def _parse_bmt_textures(bmt_path: Path) -> Dict[str, str]:
    """
    Read the texture slots of a pCARS2 .bmt binary material.

    In the material's string table each texture path is followed directly by
    its slot name, e.g. 'vehicles\\textures\\foo_nmp8888.dds', 'normalTexture'.
    Returns {slot: relative_dds_path} for the slots in _SLOTS.
    """
    strings = [s.decode("ascii", errors="replace")
               for s in re.findall(rb"[ -~]{4,}", bmt_path.read_bytes())]
    slots: Dict[str, str] = {}
    for i, st in enumerate(strings[:-1]):
        if st.lower().endswith(".dds") and strings[i + 1] in _SLOTS:
            slots.setdefault(strings[i + 1], st)
    if "diffuseTexture" not in slots:
        first = next((s for s in strings if s.lower().endswith(".dds")), None)
        if first:
            slots["diffuseTexture"] = first
    return slots


def _dds_index(search_dirs: List[Path]) -> Dict[str, str]:
    """{filename_lower: absolute_path} for every DDS under search_dirs."""
    idx: Dict[str, str] = {}
    for d in search_dirs:
        for p in d.rglob("*.dds"):
            idx[p.name.lower()] = str(p)
    return idx


def parse_default_livery(rcf_path) -> Optional[dict]:
    """
    Read a car's .rcf replacement file and return its default livery (the
    lowest LIVERY number, the first one the game offers):
      {"id": n, "name": str,
       "materials": {material_stem: replacement_material_stem},
       "textures":  {texture_filename: replacement_texture_filename}}
    All keys are lower-case. Returns None if the file has no livery conditions.
    """
    text = Path(rcf_path).read_text(encoding="latin-1", errors="replace")
    conds = {int(m.group(1)): m.group(2) for m in
             re.finditer(r'<CONDITION\s+LIVERY="(\d+)"\s*>(.*?)</CONDITION>', text, re.S)}
    if not conds:
        return None
    lid = min(conds)
    nm = re.search(r'<NAME\s+LIVERY="%d"\s+NAME="([^"]*)"' % lid, text)
    stem = lambda v: re.split(r"[\\/]", v)[-1].rsplit(".", 1)[0].lower()
    fname = lambda v: re.split(r"[\\/]", v)[-1].lower()
    mats = {stem(a): stem(b) for a, b in re.findall(
        r'<REPLACE\s+MATERIAL="([^"]*)"\s+NEWMATERIAL="([^"]*)"', conds[lid])}
    texs = {fname(a): fname(b) for a, b in re.findall(
        r'<REPLACE\s+TEXTURE="([^"]*)"\s+NEWTEXTURE="([^"]*)"', conds[lid])}
    return {"id": lid, "name": nm.group(1) if nm else f"livery {lid}",
            "materials": mats, "textures": texs}


def _build_texture_map(search_dirs: List[Path]) -> Dict[str, Dict[str, str]]:
    """
    Scan search_dirs for .bmt files and resolve their texture slots to files.
    Returns {bmt_stem_lower: {slot: absolute_dds_path}}; slots whose DDS isn't
    present (e.g. shared textures in CommonVehicleTextures.bff) are omitted.
    """
    all_dds: Dict[str, str] = {}   # filename_lower → absolute_path
    for d in search_dirs:
        for p in d.rglob("*.dds"):
            all_dds[p.name.lower()] = str(p)

    result: Dict[str, Dict[str, str]] = {}
    for d in search_dirs:
        for bmt in d.rglob("*.bmt"):
            resolved = {}
            for slot, rel in _parse_bmt_textures(bmt).items():
                hit = all_dds.get(Path(rel.replace("\\", "/")).name.lower())
                if hit:
                    resolved[slot] = hit
            result[bmt.stem.lower()] = resolved
    return result


def _open_dds(dds_path: str, mode: str):
    """Open a DDS with Pillow as `mode`, downscaled to <= _MAX_TEXTURE_SIZE."""
    img = _PILImage.open(dds_path).convert(mode)
    w, h = img.size
    if max(w, h) > _MAX_TEXTURE_SIZE:
        f = _MAX_TEXTURE_SIZE / max(w, h)
        img = img.resize((max(1, int(w * f)), max(1, int(h * f))), _PILImage.LANCZOS)
    return img


def _png(img) -> bytes:
    buf = io.BytesIO()
    img.save(buf, format="PNG", optimize=True)
    return buf.getvalue()


def _load_dds_png(dds_path: str) -> Optional[bytes]:
    """Load a DDS texture, resize to ≤ MAX_TEXTURE_SIZE, return PNG bytes."""
    if not HAS_PIL:
        return None
    try:
        return _png(_open_dds(dds_path, "RGBA"))
    except Exception:
        return None


def _load_normal_png(dds_path: str) -> Optional[bytes]:
    """
    Convert a pCARS2 '_nmp8888' normal map to a glTF normal texture.

    The game stores two channels (X in red, Y in green, blue empty) with
    DirectX's +Y-down convention — measured on the raised bolt heads in
    ford_gt40_badges_nmp8888: red rises left->right, green falls top->bottom.
    glTF wants +X right, +Y toward the image top and an explicit Z, so green
    is inverted and Z is rebuilt as sqrt(1 - x^2 - y^2).
    """
    if not HAS_PIL:
        return None
    try:
        a = np.asarray(_open_dds(dds_path, "RGB"), dtype=np.float32)
    except Exception:
        return None
    x = a[..., 0] / 127.5 - 1.0
    y = -(a[..., 1] / 127.5 - 1.0)
    z = np.sqrt(np.clip(1.0 - x * x - y * y, 0.0, 1.0))
    n = np.stack([x, y, z], axis=-1)
    out = np.clip((n * 0.5 + 0.5) * 255.0 + 0.5, 0, 255).astype(np.uint8)
    return _png(_PILImage.fromarray(out, "RGB"))


def _load_spec_pngs(dds_path: str) -> Optional[Tuple[bytes, bytes]]:
    """
    Split a pCARS2 specular map into glTF inputs: (specular colour, roughness).

    RGB is the specular colour; alpha is gloss (it selects between the
    material's min/max specular power — low on tyres, ~34/255, high on light
    lenses, up to 255). Roughness is approximated as 1 - gloss and written to
    the green channel of a metallicRoughness texture (blue = metallic = 0).
    """
    if not HAS_PIL:
        return None
    try:
        img = _open_dds(dds_path, "RGBA")
    except Exception:
        return None
    a = np.asarray(img)
    rough = np.zeros(a.shape[:2] + (3,), np.uint8)
    rough[..., 1] = 255 - a[..., 3]
    return _png(_PILImage.fromarray(np.ascontiguousarray(a[..., :3]), "RGB")), \
        _png(_PILImage.fromarray(rough, "RGB"))


# ─────────────────────────────────────────────────────────────────────────────
# Scene: the model read once from the game files (shared by the GLB and USD writers)
# ─────────────────────────────────────────────────────────────────────────────
#
# build_scene() reads the .meb meshes, the .bmt materials and the textures and returns a plain
# description of the car in glTF axes (right-handed, +X right, -Z forward, origin at the front
# axle). write_glb() and svj_usd.write_usd() each write that description straight to their own
# format: neither one is made by converting the other file.
#
#   scene = {"name": str,
#            "images":    [PNG bytes],
#            "materials": [{"name", "color": [r, g, b, a], "base_image", "metallic", "roughness",
#                           "rough_image", "normal_image", "spec_image", "blend"}],
#            "parts":     [{"name", "translation", "rotation", "scale", "pos", "nrm", "uv", "uv_livery",
#                           "prims": [{"material", "tris", "livery"}]}],
#            "groups":    {svj node name: [part index]}}

def build_scene(
    meb_paths: List[str],
    car_name: str,
    texture_search_dirs: Optional[List[str]] = None,
    node_transforms: Optional[Dict[str, Transform]] = None,
    livery: Optional[dict] = None,
) -> Optional[dict]:
    """
    Parse a list of .meb files into a scene (see above). Returns None if no valid geometry was parsed.

    If texture_search_dirs is provided and Pillow is available, DDS textures are decoded to PNG and
    used by the materials. node_transforms (from parse_vhf_transforms) places each part; parts with
    no entry keep the identity transform.
    """
    node_transforms = node_transforms or {}
    images: List[bytes] = []
    materials: List[dict] = []
    parts: List[dict] = []

    # ── Texture map ───────────────────────────────────────────────────────────
    tex_map: Dict[str, Dict[str, str]] = {}   # bmt_stem → {slot: dds_path}
    dds_idx: Dict[str, str] = {}
    if texture_search_dirs and HAS_PIL:
        dirs = [Path(d) for d in texture_search_dirs if os.path.isdir(d)]
        if dirs:
            tex_map = _build_texture_map(dirs)
            dds_idx = _dds_index(dirs)

    # ── Images (each source image is stored once) ─────────────────────────────
    tex_cache: Dict[Tuple[str, str], Optional[int]] = {}

    def _add_image(png_bytes: bytes) -> int:
        images.append(png_bytes)
        return len(images) - 1

    def _cached(path: str, kind: str, loader) -> Optional[int]:
        key = (path.lower(), kind)
        if key not in tex_cache:
            data = loader(path)
            tex_cache[key] = _add_image(data) if data else None
        return tex_cache[key]

    def _spec_textures(path: str) -> Tuple[Optional[int], Optional[int]]:
        key = (path.lower(), "spec")
        if key not in tex_cache:
            pair = _load_spec_pngs(path)
            tex_cache[key] = (_add_image(pair[0]), _add_image(pair[1])) if pair else None
        return tex_cache[key] or (None, None)

    # ── Cache: material name → material index ────────────────────────────────
    mat_cache: Dict[str, int] = {}
    livery_mats = (livery or {}).get("materials", {})
    livery_texs = (livery or {}).get("textures", {})
    livery_mat_idx: set = set()   # materials whose diffuse is a livery atlas

    def _get_or_create_material(mat_name: str) -> int:
        """Return (or create) a material index for a .mtx material name."""
        key = mat_name.lower()
        if key in mat_cache:
            return mat_cache[key]

        # Derive BMT stem from .mtx path: "vehicles\GT86\Toy_GT86_PAINT.mtx" → "toy_gt86_paint"
        mtx_stem = Path(mat_name).stem.lower()
        # Default livery: swap the material and/or textures the .rcf replaces.
        slots = dict(tex_map.get(livery_mats.get(mtx_stem, mtx_stem), {}))
        for slot, path in list(slots.items()):
            new_name = livery_texs.get(Path(path).name.lower())
            if new_name and new_name in dds_idx:
                slots[slot] = dds_idx[new_name]

        # Diffuse → base colour (tiny swatches become a flat colour instead)
        tex_idx: Optional[int] = None
        embedded_color = None   # sampled RGBA if texture is too small to use
        dds_path = slots.get("diffuseTexture")
        is_livery_tex = bool(dds_path) and "liveries" in dds_path.lower().replace("\\", "/")
        if dds_path:
            png_bytes = _load_dds_png(dds_path)
            if png_bytes:
                _probe = _PILImage.open(io.BytesIO(png_bytes))
                if Path(dds_path).stem.lower() == "common_paint":
                    # Shared placeholder swatch (red): the game tints it with the
                    # chosen livery colour at runtime, which is not in the car
                    # data. Use a neutral light grey instead of misleading red.
                    embedded_color = _NEUTRAL_PAINT
                elif max(_probe.size) < _MIN_TEXTURE_SIZE:
                    # Too small (pCARS2 solid-color paint swatch etc.) — sample the
                    # dominant colour and use it as a flat colour instead.
                    px = np.asarray(_probe.convert("RGBA"), dtype=np.float32)
                    embedded_color = tuple(float(c) for c in px.reshape(-1, 4).mean(0) / 255.0)
                else:
                    tex_idx = _cached(dds_path, "diffuse", lambda p: png_bytes)

        # Normal map and specular map (roughness + specular colour)
        normal_idx = (_cached(slots["normalTexture"], "normal", _load_normal_png)
                      if "normalTexture" in slots else None)
        spec_color_idx = rough_idx = None
        if "specularTexture" in slots:
            spec_color_idx, rough_idx = _spec_textures(slots["specularTexture"])

        is_glass = any(k in mtx_stem for k in ("glass", "window", "screen", "visor"))
        if tex_idx is not None:
            mat = {"name": mtx_stem, "color": [1.0, 1.0, 1.0, 0.3 if is_glass else 1.0], "base_image": tex_idx,
                   "metallic": 0.0, "roughness": 0.05 if is_glass else 0.7, "blend": is_glass}
            finish = True
        else:
            # Solid-colour fallback: sampled colour from a tiny texture, or defaults
            if embedded_color is not None:
                r, g, b, a = embedded_color
            else:
                r, g, b, a = _default_color_for(mtx_stem)
            is_paint = ("paint" in mtx_stem or "body" in mtx_stem or "livery" in mtx_stem)
            if is_glass:
                metallic, roughness, a = 0.0, 0.05, 0.3
            elif is_paint or embedded_color is not None:
                metallic, roughness = _PAINT_METALLIC, _PAINT_ROUGHNESS
            else:
                metallic, roughness = 0.05, 0.6
            mat = {"name": mtx_stem, "color": [r, g, b, a], "base_image": None,
                   "metallic": metallic, "roughness": roughness, "blend": is_glass}
            finish = not is_glass
        if finish:
            mat["normal_image"] = normal_idx
            if rough_idx is not None:
                mat["rough_image"] = rough_idx
                mat["roughness"] = 1.0
            if spec_color_idx is not None:
                # Specular colour as a reflectance mask over the default dielectric F0 (0.04): black = no
                # reflection, white = default. The game's values are artistic intensities, not physical F0.
                mat["spec_image"] = spec_color_idx

        materials.append(mat)
        idx = len(materials) - 1
        if is_livery_tex and tex_idx is not None:
            livery_mat_idx.add(idx)
        mat_cache[key] = idx
        return idx

    # Front axle (raw z, negative = forward): the origin is moved there so it matches
    # SVJ's origin (front-axle midpoint on the ground).
    front_z = [xf[0][2] for name, xf in node_transforms.items()
               if re.search(r"_wheel_(lf|rf)(?:_|$)", name)]
    z_front = sum(front_z) / len(front_z) if front_z else 0.0

    for meb_path in meb_paths:
        part_name = Path(meb_path).stem
        try:
            m = MebFile(meb_path)
        except Exception as exc:
            print(f"    [WARN] {part_name}: parse error - {exc}")
            continue

        pos  = m.positions()
        nrm  = m.normals()
        uvs  = m.uvs()

        if not pos or not m.index_buffers:
            print(f"    [SKIP] {part_name}: no geometry")
            continue

        # pCARS2 mesh space is Y-up, X to the LEFT, Z to the rear: a left-handed
        # frame (checked on the driver's side: left-hand-drive cars have the
        # steering wheel at +X, the British right-hand-drive ones at -X).
        # glTF as SVJ uses it (spec 22.4) is right-handed, +X right, -Z forward,
        # so the conversion is a mirror: negate X. That mirror also reverses
        # triangle winding, so indices are reversed below and normals get the
        # same X flip. Z keeps its sign (rear is +Z in both frames). The origin shift
        # to the front axle is applied on the part nodes, not the vertices.
        pos_np = np.array(pos, dtype=np.float32)
        # A few vertices in some meshes (wheels, tyres, steering wheels of e.g. the
        # Ferrari 250 TR) decode with a NaN coordinate, which glTF JSON cannot
        # hold. Park them at the mesh centre and drop the triangles that use them.
        bad_vert = ~np.isfinite(pos_np).all(axis=1)
        if bad_vert.any():
            pos_np[bad_vert] = pos_np[~bad_vert].mean(axis=0)
            print(f"    [WARN] {part_name}: {int(bad_vert.sum())} non-finite vertices; "
                  f"their triangles are dropped")
        pos_gl = np.column_stack([-pos_np[:, 0], pos_np[:, 1], pos_np[:, 2]]).astype(np.float32)

        nrm_gl = None
        if nrm:
            nrm_np = np.nan_to_num(np.array(nrm, dtype=np.float32))
            nrm_gl = np.column_stack([-nrm_np[:, 0], nrm_np[:, 1], nrm_np[:, 2]]).astype(np.float32)

        # pCARS2 UVs are already top-down (V=0 at the top of the DDS), the same as glTF
        # (checked by overlaying the interior UVs on its atlas). The USD writer flips V.
        uv_np = np.array(uvs, dtype=np.float32) if uvs else None

        # Livery atlases are laid out on the second UV set (TEXCOORD[2]); the first set
        # tiles the detail/weave texture and would repeat the livery in tiny copies.
        # Only meshes that have that set switch over.
        uv_liv = None
        uvs_liv = m.uvs(2) if livery_mat_idx or livery else []
        if uvs_liv and len(uvs_liv) == len(pos):
            uv_liv = np.array(uvs_liv, dtype=np.float32)

        # ── One primitive per material submesh ────────────────────────────────
        prims: List[dict] = []
        total_tris = 0
        for mat_name, face_list in m.index_buffers:
            if len(face_list) < 3:
                continue
            n = (len(face_list) // 3) * 3                 # triangle-aligned length
            tris = np.array(face_list[:n], dtype=np.uint16).reshape(-1, 3)
            if bad_vert.any():
                tris = tris[~bad_vert[tris].any(axis=1)]
                n = tris.size
                if n < 3:
                    continue
            mat_idx = _get_or_create_material(mat_name)
            prims.append({"material": mat_idx, "tris": np.ascontiguousarray(tris[:, ::-1]),
                          "livery": uv_liv is not None and mat_idx in livery_mat_idx})
            total_tris += n // 3

        if not prims:
            print(f"    [SKIP] {part_name}: no valid primitives")
            continue

        part = {"name": part_name, "translation": None, "rotation": None, "scale": None,
                "pos": pos_gl, "nrm": nrm_gl, "uv": uv_np, "uv_livery": uv_liv, "prims": prims}
        xf = node_transforms.get(part_name.lower())
        if xf:
            (tx, ty, tz), (qx, qy, qz, qw), s = xf
            # Conjugating a placement by the X mirror: translation x flips, and
            # a rotation about axis (ax,ay,az) becomes one about (ax,-ay,-az).
            t = [-tx, ty, tz - z_front]
            if any(abs(v) > 1e-9 for v in t):
                part["translation"] = t
            if any(abs(v) > 1e-9 for v in (qx, qy, qz)):
                part["rotation"] = [qx, -qy, -qz, qw]
            if abs(s - 1.0) > 1e-9:
                part["scale"] = s
        elif abs(z_front) > 1e-9:
            part["translation"] = [0.0, 0.0, -z_front]
        parts.append(part)
        tex_info = f"  ({len([p for p in prims if materials[p['material']].get('base_image') is not None])} textured)" if tex_map else ""
        print(f"    {part_name}: {len(pos)} verts, {total_tris} tris{tex_info}")

    if not parts:
        return None

    # Group the parts under SVJ-named nodes (spec §22.5): SVJ visual bindings refer to nodes by
    # name (SVJ::body::chassis, SVJ::wheel::wheel_fl, ...). Groups carry no transform; each part
    # keeps its own placement from the .vhf.
    groups: Dict[str, List[int]] = {}
    for i, p in enumerate(parts):
        groups.setdefault(svj_node_for(p["name"]), []).append(i)
    return {"name": car_name, "images": images, "materials": materials, "parts": parts, "groups": groups}


# ─────────────────────────────────────────────────────────────────────────────
# GLB writer (straight from the scene)
# ─────────────────────────────────────────────────────────────────────────────

def write_glb(scene: dict, out_path: str) -> List[str]:
    """Write the scene as a binary glTF 2.0 file; returns the SVJ node names it contains."""
    bin_data = bytearray()
    accessors:    List[gltf.Accessor]   = []
    buffer_views: List[gltf.BufferView] = []
    meshes:       List[gltf.Mesh]       = []
    nodes:        List[gltf.Node]       = []
    materials:    List[gltf.Material]   = []
    images:       List[gltf.Image]      = []
    textures_:    List[gltf.Texture]    = []

    def _add_bv(data: bytes, target: Optional[int] = None) -> int:
        offset = len(bin_data)
        bin_data.extend(data)
        while len(bin_data) % 4:
            bin_data.append(0)
        buffer_views.append(gltf.BufferView(buffer=0, byteOffset=offset, byteLength=len(data), target=target))
        return len(buffer_views) - 1

    def _add_acc(bv_idx: int, comp_type: int, count: int, acc_type: str, mn=None, mx=None) -> int:
        acc = gltf.Accessor(bufferView=bv_idx, byteOffset=0, componentType=comp_type, count=count, type=acc_type)
        if mn is not None:
            acc.min = [float(x) for x in mn]
        if mx is not None:
            acc.max = [float(x) for x in mx]
        accessors.append(acc)
        return len(accessors) - 1

    tex_of: Dict[int, int] = {}          # scene image → glTF texture, embedded when first used

    def _texture(image: int) -> int:
        if image not in tex_of:
            bv = _add_bv(scene["images"][image])
            images.append(gltf.Image(mimeType="image/png", bufferView=bv))
            textures_.append(gltf.Texture(source=len(images) - 1))
            tex_of[image] = len(textures_) - 1
        return tex_of[image]

    used_specular = False
    mat_of: Dict[int, int] = {}

    def _material(i: int) -> int:
        nonlocal used_specular
        if i in mat_of:
            return mat_of[i]
        s = scene["materials"][i]
        pbr = gltf.PbrMetallicRoughness(baseColorFactor=list(s["color"]), metallicFactor=s["metallic"],
                                        roughnessFactor=s["roughness"])
        if s.get("base_image") is not None:
            pbr.baseColorTexture = gltf.TextureInfo(index=_texture(s["base_image"]))
        mat = gltf.Material(name=s["name"], pbrMetallicRoughness=pbr, doubleSided=True,
                            alphaMode="BLEND" if s["blend"] else "OPAQUE")
        if s.get("normal_image") is not None:
            mat.normalTexture = gltf.NormalMaterialTexture(index=_texture(s["normal_image"]))
        if s.get("rough_image") is not None:
            pbr.metallicRoughnessTexture = gltf.TextureInfo(index=_texture(s["rough_image"]))
        if s.get("spec_image") is not None:
            mat.extensions = {"KHR_materials_specular": {"specularColorTexture": {"index": _texture(s["spec_image"])}}}
            used_specular = True
        materials.append(mat)
        mat_of[i] = len(materials) - 1
        return mat_of[i]

    for part in scene["parts"]:
        pos = part["pos"]
        acc_pos = _add_acc(_add_bv(pos.tobytes(), gltf.ARRAY_BUFFER), gltf.FLOAT, len(pos), "VEC3",
                           pos.min(axis=0).tolist(), pos.max(axis=0).tolist())
        acc_nrm = (_add_acc(_add_bv(part["nrm"].tobytes(), gltf.ARRAY_BUFFER), gltf.FLOAT, len(part["nrm"]), "VEC3")
                   if part["nrm"] is not None else None)
        acc_uv = (_add_acc(_add_bv(part["uv"].tobytes(), gltf.ARRAY_BUFFER), gltf.FLOAT, len(part["uv"]), "VEC2")
                  if part["uv"] is not None else None)
        acc_liv = (_add_acc(_add_bv(part["uv_livery"].tobytes(), gltf.ARRAY_BUFFER), gltf.FLOAT, len(part["uv_livery"]), "VEC2")
                   if part["uv_livery"] is not None and any(p["livery"] for p in part["prims"]) else None)
        primitives: List[gltf.Primitive] = []
        for p in part["prims"]:
            idx = p["tris"].ravel()
            acc_idx = _add_acc(_add_bv(idx.tobytes(), gltf.ELEMENT_ARRAY_BUFFER), gltf.UNSIGNED_SHORT, idx.size, "SCALAR")
            attrs = gltf.Attributes(POSITION=acc_pos)
            if acc_nrm is not None:
                attrs.NORMAL = acc_nrm
            if acc_liv is not None and p["livery"]:
                attrs.TEXCOORD_0 = acc_liv
            elif acc_uv is not None:
                attrs.TEXCOORD_0 = acc_uv
            primitives.append(gltf.Primitive(attributes=attrs, indices=acc_idx, mode=gltf.TRIANGLES,
                                             material=_material(p["material"])))
        meshes.append(gltf.Mesh(name=part["name"], primitives=primitives))
        node = gltf.Node(name=part["name"], mesh=len(meshes) - 1)
        if part["translation"]:
            node.translation = part["translation"]
        if part["rotation"]:
            node.rotation = part["rotation"]
        if part["scale"]:
            node.scale = [part["scale"]] * 3
        nodes.append(node)

    group_idx: List[int] = []
    for name in sorted(scene["groups"]):
        nodes.append(gltf.Node(name=name, children=list(scene["groups"][name])))
        group_idx.append(len(nodes) - 1)
    nodes.append(gltf.Node(name=scene["name"], children=group_idx))

    g = gltf.GLTF2(
        scene=0,
        scenes=[gltf.Scene(name=scene["name"], nodes=[len(nodes) - 1])],
        nodes=nodes, meshes=meshes, accessors=accessors, bufferViews=buffer_views,
        buffers=[gltf.Buffer(byteLength=len(bin_data))],
        materials=materials or None, images=images or None, textures=textures_ or None,
        asset=gltf.Asset(version="2.0", generator="pCARS2->GLB Converter v4 (meb_to_glb.py)",
                         extras={"source_game": "Project CARS 2", "car": scene["name"]}),
    )
    if used_specular:
        # Optional (not "required"): viewers without it just ignore the specular colour.
        g.extensionsUsed = ["KHR_materials_specular"]
    g.set_binary_blob(bytes(bin_data))
    g.extras = {"svj_nodes": sorted(scene["groups"])}
    g.save_binary(out_path)
    return g.extras["svj_nodes"]


def convert_car_to_glb(
    car_name: str,
    meb_dir: str,
    out_path: str,
    texture_dirs: Optional[List[str]] = None,
    livery: Optional[dict] = None,
    usd_path: Optional[str] = None,
) -> List[str]:
    """
    Find all suitable .meb files under meb_dir for car_name and write the model.

    The GLB is written from the scene read out of the game files; when usd_path is given, the OpenUSD
    file is written from the same scene (svj_usd.write_usd), not converted from the GLB.
    If texture_dirs is None, auto-discover DDS files under meb_dir.

    Returns the SVJ node names created in the model (e.g. 'SVJ::body::chassis',
    'SVJ::wheel::wheel_fl'), so callers bind only nodes that exist. An empty
    list means the conversion failed.
    """
    meb_files = sorted(
        str(p) for p in Path(meb_dir).rglob("*.meb")
        if _should_include(p.name)
    )
    if not meb_files:
        print(f"  [WARN] No LOD-A .meb files found under {meb_dir}")
        return []

    # Auto-discover texture search dirs (the extraction root)
    if texture_dirs is None:
        # The BFF usually extracts to a subfolder; search the parent for textures
        tex_dirs = [meb_dir, str(Path(meb_dir).parent),
                    str(Path(meb_dir).parent.parent)]
        texture_dirs = [d for d in tex_dirs if os.path.isdir(d)]

    print(f"  {car_name}: {len(meb_files)} mesh parts")
    if HAS_PIL and texture_dirs:
        tex_map = _build_texture_map([Path(d) for d in texture_dirs
                                      if os.path.isdir(d)])
        count = lambda slot: sum(1 for v in tex_map.values() if slot in v)
        print(f"  Textures: {count('diffuseTexture')} diffuse, {count('normalTexture')} normal, "
              f"{count('specularTexture')} specular ({len(tex_map)} materials)")
    else:
        texture_dirs = None   # disable if no PIL

    vhf = _find_vhf(meb_dir)
    transforms = parse_vhf_transforms(vhf) if vhf else {}
    if not transforms:
        print(f"  [WARN] {car_name}: no .vhf hierarchy found - parts not positioned")

    scene = build_scene(meb_files, car_name, texture_dirs, transforms, livery)
    if scene is None:
        print(f"  [FAIL] {car_name}: no valid geometry")
        return []

    nodes = write_glb(scene, out_path)
    size_kb = Path(out_path).stat().st_size / 1024
    print(f"  OK {car_name} -> {Path(out_path).name}  ({size_kb:.0f} KB)")
    if usd_path:
        usd = _load_usd_writer()
        if usd is not None:
            usd.write_usd(scene, usd_path)
            print(f"  OK {car_name} -> {Path(usd_path).name}  ({Path(usd_path).stat().st_size / 1024:.0f} KB)")
        else:
            print("  [NOTE] usd-core is not installed (pip install usd-core): no OpenUSD file written")
    return nodes


def _load_usd_writer():
    """The sibling svj_usd module when usd-core is installed, else None."""
    path = _HERE / "svj_usd.py"
    try:
        import pxr  # noqa: F401
    except ImportError:
        return None
    spec = importlib.util.spec_from_file_location("svj_usd", str(path))
    mod = importlib.util.module_from_spec(spec)
    sys.modules["svj_usd"] = mod
    spec.loader.exec_module(mod)
    return mod


# ─────────────────────────────────────────────────────────────────────────────
# CLI
# ─────────────────────────────────────────────────────────────────────────────

def main():
    sys.stdout.reconfigure(encoding="utf-8")

    ap = argparse.ArgumentParser(
        description="Convert pCARS2 .meb mesh files to GLB (with optional textures)")
    ap.add_argument("mebs", nargs="*", help="Direct .meb file(s) to convert")
    ap.add_argument("--dir", default=None,
                    help="Directory containing .meb files for one car")
    ap.add_argument("--car", default=None,
                    help="Car name (GLB root node name)")
    ap.add_argument("--out", default=None, help="Output .glb path")
    ap.add_argument("--usd", default=None, help="also write this OpenUSD file (.usdz / .usdc / .usda), straight from the same scene")
    ap.add_argument("--no-textures", action="store_true",
                    help="Skip texture embedding (geometry only)")
    args = ap.parse_args()

    tex_dirs = None if args.no_textures else None   # auto-detected in convert_car_to_glb

    if args.dir:
        car  = args.car or Path(args.dir).name
        out  = args.out or f"{car}.glb"
        convert_car_to_glb(car, args.dir, out, tex_dirs, None, args.usd)
        return

    if args.mebs:
        car = args.car or Path(args.mebs[0]).stem
        out = args.out or f"{car}.glb"
        scene = build_scene(args.mebs, car, None)
        if scene:
            write_glb(scene, out)
            sz = Path(out).stat().st_size / 1024
            print(f"Saved {out}  ({sz:.0f} KB)")
        return

    ap.print_help()


if __name__ == "__main__":
    main()
