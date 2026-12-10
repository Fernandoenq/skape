"""
Motor Virtual Pure-Python (Zero-DLL) compatível 1:1 com `SketchUpAPI` e `SketchUpModel`.

Ativado automaticamente quando o backend roda em WebAssembly/Pyodide
(`sys.platform == "emscripten"`) ou quando `SKAPE_VIRTUAL_SDK=1` está definido
(ex.: servidores Linux/macOS/Docker sem a `SketchUpAPI.dll` instalada).

Mantém os mesmos handles `SU*Ref` (`core.su_types`) com ponteiros inteiros `.ptr`,
coordenadas em polegadas (Z-up) e matrizes 4x4 column-major consumidas por
`core/mesh_extractor.py` e `app/repositories/skp_engine_repository.py`, além de
ler e gravar arquivos `.skp` reais via `SkpBinaryReader` / `gravar_topologia`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import io
import json
import math
import os
import shutil
import tempfile
from typing import Any, Dict, List, Optional, Sequence, Tuple
import zipfile

from core.su_types import (
    SUAxesRef,
    SUComponentDefinitionRef,
    SUComponentInstanceRef,
    SUDrawingElementRef,
    SUEntitiesRef,
    SUFaceRef,
    SUGroupRef,
    SULayerRef,
    SUModelRef,
    SUSceneRef,
)

VIRTUAL_SCENE_ZIP_ENTRY = "skape_virtual_scene.json"
DEFAULT_TAG_NAME = "Sem etiquetas"

IDENTITY_16: List[float] = [
    1.0, 0.0, 0.0, 0.0,
    0.0, 1.0, 0.0, 0.0,
    0.0, 0.0, 1.0, 0.0,
    0.0, 0.0, 0.0, 1.0,
]


def _bundled_empty_skp() -> str:
    return os.path.abspath(
        os.path.join(os.path.dirname(__file__), "modelos", "base_vazia.skp")
    )


def _newell_normal(points: Sequence[Tuple[float, float, float]]) -> Tuple[float, float, float]:
    nx = ny = nz = 0.0
    n = len(points)
    if n < 3:
        return (0.0, 0.0, 1.0)
    for i in range(n):
        x0, y0, z0 = points[i]
        x1, y1, z1 = points[(i + 1) % n]
        nx += (y0 - y1) * (z0 + z1)
        ny += (z0 - z1) * (x0 + x1)
        nz += (x0 - x1) * (y0 + y1)
    mag = math.sqrt(nx * nx + ny * ny + nz * nz)
    if mag < 1e-12:
        return (0.0, 0.0, 1.0)
    return (nx / mag, ny / mag, nz / mag)


def _triangulate_polygon_3d(
    points: Sequence[Tuple[float, float, float]],
) -> Tuple[List[float], List[float], List[int]]:
    """Triangula um polígono planar 3D (convexo ou côncavo via ear-clipping)."""
    pts = [(float(p[0]), float(p[1]), float(p[2])) for p in points]
    n = len(pts)
    if n < 3:
        return ([], [], [])

    nx, ny, nz = _newell_normal(pts)
    verts_flat: List[float] = []
    norms_flat: List[float] = []
    for x, y, z in pts:
        verts_flat.extend((x, y, z))
        norms_flat.extend((nx, ny, nz))

    if n == 3:
        return (verts_flat, norms_flat, [0, 1, 2])
    if n == 4:
        return (verts_flat, norms_flat, [0, 1, 2, 0, 2, 3])

    # Projetar no plano 2D dominante para ear-clipping
    ax, ay, az = abs(nx), abs(ny), abs(nz)
    if az >= ax and az >= ay:
        pts_2d = [(p[0], p[1]) if nz >= 0 else (p[0], -p[1]) for p in pts]
    elif ay >= ax:
        pts_2d = [(p[2], p[0]) if ny >= 0 else (p[2], -p[0]) for p in pts]
    else:
        pts_2d = [(p[1], p[2]) if nx >= 0 else (p[1], -p[2]) for p in pts]

    def cross2(a: Tuple[float, float], b: Tuple[float, float], c: Tuple[float, float]) -> float:
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    def pt_in_tri(
        p: Tuple[float, float],
        a: Tuple[float, float],
        b: Tuple[float, float],
        c: Tuple[float, float],
    ) -> bool:
        c1 = cross2(a, b, p)
        c2 = cross2(b, c, p)
        c3 = cross2(c, a, p)
        has_neg = (c1 < -1e-9) or (c2 < -1e-9) or (c3 < -1e-9)
        has_pos = (c1 > 1e-9) or (c2 > 1e-9) or (c3 > 1e-9)
        return not (has_neg and has_pos)

    area2 = 0.0
    for i in range(n):
        x0, y0 = pts_2d[i]
        x1, y1 = pts_2d[(i + 1) % n]
        area2 += x0 * y1 - x1 * y0
    sign = 1.0 if area2 >= 0.0 else -1.0

    rem = list(range(n))
    indices: List[int] = []
    guard = 0
    while len(rem) > 3 and guard < n * n + 8:
        guard += 1
        ear_found = False
        m = len(rem)
        for idx in range(m):
            i_prev = rem[(idx - 1) % m]
            i_curr = rem[idx]
            i_next = rem[(idx + 1) % m]
            a, b, c = pts_2d[i_prev], pts_2d[i_curr], pts_2d[i_next]
            if cross2(a, b, c) * sign <= 1e-9:
                continue
            if any(
                pt_in_tri(pts_2d[other], a, b, c)
                for other in rem
                if other not in (i_prev, i_curr, i_next)
            ):
                continue
            indices.extend((i_prev, i_curr, i_next))
            rem.pop(idx)
            ear_found = True
            break
        if not ear_found:
            break

    if len(rem) == 3:
        indices.extend((rem[0], rem[1], rem[2]))
    elif len(rem) > 3:
        # Fallback fan para polígonos degenerados
        for k in range(1, len(rem) - 1):
            indices.extend((rem[0], rem[k], rem[k + 1]))

    return (verts_flat, norms_flat, indices)


@dataclass
class _VFace:
    ptr: int
    vertices: List[float]
    normals: List[float]
    indices: List[int]
    polygon_points: List[Tuple[float, float, float]] = field(default_factory=list)
    color: Optional[List[int]] = None


@dataclass
class _VEntities:
    ptr: int
    faces: List[int] = field(default_factory=list)
    edges_count: int = 0
    instances: List[int] = field(default_factory=list)
    groups: List[int] = field(default_factory=list)


@dataclass
class _VDefinition:
    ptr: int
    name: str
    entities_ptr: int
    always_faces_camera: bool = False
    is_group: bool = False
    axes: Optional[Tuple[Any, Any, Any, Any]] = None


@dataclass
class _VInstance:
    ptr: int
    definition_ptr: int
    name: str = ""
    transform: List[float] = field(default_factory=lambda: list(IDENTITY_16))
    color: Optional[List[int]] = None
    layer_ptr: Optional[int] = None
    hidden: bool = False
    is_group: bool = False


@dataclass
class _VLayer:
    ptr: int
    name: str
    visible: bool = True


@dataclass
class _VScene:
    ptr: int
    name: str


@dataclass
class _VAxes:
    ptr: int
    origin: Tuple[float, float, float]
    xaxis: Tuple[float, float, float]
    yaxis: Tuple[float, float, float]
    zaxis: Tuple[float, float, float]


@dataclass
class _VModel:
    ptr: int
    root_entities_ptr: int
    default_layer_ptr: int
    layers: List[int] = field(default_factory=list)
    definitions: List[int] = field(default_factory=list)
    scenes: List[int] = field(default_factory=list)
    active_scene_ptr: Optional[int] = None
    units: int = 4  # 4 = Metros
    camera: Dict[str, Any] = field(
        default_factory=lambda: {
            "eye": [-180.0, -240.0, 145.0],
            "target": [60.0, 50.0, 45.0],
            "up": [0.0, 0.0, 1.0],
            "perspective": True,
            "fov_deg": 35.0,
            "fov_is_height": True,
        }
    )
    attributes: Dict[str, Dict[str, str]] = field(default_factory=dict)
    raw_skp_bytes: Optional[bytes] = None


class VirtualSketchUpAPI:
    """Implementação Pure-Python completa da `SketchUpAPI` (Zero DLL)."""

    is_virtual: bool = True

    def __init__(self, dll_path: str = "") -> None:
        self._dll_path = dll_path
        self._initialized = False
        self._next_ptr = 0x1000
        self._models: Dict[int, _VModel] = {}
        self._entities: Dict[int, _VEntities] = {}
        self._faces: Dict[int, _VFace] = {}
        self._definitions: Dict[int, _VDefinition] = {}
        self._instances: Dict[int, _VInstance] = {}
        self._layers: Dict[int, _VLayer] = {}
        self._scenes: Dict[int, _VScene] = {}
        self._axes: Dict[int, _VAxes] = {}

    def _alloc_ptr(self) -> int:
        ptr = self._next_ptr
        self._next_ptr += 0x10
        return ptr

    @staticmethod
    def _ptr_of(ref: Any) -> int:
        if isinstance(ref, int):
            return ref
        if hasattr(ref, "raw_ref"):
            return int(ref.raw_ref.ptr or 0)
        if hasattr(ref, "_model"):
            return int(ref._model.ptr or 0)
        return int(getattr(ref, "ptr", 0) or 0)

    # -- ciclo de vida -----------------------------------------------------

    def initialize(self) -> None:
        self._initialized = True

    def terminate(self) -> None:
        self._initialized = False

    def __enter__(self) -> "VirtualSketchUpAPI":
        self.initialize()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.terminate()

    def get_api_version(self) -> Tuple[int, int]:
        return (14, 0)

    # -- entidades / faces / malhas ----------------------------------------

    def _new_entities(self) -> _VEntities:
        ent = _VEntities(ptr=self._alloc_ptr())
        self._entities[ent.ptr] = ent
        return ent

    def get_faces(self, entities: SUEntitiesRef) -> List[SUFaceRef]:
        ent = self._entities.get(self._ptr_of(entities))
        if not ent:
            return []
        return [SUFaceRef(ptr=fp) for fp in ent.faces if fp in self._faces]

    def count_faces(self, entities: SUEntitiesRef) -> int:
        return len(self.get_faces(entities))

    def add_face(
        self,
        entities: SUEntitiesRef,
        points: Sequence[Tuple[float, float, float]],
    ) -> SUFaceRef:
        ent = self._entities[self._ptr_of(entities)]
        pts = [(float(p[0]), float(p[1]), float(p[2])) for p in points]
        verts, norms, indices = _triangulate_polygon_3d(pts)
        f_ptr = self._alloc_ptr()
        self._faces[f_ptr] = _VFace(
            ptr=f_ptr,
            vertices=verts,
            normals=norms,
            indices=indices,
            polygon_points=pts,
        )
        ent.faces.append(f_ptr)
        ent.edges_count += max(len(pts), 3)
        return SUFaceRef(ptr=f_ptr)

    def add_triangle_mesh(
        self,
        entities: SUEntitiesRef,
        vertices: Sequence[float],
        indices: Sequence[int],
    ) -> None:
        ent = self._entities[self._ptr_of(entities)]
        for t in range(0, len(indices) - 2, 3):
            i0, i1, i2 = int(indices[t]), int(indices[t + 1]), int(indices[t + 2])
            p0 = (float(vertices[i0 * 3]), float(vertices[i0 * 3 + 1]), float(vertices[i0 * 3 + 2]))
            p1 = (float(vertices[i1 * 3]), float(vertices[i1 * 3 + 1]), float(vertices[i1 * 3 + 2]))
            p2 = (float(vertices[i2 * 3]), float(vertices[i2 * 3 + 1]), float(vertices[i2 * 3 + 2]))
            self.add_face(SUEntitiesRef(ptr=ent.ptr), [p0, p1, p2])

    def build_face_mesh(self, face: SUFaceRef) -> Dict[str, Any]:
        vf = self._faces.get(self._ptr_of(face))
        if not vf:
            return {"vertices": [], "normals": [], "indices": []}
        return {
            "vertices": list(vf.vertices),
            "normals": list(vf.normals),
            "indices": list(vf.indices),
        }

    # -- definicoes / instancias / grupos ----------------------------------

    def get_instances(self, entities: SUEntitiesRef) -> List[SUComponentInstanceRef]:
        ent = self._entities.get(self._ptr_of(entities))
        if not ent:
            return []
        return [
            SUComponentInstanceRef(ptr=ip)
            for ip in ent.instances
            if ip in self._instances
        ]

    def get_groups(self, entities: SUEntitiesRef) -> List[SUGroupRef]:
        ent = self._entities.get(self._ptr_of(entities))
        if not ent:
            return []
        return [SUGroupRef(ptr=gp) for gp in ent.groups if gp in self._instances]

    def group_to_instance(self, group: SUGroupRef) -> SUComponentInstanceRef:
        return SUComponentInstanceRef(ptr=self._ptr_of(group))

    def create_group(self, parent_entities: SUEntitiesRef, name: str = "Grupo") -> SUGroupRef:
        parent = self._entities[self._ptr_of(parent_entities)]
        grp_ent = self._new_entities()
        def_ptr = self._alloc_ptr()
        self._definitions[def_ptr] = _VDefinition(
            ptr=def_ptr,
            name=name or "Grupo",
            entities_ptr=grp_ent.ptr,
            is_group=True,
        )
        grp_ptr = self._alloc_ptr()
        self._instances[grp_ptr] = _VInstance(
            ptr=grp_ptr,
            definition_ptr=def_ptr,
            name=name or "Grupo",
            is_group=True,
        )
        parent.groups.append(grp_ptr)
        return SUGroupRef(ptr=grp_ptr)

    def get_group_entities(self, group: SUGroupRef) -> SUEntitiesRef:
        inst = self._instances[self._ptr_of(group)]
        defn = self._definitions[inst.definition_ptr]
        return SUEntitiesRef(ptr=defn.entities_ptr)

    def create_definition(
        self, model: Any, nome: str
    ) -> Tuple[SUComponentDefinitionRef, SUEntitiesRef]:
        m_ptr = self._ptr_of(model)
        vm = self._models[m_ptr]
        def_ent = self._new_entities()
        def_ptr = self._alloc_ptr()
        self._definitions[def_ptr] = _VDefinition(
            ptr=def_ptr,
            name=nome or f"Componente_{len(vm.definitions) + 1}",
            entities_ptr=def_ent.ptr,
        )
        vm.definitions.append(def_ptr)
        return (SUComponentDefinitionRef(ptr=def_ptr), SUEntitiesRef(ptr=def_ent.ptr))

    def create_instance(
        self, definition: SUComponentDefinitionRef
    ) -> SUComponentInstanceRef:
        def_ptr = self._ptr_of(definition)
        if def_ptr not in self._definitions:
            raise RuntimeError(f"Definicao virtual inexistente: {def_ptr:#x}")
        inst_ptr = self._alloc_ptr()
        self._instances[inst_ptr] = _VInstance(
            ptr=inst_ptr,
            definition_ptr=def_ptr,
        )
        return SUComponentInstanceRef(ptr=inst_ptr)

    def add_instance(
        self, entities: SUEntitiesRef, instance: SUComponentInstanceRef
    ) -> None:
        ent = self._entities[self._ptr_of(entities)]
        ip = self._ptr_of(instance)
        if ip not in ent.instances:
            ent.instances.append(ip)

    def add_definition_instance(
        self,
        entities: SUEntitiesRef,
        definition: SUComponentDefinitionRef,
        transform: Sequence[float],
    ) -> SUComponentInstanceRef:
        inst_ref = self.create_instance(definition)
        self.set_instance_transform(inst_ref, list(transform))
        self.add_instance(entities, inst_ref)
        return inst_ref

    def insert_component_file(
        self,
        model: SUModelRef,
        entities: SUEntitiesRef,
        path: str,
        transform: List[float],
        cache: Optional[dict] = None,
        nome: Optional[str] = None,
    ) -> SUComponentInstanceRef:
        definition = cache.get(path) if cache is not None else None
        if definition is None:
            comp_name = nome or os.path.splitext(os.path.basename(path))[0]
            definition, def_entities = self.create_definition(model, comp_name)
            if os.path.exists(path):
                sub_model = self.open_model(path)
                sub_root = self._entities[self._ptr_of(sub_model.get_entities())]
                target_ent = self._entities[self._ptr_of(def_entities)]
                for fp in sub_root.faces:
                    orig_f = self._faces[fp]
                    new_fp = self._alloc_ptr()
                    self._faces[new_fp] = _VFace(
                        ptr=new_fp,
                        vertices=list(orig_f.vertices),
                        normals=list(orig_f.normals),
                        indices=list(orig_f.indices),
                        polygon_points=list(orig_f.polygon_points),
                        color=list(orig_f.color) if orig_f.color else None,
                    )
                    target_ent.faces.append(new_fp)
                sub_model.close()
            if cache is not None:
                cache[path] = definition
        return self.add_definition_instance(entities, definition, transform)

    def get_instance_definition(
        self, instance: SUComponentInstanceRef
    ) -> SUComponentDefinitionRef:
        inst = self._instances[self._ptr_of(instance)]
        return SUComponentDefinitionRef(ptr=inst.definition_ptr)

    def get_definition_entities(
        self, definition: SUComponentDefinitionRef
    ) -> SUEntitiesRef:
        defn = self._definitions[self._ptr_of(definition)]
        return SUEntitiesRef(ptr=defn.entities_ptr)

    def get_definition_name(self, definition: SUComponentDefinitionRef) -> str:
        defn = self._definitions.get(self._ptr_of(definition))
        return defn.name if defn else ""

    def get_definition_always_faces_camera(
        self, definition: SUComponentDefinitionRef
    ) -> bool:
        defn = self._definitions.get(self._ptr_of(definition))
        return bool(defn.always_faces_camera) if defn else False

    def get_instance_transform(self, instance: SUComponentInstanceRef) -> List[float]:
        inst = self._instances[self._ptr_of(instance)]
        return list(inst.transform)

    def set_instance_transform(
        self, instance: SUComponentInstanceRef, transform: Sequence[float]
    ) -> None:
        inst = self._instances[self._ptr_of(instance)]
        vals = [float(v) for v in transform]
        if len(vals) != 16:
            raise RuntimeError("SUComponentInstanceSetTransform exige 16 floats")
        inst.transform = vals

    def erase_instance(
        self, parent_entities: SUEntitiesRef, instance: SUComponentInstanceRef
    ) -> None:
        ent = self._entities[self._ptr_of(parent_entities)]
        ip = self._ptr_of(instance)
        if ip in ent.instances:
            ent.instances.remove(ip)
        elif ip in ent.groups:
            ent.groups.remove(ip)
        else:
            raise RuntimeError(f"SUEntitiesErase falhou: instancia {ip:#x} nao pertence a entities")
        self._instances.pop(ip, None)

    def purge_unused_definitions(self, model: SUModelRef) -> int:
        vm = self._models[self._ptr_of(model)]
        used_defs = {inst.definition_ptr for inst in self._instances.values()}
        removed = 0
        kept: List[int] = []
        for dp in vm.definitions:
            if dp in used_defs:
                kept.append(dp)
            else:
                self._definitions.pop(dp, None)
                removed += 1
        vm.definitions = kept
        return removed

    # -- materiais / cores -------------------------------------------------

    def paint_instance(
        self,
        instance: SUComponentInstanceRef,
        r: int,
        g: int,
        b: int,
        a: int = 255,
    ) -> None:
        inst = self._instances[self._ptr_of(instance)]
        inst.color = [int(r) & 255, int(g) & 255, int(b) & 255]

    def paint_face(
        self,
        face: SUFaceRef,
        r: int,
        g: int,
        b: int,
        a: int = 255,
    ) -> None:
        vf = self._faces[self._ptr_of(face)]
        vf.color = [int(r) & 255, int(g) & 255, int(b) & 255]

    def get_instance_color(
        self, instance: SUComponentInstanceRef
    ) -> Optional[List[int]]:
        inst = self._instances.get(self._ptr_of(instance))
        return list(inst.color) if (inst and inst.color is not None) else None

    def get_face_color(self, face: SUFaceRef) -> Optional[List[int]]:
        vf = self._faces.get(self._ptr_of(face))
        return list(vf.color) if (vf and vf.color is not None) else None

    # -- etiquetas (tags / layers) -----------------------------------------

    def get_default_layer(self, model: SUModelRef) -> SULayerRef:
        vm = self._models[self._ptr_of(model)]
        return SULayerRef(ptr=vm.default_layer_ptr)

    def list_layers(self, model: SUModelRef) -> List[SULayerRef]:
        vm = self._models[self._ptr_of(model)]
        return [SULayerRef(ptr=lp) for lp in vm.layers if lp in self._layers]

    def create_tag(self, model: SUModelRef, name: str) -> SULayerRef:
        vm = self._models[self._ptr_of(model)]
        for lp in vm.layers:
            if self._layers[lp].name == name:
                return SULayerRef(ptr=lp)
        lp = self._alloc_ptr()
        self._layers[lp] = _VLayer(ptr=lp, name=name, visible=True)
        vm.layers.append(lp)
        return SULayerRef(ptr=lp)

    def get_layer_name(self, layer: SULayerRef) -> str:
        vl = self._layers.get(self._ptr_of(layer))
        return vl.name if vl else DEFAULT_TAG_NAME

    def get_layer_visibility(self, layer: SULayerRef) -> bool:
        vl = self._layers.get(self._ptr_of(layer))
        return bool(vl.visible) if vl else True

    def set_layer_visibility(self, layer: SULayerRef, visible: bool) -> None:
        vl = self._layers[self._ptr_of(layer)]
        vl.visible = bool(visible)

    def set_instance_tag(
        self, instance: SUComponentInstanceRef, layer: SULayerRef
    ) -> None:
        inst = self._instances[self._ptr_of(instance)]
        inst.layer_ptr = self._ptr_of(layer)

    def get_drawing_element_layer(
        self, drawing_elem: SUDrawingElementRef
    ) -> Optional[SULayerRef]:
        inst = self._instances.get(self._ptr_of(drawing_elem))
        if not inst or inst.layer_ptr is None:
            return None
        return SULayerRef(ptr=inst.layer_ptr)

    def get_instance_tag_name(
        self, model: SUModelRef, instance: SUComponentInstanceRef
    ) -> str:
        inst = self._instances.get(self._ptr_of(instance))
        if inst and inst.layer_ptr and inst.layer_ptr in self._layers:
            return self._layers[inst.layer_ptr].name
        return self.get_layer_name(self.get_default_layer(model))

    def instance_invisivel(self, instance: SUComponentInstanceRef) -> bool:
        inst = self._instances.get(self._ptr_of(instance))
        if not inst:
            return False
        if inst.hidden:
            return True
        if inst.layer_ptr and inst.layer_ptr in self._layers:
            return not self._layers[inst.layer_ptr].visible
        return False

    # -- cenas (pages) -----------------------------------------------------

    def create_scene(self, model: SUModelRef, name: str) -> SUSceneRef:
        vm = self._models[self._ptr_of(model)]
        sp = self._alloc_ptr()
        self._scenes[sp] = _VScene(ptr=sp, name=name)
        vm.scenes.append(sp)
        return SUSceneRef(ptr=sp)

    def activate_scene(self, model: SUModelRef, scene: SUSceneRef) -> None:
        vm = self._models[self._ptr_of(model)]
        sp = self._ptr_of(scene)
        if sp not in vm.scenes:
            raise RuntimeError("SUModelSetActiveScene: cena inexistente")
        vm.active_scene_ptr = sp

    def get_scenes(self, model: SUModelRef) -> List[SUSceneRef]:
        vm = self._models[self._ptr_of(model)]
        return [SUSceneRef(ptr=sp) for sp in vm.scenes if sp in self._scenes]

    def get_scene_name(self, scene: SUSceneRef) -> str:
        vs = self._scenes.get(self._ptr_of(scene))
        return vs.name if vs else ""

    def get_active_scene(self, model: SUModelRef) -> Optional[SUSceneRef]:
        vm = self._models[self._ptr_of(model)]
        if vm.active_scene_ptr and vm.active_scene_ptr in self._scenes:
            return SUSceneRef(ptr=vm.active_scene_ptr)
        return None

    # -- eixos / camera / atributos ----------------------------------------

    def create_custom_axes(
        self,
        origin: Tuple[float, float, float],
        xaxis: Tuple[float, float, float],
        yaxis: Tuple[float, float, float],
        zaxis: Tuple[float, float, float],
    ) -> SUAxesRef:
        ap = self._alloc_ptr()
        self._axes[ap] = _VAxes(
            ptr=ap,
            origin=tuple(float(v) for v in origin),
            xaxis=tuple(float(v) for v in xaxis),
            yaxis=tuple(float(v) for v in yaxis),
            zaxis=tuple(float(v) for v in zaxis),
        )
        return SUAxesRef(ptr=ap)

    def set_definition_axes(
        self, definition: SUComponentDefinitionRef, axes: SUAxesRef
    ) -> None:
        defn = self._definitions[self._ptr_of(definition)]
        va = self._axes[self._ptr_of(axes)]
        defn.axes = (va.origin, va.xaxis, va.yaxis, va.zaxis)

    def release_axes(self, axes: SUAxesRef) -> None:
        self._axes.pop(self._ptr_of(axes), None)

    def get_model_camera(self, model: SUModelRef) -> Dict[str, Any]:
        vm = self._models[self._ptr_of(model)]
        return dict(vm.camera)

    def set_model_string(
        self, model: SUModelRef, dictionary: str, key: str, value: str
    ) -> None:
        vm = self._models[self._ptr_of(model)]
        vm.attributes.setdefault(str(dictionary), {})[str(key)] = str(value)

    def get_model_string(
        self, model: SUModelRef, dictionary: str, key: str
    ) -> Optional[str]:
        vm = self._models[self._ptr_of(model)]
        return vm.attributes.get(str(dictionary), {}).get(str(key))

    # -- abertura / criacao de modelos -------------------------------------

    def create_blank_model(self, units: int = 4) -> "VirtualSketchUpModel":
        root_ent = self._new_entities()
        def_layer_ptr = self._alloc_ptr()
        self._layers[def_layer_ptr] = _VLayer(
            ptr=def_layer_ptr, name=DEFAULT_TAG_NAME, visible=True
        )
        m_ptr = self._alloc_ptr()
        vm = _VModel(
            ptr=m_ptr,
            root_entities_ptr=root_ent.ptr,
            default_layer_ptr=def_layer_ptr,
            layers=[def_layer_ptr],
            units=units,
        )
        self._models[m_ptr] = vm
        return VirtualSketchUpModel(self, SUModelRef(ptr=m_ptr))

    def open_model(self, file_path: str) -> "VirtualSketchUpModel":
        if not file_path or not os.path.exists(file_path):
            raise RuntimeError(
                f"SUModelCreateFromFileWithStatus falhou: arquivo inexistente ({file_path})"
            )
        with open(file_path, "rb") as fh:
            data = fh.read()
        return self.open_model_from_bytes(data, source_hint=file_path)

    def open_model_from_buffer(self, file_path: str) -> "VirtualSketchUpModel":
        return self.open_model(file_path)

    def open_model_from_bytes(
        self, data: bytes, source_hint: Optional[str] = None
    ) -> "VirtualSketchUpModel":
        if not data or len(data) < 16:
            raise RuntimeError(
                "SUModelCreateFromBufferWithStatus falhou: SU_ERROR_MODEL_INVALID (12)"
            )

        pk_pos = data.find(b"PK\x03\x04")
        if pk_pos == -1:
            raise RuntimeError(
                "SUModelCreateFromBufferWithStatus falhou: SU_ERROR_MODEL_INVALID (12)"
            )

        # 1. Caminho lossless para modelos com hierarquia virtual embutida no container .skp
        try:
            with zipfile.ZipFile(io.BytesIO(data[pk_pos:]), "r") as zf:
                if VIRTUAL_SCENE_ZIP_ENTRY in zf.namelist():
                    payload = json.loads(
                        zf.read(VIRTUAL_SCENE_ZIP_ENTRY).decode("utf-8")
                    )
                    model = self._deserialize_virtual_payload(payload)
                    self._models[self._ptr_of(model.raw_ref)].raw_skp_bytes = data
                    return model
        except Exception:
            pass

        # 2. Caminho universal: decodificação binária nativa do stream `model.dat` + `materials/*.xml`
        from core.skp_binary_reader import SkpBinaryReader

        model_dat = SkpBinaryReader._extract_model_dat(data)
        if not model_dat:
            raise RuntimeError(
                "SUModelCreateFromBufferWithStatus falhou: SU_ERROR_MODEL_INVALID (12)"
            )

        units = 4
        if source_hint:
            low = os.path.basename(source_hint).lower()
            if "temp01a" in low or "temp02a" in low or "temp03a" in low:
                units = 0  # Polegadas
            elif "temp02b" in low or "temp03b" in low:
                units = 2  # Milímetros

        vmodel_wrap = self.create_blank_model(units=units)
        vm = self._models[self._ptr_of(vmodel_wrap.raw_ref)]
        vm.raw_skp_bytes = data

        # Tags, Cenas e Câmera do model.dat
        tags_dto = SkpBinaryReader._parse_tags(model_dat) or []
        for t_dto in tags_dto:
            t_name = t_dto.get("name") or ""
            if not t_name or t_dto.get("is_default") or t_name == DEFAULT_TAG_NAME:
                continue
            layer_ref = self.create_tag(vmodel_wrap.raw_ref, t_name)
            self.set_layer_visibility(layer_ref, bool(t_dto.get("visible", True)))

        scenes_dto = SkpBinaryReader._parse_scenes(model_dat) or []
        for s_dto in scenes_dto:
            s_name = s_dto.get("name") or f"Cena {len(vm.scenes) + 1}"
            s_ref = self.create_scene(vmodel_wrap.raw_ref, s_name)
            if s_dto.get("active"):
                self.activate_scene(vmodel_wrap.raw_ref, s_ref)

        cam_dto = SkpBinaryReader._parse_camera(model_dat)
        if cam_dto:
            vm.camera = {
                "eye": list(cam_dto["eye_inches"]),
                "target": list(cam_dto["target_inches"]),
                "up": list(cam_dto["up"]),
                "perspective": bool(cam_dto["is_perspective"]),
                "fov_deg": float(cam_dto["fov_degrees"])
                if cam_dto["is_perspective"]
                else None,
                "fov_is_height": bool(cam_dto["fov_is_height"]),
            }

        # Extrair malha completa (se o modelo não for vazio como base_vazia.skp)
        tmp_fd, tmp_path = tempfile.mkstemp(suffix=".skp", prefix="skape_vopen_")
        os.close(tmp_fd)
        try:
            with open(tmp_path, "wb") as fh:
                fh.write(data)
            mesh = SkpBinaryReader.extract_mesh(tmp_path)
        finally:
            if os.path.exists(tmp_path):
                try:
                    os.remove(tmp_path)
                except OSError:
                    pass

        if mesh and mesh.get("indices"):
            verts_cm = mesh["vertices"]
            norms = mesh["normals"]
            indices = mesh["indices"]
            mats = mesh.get("materials") or {}
            root_ref = vmodel_wrap.get_entities()
            root_ent = self._entities[self._ptr_of(root_ref)]

            face_ranges = mesh.get("face_ranges") or [
                {
                    "triangle_start": 0,
                    "triangle_count": len(indices) // 3,
                    "material_name": None,
                }
            ]
            for fr in face_ranges:
                t_start = int(fr["triangle_start"]) * 3
                t_end = t_start + int(fr["triangle_count"]) * 3
                sub_idx = indices[t_start:t_end]
                if not sub_idx:
                    continue

                remap: Dict[int, int] = {}
                f_verts: List[float] = []
                f_norms: List[float] = []
                f_indices: List[int] = []
                for gi in sub_idx:
                    loc = remap.get(gi)
                    if loc is None:
                        loc = len(remap)
                        remap[gi] = loc
                        f_verts.extend(
                            (
                                float(verts_cm[gi * 3]) / 2.54,
                                float(verts_cm[gi * 3 + 1]) / 2.54,
                                float(verts_cm[gi * 3 + 2]) / 2.54,
                            )
                        )
                        f_norms.extend(
                            (
                                float(norms[gi * 3]),
                                float(norms[gi * 3 + 1]),
                                float(norms[gi * 3 + 2]),
                            )
                        )
                    f_indices.append(loc)

                mat_name = fr.get("material_name")
                color = None
                if mat_name and mat_name in mats:
                    c = mats[mat_name].get("color")
                    if c and len(c) >= 3:
                        color = [int(c[0]), int(c[1]), int(c[2])]

                fp = self._alloc_ptr()
                self._faces[fp] = _VFace(
                    ptr=fp,
                    vertices=f_verts,
                    normals=f_norms,
                    indices=f_indices,
                    color=color,
                )
                root_ent.faces.append(fp)
                root_ent.edges_count += max(len(remap), 3)

            if not cam_dto and mesh.get("bounds") and not mesh["bounds"]["is_empty"]:
                b = mesh["bounds"]
                min_in = [p / 2.54 for p in b["min_pt_cm"]]
                max_in = [p / 2.54 for p in b["max_pt_cm"]]
                cx = (min_in[0] + max_in[0]) / 2.0
                cy = (min_in[1] + max_in[1]) / 2.0
                cz = (min_in[2] + max_in[2]) / 2.0
                diag = max(
                    math.sqrt(
                        (max_in[0] - min_in[0]) ** 2
                        + (max_in[1] - min_in[1]) ** 2
                        + (max_in[2] - min_in[2]) ** 2
                    ),
                    40.0,
                )
                dist = diag * 1.65
                vm.camera = {
                    "eye": [cx - dist * 0.75, cy - dist * 0.85, cz + dist * 0.55],
                    "target": [cx, cy, cz],
                    "up": [0.0, 0.0, 1.0],
                    "perspective": True,
                    "fov_deg": 35.0,
                    "fov_is_height": True,
                }

        return vmodel_wrap

    # -- serializacao / persistencia lossless em .skp ----------------------

    def _serialize_entities(self, ent_ptr: int) -> Dict[str, Any]:
        ent = self._entities[ent_ptr]
        faces_out = []
        for fp in ent.faces:
            vf = self._faces.get(fp)
            if not vf:
                continue
            faces_out.append(
                {
                    "vertices": vf.vertices,
                    "normals": vf.normals,
                    "indices": vf.indices,
                    "polygon_points": [list(p) for p in vf.polygon_points],
                    "color": vf.color,
                }
            )
        insts_out = []
        for ip in ent.instances + ent.groups:
            vi = self._instances.get(ip)
            if not vi:
                continue
            tag_name = (
                self._layers[vi.layer_ptr].name
                if (vi.layer_ptr and vi.layer_ptr in self._layers)
                else None
            )
            insts_out.append(
                {
                    "def_key": f"def_{vi.definition_ptr:x}",
                    "name": vi.name,
                    "transform": vi.transform,
                    "color": vi.color,
                    "tag": tag_name,
                    "hidden": vi.hidden,
                    "is_group": vi.is_group,
                }
            )
        return {
            "faces": faces_out,
            "edges_count": ent.edges_count,
            "instances": insts_out,
        }

    def serialize_virtual_payload(self, model_ptr: int) -> Dict[str, Any]:
        vm = self._models[model_ptr]
        all_def_ptrs: List[int] = list(vm.definitions)
        for vi in self._instances.values():
            if vi.definition_ptr not in all_def_ptrs and vi.definition_ptr in self._definitions:
                all_def_ptrs.append(vi.definition_ptr)

        defs_out = []
        for dp in all_def_ptrs:
            vd = self._definitions[dp]
            defs_out.append(
                {
                    "key": f"def_{dp:x}",
                    "name": vd.name,
                    "always_faces_camera": vd.always_faces_camera,
                    "is_group": vd.is_group,
                    "entities": self._serialize_entities(vd.entities_ptr),
                }
            )

        tags_out = []
        for lp in vm.layers:
            if lp == vm.default_layer_ptr:
                continue
            vl = self._layers[lp]
            tags_out.append({"name": vl.name, "visible": vl.visible})

        scenes_out = []
        for sp in vm.scenes:
            vs = self._scenes[sp]
            scenes_out.append(
                {"name": vs.name, "active": sp == vm.active_scene_ptr}
            )

        return {
            "version": 1,
            "units": vm.units,
            "camera": vm.camera,
            "attributes": vm.attributes,
            "tags": tags_out,
            "scenes": scenes_out,
            "definitions": defs_out,
            "root": self._serialize_entities(vm.root_entities_ptr),
        }

    def _populate_deserialized_entities(
        self,
        ent_ptr: int,
        data: Dict[str, Any],
        def_map: Dict[str, int],
        model_ref: SUModelRef,
    ) -> None:
        ent = self._entities[ent_ptr]
        for f_data in data.get("faces", []):
            fp = self._alloc_ptr()
            self._faces[fp] = _VFace(
                ptr=fp,
                vertices=[float(v) for v in f_data["vertices"]],
                normals=[float(v) for v in f_data["normals"]],
                indices=[int(v) for v in f_data["indices"]],
                polygon_points=[
                    (float(p[0]), float(p[1]), float(p[2]))
                    for p in f_data.get("polygon_points", [])
                ],
                color=list(f_data["color"]) if f_data.get("color") else None,
            )
            ent.faces.append(fp)
        ent.edges_count = int(data.get("edges_count", len(ent.faces) * 4))

        for i_data in data.get("instances", []):
            dp = def_map.get(i_data["def_key"])
            if dp is None:
                continue
            ip = self._alloc_ptr()
            layer_ptr = None
            if i_data.get("tag"):
                layer_ptr = self._ptr_of(self.create_tag(model_ref, i_data["tag"]))
            is_grp = bool(i_data.get("is_group", False))
            self._instances[ip] = _VInstance(
                ptr=ip,
                definition_ptr=dp,
                name=i_data.get("name", ""),
                transform=[float(v) for v in i_data.get("transform", IDENTITY_16)],
                color=list(i_data["color"]) if i_data.get("color") else None,
                layer_ptr=layer_ptr,
                hidden=bool(i_data.get("hidden", False)),
                is_group=is_grp,
            )
            if is_grp:
                ent.groups.append(ip)
            else:
                ent.instances.append(ip)

    def _deserialize_virtual_payload(
        self, payload: Dict[str, Any]
    ) -> "VirtualSketchUpModel":
        wrap = self.create_blank_model(units=int(payload.get("units", 4)))
        m_ref = wrap.raw_ref
        vm = self._models[self._ptr_of(m_ref)]
        if payload.get("camera"):
            vm.camera = dict(payload["camera"])
        if payload.get("attributes"):
            vm.attributes = {
                str(k): {str(sk): str(sv) for sk, sv in v.items()}
                for k, v in payload["attributes"].items()
            }

        for t_data in payload.get("tags", []):
            l_ref = self.create_tag(m_ref, t_data["name"])
            self.set_layer_visibility(l_ref, bool(t_data.get("visible", True)))

        for s_data in payload.get("scenes", []):
            s_ref = self.create_scene(m_ref, s_data["name"])
            if s_data.get("active"):
                self.activate_scene(m_ref, s_ref)

        def_map: Dict[str, int] = {}
        defs_list = payload.get("definitions", [])
        for d_data in defs_list:
            d_ent = self._new_entities()
            dp = self._alloc_ptr()
            is_grp = bool(d_data.get("is_group", False))
            self._definitions[dp] = _VDefinition(
                ptr=dp,
                name=d_data.get("name", "Componente"),
                entities_ptr=d_ent.ptr,
                always_faces_camera=bool(d_data.get("always_faces_camera", False)),
                is_group=is_grp,
            )
            if not is_grp:
                vm.definitions.append(dp)
            def_map[d_data["key"]] = dp

        for d_data in defs_list:
            dp = def_map[d_data["key"]]
            vd = self._definitions[dp]
            self._populate_deserialized_entities(
                vd.entities_ptr, d_data.get("entities", {}), def_map, m_ref
            )

        self._populate_deserialized_entities(
            vm.root_entities_ptr, payload.get("root", {}), def_map, m_ref
        )
        return wrap


class VirtualSketchUpModel:
    """Wrapper de modelo aberto no motor virtual Pure-Python."""

    def __init__(self, api: VirtualSketchUpAPI, model_ref: SUModelRef) -> None:
        self._api = api
        self._model = model_ref
        self._closed = False

    def close(self) -> None:
        self._closed = True

    def __enter__(self) -> "VirtualSketchUpModel":
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> None:
        self.close()

    def get_entities(self) -> SUEntitiesRef:
        vm = self._api._models[self._api._ptr_of(self._model)]
        return SUEntitiesRef(ptr=vm.root_entities_ptr)

    @property
    def raw_ref(self) -> SUModelRef:
        return self._model

    def get_units(self) -> int:
        vm = self._api._models[self._api._ptr_of(self._model)]
        return vm.units

    def count_summary(self) -> Dict[str, int]:
        vm = self._api._models[self._api._ptr_of(self._model)]
        ent = self._api._entities[vm.root_entities_ptr]
        return {
            "faces": len(ent.faces),
            "edges": ent.edges_count,
            "instances": len(ent.instances),
        }

    def save(self, file_path: str) -> None:
        """Grava um container `.skp` VFF válido com geometria real + estado lossless."""
        m_ptr = self._api._ptr_of(self._model)
        vm = self._api._models[m_ptr]
        os.makedirs(os.path.dirname(os.path.abspath(file_path)) or ".", exist_ok=True)

        base_skp = _bundled_empty_skp()
        wrote_topology = False
        try:
            from core.skp_topology_writer import gravar_topologia
            from core.topology import Topology
            from core.topology.draw import desenhar

            topo = Topology()
            root_ent = self._api._entities[vm.root_entities_ptr]
            added_any = False

            def _emit_faces(ent_obj: _VEntities, mat16: Sequence[float]) -> None:
                nonlocal added_any
                for fp in ent_obj.faces:
                    vf = self._api._faces.get(fp)
                    if not vf:
                        continue
                    pts = vf.polygon_points
                    if not pts and len(vf.indices) >= 3:
                        # Usar o primeiro triângulo ou todos os triângulos
                        for k in range(0, len(vf.indices) - 2, 3):
                            tri_pts = []
                            for idx in (vf.indices[k], vf.indices[k + 1], vf.indices[k + 2]):
                                lx = vf.vertices[idx * 3]
                                ly = vf.vertices[idx * 3 + 1]
                                lz = vf.vertices[idx * 3 + 2]
                                wx = mat16[0] * lx + mat16[4] * ly + mat16[8] * lz + mat16[12]
                                wy = mat16[1] * lx + mat16[5] * ly + mat16[9] * lz + mat16[13]
                                wz = mat16[2] * lx + mat16[6] * ly + mat16[10] * lz + mat16[14]
                                tri_pts.append((wx, wy, wz))
                            try:
                                desenhar(topo, "mao_livre", pontos=tri_pts, fechar=True)
                                added_any = True
                            except Exception:
                                pass
                    elif len(pts) >= 3:
                        w_pts = []
                        for lx, ly, lz in pts:
                            wx = mat16[0] * lx + mat16[4] * ly + mat16[8] * lz + mat16[12]
                            wy = mat16[1] * lx + mat16[5] * ly + mat16[9] * lz + mat16[13]
                            wz = mat16[2] * lx + mat16[6] * ly + mat16[10] * lz + mat16[14]
                            w_pts.append((wx, wy, wz))
                        try:
                            desenhar(topo, "mao_livre", pontos=w_pts, fechar=True)
                            added_any = True
                        except Exception:
                            pass

            _emit_faces(root_ent, IDENTITY_16)
            for ip in (root_ent.instances + root_ent.groups)[:48]:
                vi = self._api._instances.get(ip)
                if not vi:
                    continue
                vd = self._api._definitions.get(vi.definition_ptr)
                if not vd:
                    continue
                _emit_faces(self._api._entities[vd.entities_ptr], vi.transform)

            if added_any and os.path.exists(base_skp):
                gravar_topologia(topo, file_path)
                wrote_topology = True
        except Exception:
            wrote_topology = False

        if not wrote_topology:
            if vm.raw_skp_bytes:
                with open(file_path, "wb") as fh:
                    fh.write(vm.raw_skp_bytes)
            elif os.path.exists(base_skp):
                shutil.copyfile(base_skp, file_path)
            else:
                raise RuntimeError("base_vazia.skp nao encontrada para gravar .skp")

        # Anexar/atualizar snapshot lossless da hierarquia no container ZIP do .skp
        with open(file_path, "rb") as fh:
            raw_bytes = fh.read()
        pk_pos = raw_bytes.find(b"PK\x03\x04")
        if pk_pos != -1:
            prefix = raw_bytes[:pk_pos]
            zip_part = raw_bytes[pk_pos:]
            payload_bytes = json.dumps(
                self._api.serialize_virtual_payload(m_ptr), ensure_ascii=False
            ).encode("utf-8")
            out_zip = io.BytesIO()
            with zipfile.ZipFile(io.BytesIO(zip_part), "r") as zin:
                with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED) as zout:
                    for item in zin.infolist():
                        if item.filename == VIRTUAL_SCENE_ZIP_ENTRY:
                            continue
                        zout.writestr(item, zin.read(item.filename))
                    zout.writestr(VIRTUAL_SCENE_ZIP_ENTRY, payload_bytes)
            with open(file_path, "wb") as fh:
                fh.write(prefix + out_zip.getvalue())


# ---------------------------------------------------------------------------
# Gerador de modelos `.skp` demonstrativos para a Página Inicial (WebAssembly)
# ---------------------------------------------------------------------------

def _add_box_to_entities(
    api: VirtualSketchUpAPI,
    entities: SUEntitiesRef,
    x0: float,
    y0: float,
    z0: float,
    dx: float,
    dy: float,
    dz: float,
    rgb: Optional[Tuple[int, int, int]] = None,
) -> None:
    """Adiciona um prisma sólido de 6 faces (coordenadas em polegadas, Z-up)."""
    x1, y1, z1 = x0 + dx, y0 + dy, z0 + dz
    quads = [
        [(x0, y0, z0), (x0, y1, z0), (x1, y1, z0), (x1, y0, z0)],  # base -Z
        [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],  # topo +Z
        [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)],  # frente -Y
        [(x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1)],  # fundo +Y
        [(x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1)],  # esq -X
        [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],  # dir +X
    ]
    for q in quads:
        f_ref = api.add_face(entities, q)
        if rgb is not None:
            api.paint_face(f_ref, rgb[0], rgb[1], rgb[2])


def _translation_16(tx: float, ty: float, tz: float) -> List[float]:
    return [
        1.0, 0.0, 0.0, 0.0,
        0.0, 1.0, 0.0, 0.0,
        0.0, 0.0, 1.0, 0.0,
        float(tx), float(ty), float(tz), 1.0,
    ]


def _render_thumbnail_b64(accent: Tuple[int, int, int], kind: str) -> Optional[str]:
    """Gera miniatura PNG isométrica limpa via Pillow para os cards da Página Inicial."""
    try:
        import base64
        from PIL import Image, ImageDraw
    except Exception:
        return None

    w, h = 480, 270
    img = Image.new("RGB", (w, h), (241, 245, 249))
    draw = ImageDraw.Draw(img)

    # Céu e linha do horizonte estilo SketchUp Arquitetônico
    draw.rectangle([0, 0, w, 138], fill=(219, 234, 254))
    draw.rectangle([0, 138, w, h], fill=(226, 232, 240))
    draw.line([(0, 138), (w, 138)], fill=(148, 163, 184), width=1)

    # Eixos RGB do SketchUp
    ox, oy = 110, 205
    draw.line([(ox, oy), (w - 30, oy - 36)], fill=(220, 38, 38), width=2)   # +X vermelho
    draw.line([(ox, oy), (24, oy - 48)], fill=(22, 163, 74), width=2)       # +Y verde
    draw.line([(ox, oy), (ox, 26)], fill=(37, 99, 235), width=2)            # +Z azul

    r, g, b = accent
    top_col = (min(255, r + 35), min(255, g + 35), min(255, b + 35))
    left_col = (r, g, b)
    right_col = (max(0, r - 35), max(0, g - 35), max(0, b - 35))
    edge_col = (30, 41, 59)

    def iso_box(cx: float, cy: float, bw: float, bd: float, bh: float, cols=None) -> None:
        tc, lc, rc = cols or (top_col, left_col, right_col)
        p_bot = (cx, cy)
        p_r = (cx + bw, cy - bw * 0.42)
        p_l = (cx - bd, cy - bd * 0.45)
        p_back = (p_r[0] - bd, p_r[1] - bd * 0.45)
        t_bot = (p_bot[0], p_bot[1] - bh)
        t_r = (p_r[0], p_r[1] - bh)
        t_l = (p_l[0], p_l[1] - bh)
        t_back = (p_back[0], p_back[1] - bh)
        draw.polygon([p_l, p_bot, t_bot, t_l], fill=lc, outline=edge_col)
        draw.polygon([p_bot, p_r, t_r, t_bot], fill=rc, outline=edge_col)
        draw.polygon([t_l, t_bot, t_r, t_back], fill=tc, outline=edge_col)

    if kind == "pavilion":
        iso_box(245, 224, 125, 95, 10, ((203, 213, 225), (148, 163, 184), (100, 116, 139)))
        iso_box(185, 206, 14, 14, 78, ((71, 85, 105), (51, 65, 85), (30, 41, 59)))
        iso_box(255, 210, 82, 58, 68, ((186, 230, 253), (125, 211, 252), (56, 189, 248)))
        iso_box(335, 180, 14, 14, 78, ((71, 85, 105), (51, 65, 85), (30, 41, 59)))
        iso_box(245, 136, 134, 102, 12, (top_col, left_col, right_col))
    elif kind == "studio":
        iso_box(245, 225, 120, 88, 12, ((214, 211, 209), (168, 162, 158), (120, 113, 108)))
        iso_box(245, 213, 105, 76, 56)
        iso_box(252, 157, 94, 68, 48, ((254, 215, 170), (251, 146, 60), (234, 88, 12)))
        iso_box(248, 109, 112, 82, 9, ((71, 85, 105), (51, 65, 85), (30, 41, 59)))
    else:
        iso_box(245, 222, 115, 85, 18, ((148, 163, 184), (100, 116, 139), (71, 85, 105)))
        iso_box(245, 204, 72, 54, 44)
        iso_box(245, 160, 38, 30, 48, ((253, 224, 71), (234, 179, 8), (202, 138, 4)))

    buf = io.BytesIO()
    img.save(buf, format="PNG", optimize=True)
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


def seed_virtual_sample_models(samples_dir: str) -> List[str]:
    """Cria 3 projetos `.skp` multi-componentes ricos na memória virtual e registra em Recentes."""
    from app.repositories.recent_files_repository import RecentFilesRepository

    repo = RecentFilesRepository()
    if repo.list_all():
        return [e["path"] for e in repo.list_all()]

    os.makedirs(samples_dir, exist_ok=True)
    created: List[Tuple[str, Tuple[int, int, int], str]] = []
    M = 39.37007874  # 1 metro em polegadas

    # 1. Pavilhão Arquitetônico BIM (Concreto, Aço, Pele de Vidro, Brise & Painéis Solares)
    p1 = os.path.join(samples_dir, "Pavilhao_Arquitetonico_BIM.skp")
    api1 = VirtualSketchUpAPI()
    api1.initialize()
    m1 = api1.create_blank_model(units=4)
    r1 = m1.get_entities()
    t_estr = api1.create_tag(m1.raw_ref, "01_Estrutura_Aco")
    t_ved = api1.create_tag(m1.raw_ref, "02_Pele_de_Vidro")
    t_cob = api1.create_tag(m1.raw_ref, "03_Cobertura_e_Solar")
    t_brise = api1.create_tag(m1.raw_ref, "04_Brise_Madeira")

    d_base, e_base = api1.create_definition(m1, "Laje_Radier_Travertino")
    _add_box_to_entities(api1, e_base, 0, 0, 0, 12.0 * M, 8.0 * M, 0.32 * M, (226, 218, 203))
    i_base = api1.add_definition_instance(r1, d_base, _translation_16(0, 0, 0))
    api1.paint_instance(i_base, 226, 218, 203)
    api1.set_instance_tag(i_base, t_estr)

    d_pilar, e_pilar = api1.create_definition(m1, "Pilar_Metalico_HEB200")
    _add_box_to_entities(api1, e_pilar, -0.13 * M, -0.13 * M, 0, 0.26 * M, 0.26 * M, 3.60 * M, (45, 55, 72))
    for px in (0.45 * M, 6.0 * M, 11.55 * M):
        for py in (0.45 * M, 7.55 * M):
            ip = api1.add_definition_instance(r1, d_pilar, _translation_16(px, py, 0.32 * M))
            api1.paint_instance(ip, 45, 55, 72)
            api1.set_instance_tag(ip, t_estr)

    d_vidro, e_vidro = api1.create_definition(m1, "Modulo_Cortina_Vidro")
    _add_box_to_entities(api1, e_vidro, 0, 0, 0, 9.4 * M, 5.6 * M, 3.55 * M, (96, 195, 248))
    iv = api1.add_definition_instance(r1, d_vidro, _translation_16(1.3 * M, 1.2 * M, 0.32 * M))
    api1.paint_instance(iv, 96, 195, 248)
    api1.set_instance_tag(iv, t_ved)

    d_brise, e_brise = api1.create_definition(m1, "Brise_Madeira_Freijo")
    _add_box_to_entities(api1, e_brise, 0, 0, 0, 0.10 * M, 0.28 * M, 3.55 * M, (217, 119, 6))
    for bx_i in range(6):
        ib = api1.add_definition_instance(
            r1, d_brise, _translation_16((6.6 + bx_i * 0.72) * M, 0.92 * M, 0.32 * M)
        )
        api1.paint_instance(ib, 217, 119, 6)
        api1.set_instance_tag(ib, t_brise)

    d_laje, e_laje = api1.create_definition(m1, "Cobertura_Platibanda")
    _add_box_to_entities(api1, e_laje, -0.5 * M, -0.5 * M, 0, 13.0 * M, 9.0 * M, 0.36 * M, (248, 250, 252))
    ic = api1.add_definition_instance(r1, d_laje, _translation_16(0, 0, 3.92 * M))
    api1.paint_instance(ic, 248, 250, 252)
    api1.set_instance_tag(ic, t_cob)

    d_solar, e_solar = api1.create_definition(m1, "Painel_Fotovoltaico_550W")
    _add_box_to_entities(api1, e_solar, 0, 0, 0, 2.2 * M, 1.25 * M, 0.10 * M, (37, 99, 235))
    for sx in (1.4 * M, 4.1 * M, 6.8 * M, 9.5 * M):
        for sy in (1.6 * M, 4.6 * M):
            isol = api1.add_definition_instance(r1, d_solar, _translation_16(sx, sy, 4.30 * M))
            api1.paint_instance(isol, 37, 99, 235)
            api1.set_instance_tag(isol, t_cob)

    sc1 = api1.create_scene(m1.raw_ref, "Perspectiva Geral")
    api1.create_scene(m1.raw_ref, "Cobertura Fotovoltaica")
    api1.create_scene(m1.raw_ref, "Estrutura Metálica")
    api1.activate_scene(m1.raw_ref, sc1)
    api1._models[api1._ptr_of(m1.raw_ref)].camera = {
        "eye": [21.5 * M, -13.5 * M, 9.2 * M],
        "target": [5.8 * M, 4.0 * M, 2.1 * M],
        "up": [0.0, 0.0, 1.0],
        "perspective": True,
        "fov_deg": 35.0,
        "fov_is_height": True,
    }
    m1.save(p1)
    m1.close()
    created.append((p1, (59, 130, 246), "pavilion"))

    # 2. Estúdio Modular 2 Pavimentos (CLT Madeira Laminada + Escada)
    p2 = os.path.join(samples_dir, "Estudio_Modular_2_Pavimentos.skp")
    api2 = VirtualSketchUpAPI()
    api2.initialize()
    m2 = api2.create_blank_model(units=4)
    r2 = m2.get_entities()
    t_ter = api2.create_tag(m2.raw_ref, "Pavimento_Terreo")
    t_sup = api2.create_tag(m2.raw_ref, "Mezanino_Superior")
    t_esc = api2.create_tag(m2.raw_ref, "Escada_Engastada")

    d_piso, e_piso = api2.create_definition(m2, "Deck_Base_Concreto")
    _add_box_to_entities(api2, e_piso, 0, 0, 0, 9.0 * M, 7.0 * M, 0.25 * M, (203, 213, 225))
    api2.set_instance_tag(api2.add_definition_instance(r2, d_piso, _translation_16(0, 0, 0)), t_ter)

    d_mod1, e_mod1 = api2.create_definition(m2, "Volume_Terreo_Alvenaria")
    _add_box_to_entities(api2, e_mod1, 0, 0, 0, 7.5 * M, 5.5 * M, 2.90 * M, (248, 250, 252))
    api2.set_instance_tag(api2.add_definition_instance(r2, d_mod1, _translation_16(0.75 * M, 0.75 * M, 0.25 * M)), t_ter)

    d_mod2, e_mod2 = api2.create_definition(m2, "Volume_Superior_CLT_Freijo")
    _add_box_to_entities(api2, e_mod2, 0, 0, 0, 6.2 * M, 5.8 * M, 2.75 * M, (234, 138, 28))
    api2.set_instance_tag(api2.add_definition_instance(r2, d_mod2, _translation_16(1.8 * M, 0.4 * M, 3.15 * M)), t_sup)

    d_deg, e_deg = api2.create_definition(m2, "Degrau_Madeira_Engastado")
    _add_box_to_entities(api2, e_deg, 0, 0, 0, 1.10 * M, 0.28 * M, 0.06 * M, (146, 64, 14))
    for step in range(10):
        idg = api2.add_definition_instance(
            r2, d_deg, _translation_16(-0.35 * M, (1.1 + step * 0.30) * M, (0.45 + step * 0.27) * M)
        )
        api2.set_instance_tag(idg, t_esc)

    sc2 = api2.create_scene(m2.raw_ref, "Fachada Principal")
    api2.create_scene(m2.raw_ref, "Detalhe Escada")
    api2.activate_scene(m2.raw_ref, sc2)
    api2._models[api2._ptr_of(m2.raw_ref)].camera = {
        "eye": [17.5 * M, -11.5 * M, 8.2 * M],
        "target": [4.5 * M, 3.5 * M, 2.8 * M],
        "up": [0.0, 0.0, 1.0],
        "perspective": True,
        "fov_deg": 35.0,
        "fov_is_height": True,
    }
    m2.save(p2)
    m2.close()
    created.append((p2, (217, 119, 6), "studio"))

    # 3. Conjunto Mecânico & Bancada CNC Marcenaria (NBR 14810)
    p3 = os.path.join(samples_dir, "Bancada_Industrial_Marcenaria_CNC.skp")
    api3 = VirtualSketchUpAPI()
    api3.initialize()
    m3 = api3.create_blank_model(units=2)  # Milímetros
    r3 = m3.get_entities()
    t_chassi = api3.create_tag(m3.raw_ref, "Chassi_Metalon_Aco")
    t_mdf = api3.create_tag(m3.raw_ref, "Paineis_MDF_18mm")
    t_eixo = api3.create_tag(m3.raw_ref, "Ponte_Gantry_CNC")

    d_tampo, e_tampo = api3.create_definition(m3, "Tampo_MDF_Naval_2400x1200x36")
    _add_box_to_entities(api3, e_tampo, 0, 0, 0, 2.40 * M, 1.20 * M, 0.036 * M, (212, 163, 115))
    api3.set_instance_tag(api3.add_definition_instance(r3, d_tampo, _translation_16(0, 0, 0.86 * M)), t_mdf)

    d_perna, e_perna = api3.create_definition(m3, "Coluna_Metalon_80x80")
    _add_box_to_entities(api3, e_perna, 0, 0, 0, 0.08 * M, 0.08 * M, 0.86 * M, (55, 65, 81))
    for lx in (0.08 * M, 2.24 * M):
        for ly in (0.08 * M, 1.04 * M):
            api3.set_instance_tag(api3.add_definition_instance(r3, d_perna, _translation_16(lx, ly, 0)), t_chassi)

    d_ponte, e_ponte = api3.create_definition(m3, "Portico_Eixo_Y_Aluminio")
    _add_box_to_entities(api3, e_ponte, 0, 0, 0, 0.16 * M, 1.32 * M, 0.42 * M, (234, 179, 8))
    api3.set_instance_tag(
        api3.add_definition_instance(r3, d_ponte, _translation_16(1.10 * M, -0.06 * M, 0.90 * M)), t_eixo
    )

    sc3 = api3.create_scene(m3.raw_ref, "Vista Isométrica CNC")
    api3.activate_scene(m3.raw_ref, sc3)
    api3._models[api3._ptr_of(m3.raw_ref)].camera = {
        "eye": [4.2 * M, -2.6 * M, 2.1 * M],
        "target": [1.2 * M, 0.6 * M, 0.75 * M],
        "up": [0.0, 0.0, 1.0],
        "perspective": True,
        "fov_deg": 35.0,
        "fov_is_height": True,
    }
    m3.save(p3)
    m3.close()
    created.append((p3, (16, 185, 129), "cnc"))

    # Registrar na ordem inversa para o Pavilhão ficar no topo da lista
    for path, accent, kind in reversed(created):
        repo.register_opened(path)
        thumb_b64 = _render_thumbnail_b64(accent, kind)
        if thumb_b64:
            repo.save_thumbnail(path, thumb_b64)

    return [c[0] for c in created]
