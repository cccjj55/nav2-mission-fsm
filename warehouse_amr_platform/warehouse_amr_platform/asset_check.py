"""Asset checkup: read a robot description and report what will silently break a simulation.

Why this exists: an inertial block with a non-positive-definite inertia tensor loads fine in every
engine and produces plausible-looking motion that is physically wrong. The failure is silent, so it
has to be caught by a report rather than by eye.

Supports MJCF (``<inertial>``) and URDF (``<inertial><mass/><inertia .../></inertial>``). Mesh files
are counted and checked for existence; heavy mesh parsing is deliberately out of scope.
"""
from __future__ import annotations

import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np


@dataclass
class BodyReport:
    name: str
    mass: float | None
    inertia_eigs: list[float] = field(default_factory=list)
    condition: float | None = None
    problems: list[str] = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.problems


def _inertia_matrix(ixx: float, iyy: float, izz: float, ixy: float, ixz: float, iyz: float) -> np.ndarray:
    return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]], dtype=float)


def _local(tag: str) -> str:
    return tag.split('}')[-1]


def _check_body(name: str, mass: float | None, tensor: np.ndarray | None,
                mesh_refs: list[str], base_dir: str) -> BodyReport:
    rep = BodyReport(name=name, mass=mass)
    if mass is not None and mass <= 0:
        rep.problems.append(f'mass {mass:g} is not positive')
    if tensor is not None:
        if not np.allclose(tensor, tensor.T, atol=1e-12):
            rep.problems.append('inertia tensor is not symmetric')
        eigs = np.linalg.eigvalsh(tensor)
        rep.inertia_eigs = [round(float(x), 8) for x in eigs]
        if np.any(eigs <= 0):
            rep.problems.append(f'inertia not positive definite (min eigenvalue {eigs.min():.3e})')
        else:
            rep.condition = round(float(eigs.max() / eigs.min()), 2)
            if rep.condition > 1e3:
                rep.problems.append(f'inertia is badly conditioned ({rep.condition:g})')
        # triangle inequality is a physical requirement for principal moments
        a, b, c = sorted(float(x) for x in eigs)
        if a + b <= c * (1 - 1e-6):
            rep.problems.append('principal moments violate the triangle inequality')
    missing = [m for m in mesh_refs if not _mesh_exists(m, base_dir)]
    if missing:
        rep.problems.append(f'{len(missing)} mesh file(s) not found: {", ".join(missing[:3])}')
    return rep


_MESH_DIR = {'dir': ''}


def _mesh_exists(ref: str, base_dir: str) -> bool:
    if ref.startswith('package://'):
        return True  # ROS resolves these; cannot check without the package index
    if os.path.isabs(ref):
        return os.path.exists(ref)
    return os.path.exists(os.path.join(base_dir, ref)) or os.path.exists(
        os.path.join(_MESH_DIR['dir'] or base_dir, ref))


def check(path: str) -> dict:
    _MESH_DIR['dir'] = ''          # state must not leak between files
    tree = ET.parse(path)
    root = tree.getroot()
    base_dir = os.path.dirname(os.path.abspath(path))
    bodies: list[BodyReport] = []
    mesh_refs: list[str] = []

    # MJCF resolves bare mesh names against <compiler meshdir> (default: the XML's own directory)
    mesh_dir = base_dir
    for comp in root.iter():
        if _local(comp.tag) == 'compiler' and comp.get('meshdir'):
            mesh_dir = os.path.join(base_dir, comp.get('meshdir'))
    _MESH_DIR['dir'] = mesh_dir

    for elem in root.iter():
        tag = _local(elem.tag)
        if tag == 'mesh':
            f = elem.get('file') or elem.get('filename')
            if f:
                mesh_refs.append(f)

    # MJCF: <body><inertial diag=... /> or fullinertia; also <geom mass=.../>
    if _local(root.tag) == 'mujoco':
        for body in root.iter():
            if _local(body.tag) != 'body':
                continue
            name = body.get('name', f'body{len(bodies)}')
            tens = None
            mass = None
            for child in body:
                if _local(child.tag) != 'inertial':
                    continue
                mass = float(child.get('mass', '0'))
                diag_attr = child.get('diaginertia') or child.get('diag')
                if diag_attr:
                    d = [float(x) for x in diag_attr.split()]
                    tens = np.diag(d)
                elif child.get('fullinertia'):
                    v = [float(x) for x in child.get('fullinertia').split()]
                    tens = _inertia_matrix(*v)
                break
            if mass is None and not any(_local(c.tag) == 'inertial' for c in body):
                continue
            bodies.append(_check_body(name, mass, tens, [], base_dir))
    else:
        # URDF
        for link in root.iter():
            if _local(link.tag) != 'link':
                continue
            name = link.get('name', f'link{len(bodies)}')
            inertial = next((c for c in link if _local(c.tag) == 'inertial'), None)
            if inertial is None:
                bodies.append(BodyReport(name=name, mass=None, problems=['no <inertial> block']))
                continue
            mass_el = next((c for c in inertial if _local(c.tag) == 'mass'), None)
            inertia_el = next((c for c in inertial if _local(c.tag) == 'inertia'), None)
            mass = float(mass_el.get('value')) if mass_el is not None else None
            tens = None
            if inertia_el is not None:
                g = lambda k: float(inertia_el.get(k, '0'))
                tens = _inertia_matrix(g('ixx'), g('iyy'), g('izz'), g('ixy'), g('ixz'), g('iyz'))
            bodies.append(_check_body(name, mass, tens, [], base_dir))

    missing_meshes = [m for m in mesh_refs if not _mesh_exists(m, base_dir)]
    global_problems = [f'{len(missing_meshes)} mesh file(s) not found: {", ".join(missing_meshes[:3])}'] \
        if missing_meshes else []

    summary = {
        'file': os.path.basename(path),
        'format': 'mjcf' if _local(root.tag) == 'mujoco' else 'urdf',
        'bodies': len(bodies),
        'bodies_ok': sum(1 for b in bodies if b.ok),
        'meshes_referenced': len(mesh_refs),
        'meshes_missing': missing_meshes,
        'problems': [f'{b.name}: {p}' for b in bodies for p in b.problems] + global_problems,
    }
    return {'summary': summary, 'bodies': [b.__dict__ | {'ok': b.ok} for b in bodies]}


def to_markdown(report: dict) -> str:
    s = report['summary']
    lines = [
        f"### Asset check — `{s['file']}` ({s['format']})",
        '',
        f"- bodies: **{s['bodies']}** ({s['bodies_ok']} clean)",
        f"- meshes referenced: **{s['meshes_referenced']}**, missing: **{len(s['meshes_missing'])}**",
        '',
        '| body | mass (kg) | principal moments | condition | status |',
        '| --- | --- | --- | --- | --- |',
    ]
    for b in report['bodies']:
        eigs = ', '.join(f'{x:.4g}' for x in b['inertia_eigs']) or '—'
        cond = f"{b['condition']:g}" if b['condition'] else '—'
        mass = f"{b['mass']:g}" if b['mass'] is not None else '—'
        status = 'ok' if b['ok'] else '**' + '; '.join(b['problems']) + '**'
        lines.append(f"| {b['name']} | {mass} | {eigs} | {cond} | {status} |")
    if not s['problems']:
        lines += ['', 'All inertial blocks are physically valid.']
    return '\n'.join(lines)


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print('usage: python -m warehouse_amr_platform.asset_check <model.xml|model.urdf> [out.json]')
        return 2
    report = check(argv[1])
    md = to_markdown(report)
    print(md)
    if len(argv) > 2:
        with open(argv[2], 'w', encoding='utf-8') as fh:
            json.dump(report, fh, indent=2, ensure_ascii=False)
        print(f'\nwrote {argv[2]}')
    return 0 if not report['summary']['problems'] else 1


if __name__ == '__main__':
    raise SystemExit(main(sys.argv))
