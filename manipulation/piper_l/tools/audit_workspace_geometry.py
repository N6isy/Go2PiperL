#!/usr/bin/env python3
"""Replay fixed-board captures with frozen calibration; no camera/CAN/SDK I/O.

No failed audit can produce a candidate profile. Passing coverage still needs
live depth agreement and the existing robot/path/feedback execution checks.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT))
from piper_l_task.workspace_geometry import evaluate_file
from piper_l_task.model import PiperLModel


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--batch', required=True, type=Path, help='unmoved-board workpose batch with acquisition/start')
    p.add_argument('--base-profile', type=Path, default=ROOT/'config/desktop_workcell_table_profile.json')
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--candidate-profile', type=Path, help='write only if independent cross-pose audit passes')
    p.add_argument('--physical-reference', type=Path, help='independent base/board survey, never inferred from the camera or FK')
    a = p.parse_args(argv); out = a.output.resolve(); out.relative_to(ROOT)
    if out.exists(): raise FileExistsError(out)
    if a.candidate_profile and a.candidate_profile.exists(): raise FileExistsError(a.candidate_profile)
    batch = a.batch.resolve(); batch.relative_to(ROOT)
    base = a.base_profile.resolve(); base.relative_to(ROOT)
    samples = [dict(role='anchor', file=str((batch/'acquisition/start/sample.json').relative_to(ROOT)))]
    samples += [dict(role='validation', file=str(f.relative_to(ROOT)))
                for f in sorted((batch/'acquisition').glob('pose_*_sample/sample.json'))]
    model = PiperLModel(flange_from_tcp=json.loads((ROOT/'config/tcp_nominal_stock.json').read_text())['flange_from_tcp'])
    sources = [base, ROOT/'config/tcp_nominal_stock.json', model.urdf,
               ROOT/'piper_l_task/workspace_geometry.py', Path(__file__).resolve()]
    if a.physical_reference:
        physical=a.physical_reference.resolve(); physical.relative_to(ROOT); sources.append(physical)
        for name in json.loads(physical.read_text())['source_sha256']:
            f=(ROOT/name).resolve();f.relative_to(ROOT);sources.append(f)
    for item in samples:
        f = ROOT/item['file']; sources += [f, f.parent/'camera_metadata.json']
    manifest = dict(kind='FROZEN_WORKSPACE_GEOMETRY_EVIDENCE', schema_version=1,
        base_profile=str(base.relative_to(ROOT)), samples=samples,
        physical_reference=str(physical.relative_to(ROOT)) if a.physical_reference else None,
        source_sha256={str(f.relative_to(ROOT)):hashlib.sha256(f.read_bytes()).hexdigest() for f in sources})
    out.parent.mkdir(parents=True, exist_ok=True)
    evidence = out.with_suffix('.evidence.json')
    with evidence.open('x') as f: json.dump(manifest, f, indent=2)
    report, profile = evaluate_file(evidence, ROOT)
    with out.open('x') as f: json.dump(report, f, indent=2)
    if a.candidate_profile and report['status'] == 'VALIDATED_MEASURED_COVERAGE':
        profile['workspace_geometry_evidence'] = dict(file=str(evidence.relative_to(ROOT)),
            sha256=hashlib.sha256(evidence.read_bytes()).hexdigest())
        profile['source_sha256'][str(evidence.relative_to(ROOT))] = hashlib.sha256(evidence.read_bytes()).hexdigest()
        target=a.candidate_profile.resolve(); target.relative_to(ROOT)
        with target.open('x') as f: json.dump(profile, f, indent=2)
    print(json.dumps(dict(status=report['status'], reasons=report['reasons'],
        max_corner_error_mm=1000*max(x['max_corner_error_m'] for x in report['metrics']),
        max_rotation_error_deg=max(x['rotation_error_deg'] for x in report['metrics']),
        report=str(out), hardware_control_sent=False), ensure_ascii=False))
    return 0 if report['status'] == 'VALIDATED_MEASURED_COVERAGE' else 2


if __name__ == '__main__': raise SystemExit(main())
