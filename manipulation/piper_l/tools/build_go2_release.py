#!/usr/bin/env python3
"""Build a selective deployment archive; no robot I/O or dependency installation."""
import argparse,hashlib,io,json,tarfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1];REPO=ROOT.parents[1]

def files():
    result=set()
    for folder in ('piper_l_task','tools','config','vendor','docs','web'):
        for p in (ROOT/folder).rglob('*'):
            if not p.is_file()or '__pycache__'in p.parts or 'backup'in p.name or 'session_'in p.name:continue
            result.add(p)
    result.update(p for p in ROOT.iterdir()if p.is_file()and p.suffix in ('.py','.sh'))
    for folder in ('manipulation/runtime/perception_runtime_v1','vision/perception_runtime','vision/configs',
                   'manipulation/src/d1_manipulation/python'):
        result.update(p for p in (REPO/folder).rglob('*')if p.is_file()and '__pycache__'not in p.parts)
    for n in ('observe_target.yaml','perception_adapter.yaml'):
        result.add(REPO/'manipulation/src/d1_manipulation/config'/n)
    result.add(REPO/'vision/weights/best.pt')
    result.add(REPO/'integration/hardware/wifi/routing.json')
    result.add(REPO/'integration/hardware/wifi/routing_lease.py')
    # Preserve calibration evidence by its explicit content hashes; do not
    # copy all historical task outputs or reusable operator motion sessions.
    queue=[ROOT/'config/grasp_sensor_calibration.json'];seen=set()
    while queue:
        p=queue.pop()
        if p in seen:continue
        seen.add(p)
        try:d=json.loads(p.read_text())
        except (ValueError,UnicodeError):continue
        def walk(v):
            if isinstance(v,dict):
                for key,value in v.items():
                    if key in ('source_sha256','source_files_sha256')and isinstance(value,dict):
                        for name in value:
                            q=(ROOT/name).resolve()
                            if q.is_relative_to(REPO)and q.is_file():result.add(q);queue.append(q)
                    if key=='file'and isinstance(value,str)and 'sha256'in v:
                        q=(ROOT/value).resolve()
                        if q.is_relative_to(REPO)and q.is_file():result.add(q);queue.append(q)
                    walk(value)
            elif isinstance(v,list):
                for x in v:walk(x)
        walk(d)
    return sorted(result)

def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():raise FileExistsError(a.output)
    selected=files();manifest={str(p.relative_to(REPO)):hashlib.sha256(p.read_bytes()).hexdigest()for p in selected}
    a.output.parent.mkdir(parents=True,exist_ok=True)
    with tarfile.open(a.output,'w:gz')as tar:
        for path in selected:tar.add(path,arcname=str(path.relative_to(REPO)),recursive=False)
        payload=json.dumps(dict(schema_version=1,source_sha256=manifest,hardware_authority_inherited=False),indent=2).encode()
        info=tarfile.TarInfo('deployment_manifest.json');info.size=len(payload);tar.addfile(info,io.BytesIO(payload))
    print(json.dumps(dict(files=len(selected),archive_bytes=a.output.stat().st_size,sha256=hashlib.sha256(a.output.read_bytes()).hexdigest())))

if __name__=='__main__':main()
