import ast
from pathlib import Path
from types import SimpleNamespace
import time
import numpy as np


def test_warmup_discards_results_before_camera_and_watchdog():
    source=(Path(__file__).resolve().parents[1]/'trash_collection_pipeline.py').read_text()
    tree=ast.parse(source)
    function=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='warm_up_perception')
    scope={'time':time,'np':np}
    exec(compile(ast.Module(body=[function],type_ignores=[]),'<warmup>','exec'),scope)
    frames=[]
    runtime=SimpleNamespace(segmenter=SimpleNamespace(predict=lambda frame:frames.append(frame) or ['fake_target']))
    assert scope['warm_up_perception'](runtime) is None
    assert len(frames)==2
    assert all(f.shape==(480,640,3) and not f.any() for f in frames)
    call=source.index('    warm_up_perception(runtime)')
    assert call<source.index('    supervisor = SafetySupervisor(')<source.index('        camera.start()')
