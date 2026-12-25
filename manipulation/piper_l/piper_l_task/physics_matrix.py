"""Visible finite 18-attempt version of the same six-order physics regression."""
from contextlib import nullcontext
from itertools import permutations
import json

import mujoco

from .physics_model import ROOT, build_physics_model, config, initialize
from .physics_demo import PhysicsTask


def discovery_orders():
    return tuple(permutations(('yellow_cube', 'zucchini', 'bowl')))


def run(*, headless=False, show_collisions=False):
    settings = config()
    model = build_physics_model(settings, show_collisions)
    data = initialize(model, settings)
    context = nullcontext(None)
    if not headless:
        from mujoco import viewer
        context = viewer.launch_passive(model, data)
    reports = []
    output = ROOT/'output/physics_18_attempts.json'
    output.parent.mkdir(exist_ok=True)

    def save(status, error=None):
        passed = sum(r['physical_lift_verified'] and r['object_in_bin'] for r in reports)
        report = {'status': status, 'expected_attempts': 18, 'finished_attempts': len(reports),
                  'passed_attempts': passed, 'physics_simulation': True,
                  'fixed_go2_down': True, 'used_ground_truth_target': True,
                  'mount_is_measured': False, 'reports': reports}
        if error is not None: report['error'] = error
        output.write_text(json.dumps(report, indent=2)+'\n')
        return passed

    save('starting')
    try:
        with context as window:
            if window is not None:
                window.cam.lookat[:] = [.10, 0, .30]
                window.cam.distance = 1.65
                window.cam.azimuth, window.cam.elevation = 135., -25.
                window.opt.geomgroup[3] = int(show_collisions)
                window.opt.geomgroup[4] = int(show_collisions)
            for group_index, names in enumerate(discovery_orders(), 1):
                if group_index > 1:
                    print('EXPLICIT SCENE RESET BETWEEN GROUPS', flush=True)
                    mujoco.mj_resetData(model, data)
                    fresh = initialize(model, settings)
                    data.qpos[:], data.qvel[:], data.ctrl[:] = fresh.qpos, fresh.qvel, fresh.ctrl
                    mujoco.mj_forward(model, data)
                task = PhysicsTask(model, data, settings, window)
                task.progress = f'GROUP {group_index}/6 | finished {len(reports)}/18'
                task.announce('group settling: '+' -> '.join(names))
                task.step(1., not headless)
                for name in names:
                    task.progress = f'GROUP {group_index}/6 | ATTEMPT {len(reports)+1}/18 | {name}'
                    result = task.cycle(name, not headless)
                    result.update(group=group_index, attempt=len(reports)+1)
                    reports.append(result)
                    passed = save('running')
                    print(f'PHYSICAL MATRIX: finished={len(reports)}/18 passed={passed}/18 class={name}', flush=True)
                    task.announce(f'RESULT: lift={result["physical_lift_verified"]}, bin={result["object_in_bin"]}')
                    task.step(1., not headless)
                task.step(2., not headless)
            passed = sum(r['physical_lift_verified'] and r['object_in_bin'] for r in reports)
            save('completed' if passed == 18 else 'completed_with_failures')
            task.progress = f'FINISHED {len(reports)}/18 | PASSED {passed}/18'
            task.announce('Simulation only. Close window to exit.')
            if not headless:
                while window.is_running():task.step(.02, True)
            return 0 if passed == 18 else 1
    except KeyboardInterrupt:
        if len(reports) < 18:save('interrupted')
        return 130 if len(reports) < 18 else 0
    except Exception as exc:
        save('faulted', str(exc))
        print('PHYSICAL MATRIX STOPPED:', exc, flush=True)
        return 1
