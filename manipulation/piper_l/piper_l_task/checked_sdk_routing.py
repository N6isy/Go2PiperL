"""Forward a reviewed checked-SDK backend to no-contact and carry-held routes.

Loaded execution additionally requires independently verified carry-held evidence.
Protected-first-grasp reuses checked SDK waypoints for the validated descent while preserving contact guards.
"""

_NESTED_NO_CONTACT = frozenset((
    'run_d1_top_observation.py',
    'resume_cube_no_contact.py',
    'run_cube_finetune.py',
))


def forward_checked_sdk_flag(script, argv, enabled):
    if not enabled or '--sdk-checked-waypoints' in argv:
        return ()
    if script in _NESTED_NO_CONTACT:
        return ('--sdk-checked-waypoints',)
    if script == 'run_bench_home.py' and '--stage' in argv:
        index = argv.index('--stage') + 1
        if index < len(argv) and str(argv[index]) in ('tabletop-hover', 'protected-first-grasp', 'protected-carry-return'):
            # protected-carry-return will independently require task_mode=carry-held
            # and a checked loaded collision manifest before any motion.
            return ('--sdk-checked-waypoints',)
    return ()
