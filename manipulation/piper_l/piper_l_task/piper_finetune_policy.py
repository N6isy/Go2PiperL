"""PiPER-L uses the same cumulative correction budget for all three objects."""

from .d1_perception import finetune_policy


def effective_finetune_policy(target):
    policy = dict(finetune_policy(target))
    shared = finetune_policy('yellow_cube')
    # Preserve the class-specific gain and maximum size of a single step.
    # The previously bound override JSON remains a record of the old budget.
    policy['max_total_m'] = shared['max_total_m']
    policy['max_corrections'] = shared['max_corrections']
    return policy
