"""Regression for live RGB-D acquisition time vs slow inference time.

No CAN, robot SDK, camera HTTP or motion commands are executed.
"""
import pytest

from piper_l_task.d1_cube_task import D1CubeTask


class Runtime:
    def __init__(self, stamp=100., receipt=100.35, post_inference=116., target='yellow_cube'):
        self.stamp=stamp
        self.receipt=receipt
        self.post_inference=post_inference
        self.target=target
        self.records=0
    def now(self):
        return self.post_inference
    def observe(self, stage):
        self.records+=1
        return dict(
            sample=dict(camera_stamp_s=self.stamp,joints_rad=[0.]*6),
            report=dict(status='GEOMETRY_PROPOSAL_ONLY',
                        target_class=self.target,
                        actual_start_joints_rad=[0.]*6),
            capture_checked_at_time_s=self.receipt,
        )


def test_real_acquisition_is_valid_even_if_inference_finishes_16_seconds_later():
    rig=Runtime()
    obs=D1CubeTask(rig).observe('FINETUNE_GRASP')
    assert obs['sample']['camera_stamp_s']==100.


def test_capture_skew_is_still_checked_at_source():
    for receipt in [101., 99.8, float('nan')]:
        with pytest.raises(RuntimeError,match='new synchronized'):
            D1CubeTask(Runtime(receipt=receipt)).observe('FINETUNE_GRASP')


def test_legacy_runtime_without_receipt_keeps_bounded_age_guard():
    rig=Runtime(receipt=None)
    with pytest.raises(RuntimeError,match='new synchronized'):
        D1CubeTask(rig).observe('FINETUNE_GRASP')


def test_duplicate_camera_stamp_is_not_accepted():
    rig=Runtime()
    task=D1CubeTask(rig)
    task.observe('FINETUNE_GRASP')
    with pytest.raises(RuntimeError,match='new synchronized'):
        task.observe('FINETUNE_GRASP')


@pytest.mark.parametrize('target', ['bowl', 'zucchini'])
def test_non_matching_object_is_not_accepted(target):
    rig=Runtime(target=target)
    with pytest.raises(RuntimeError,match='new synchronized'):
        D1CubeTask(rig,target_class='yellow_cube').observe('FINETUNE_GRASP')


def test_report_joints_must_match_image_joints():
    rig=Runtime()
    original=rig.observe
    def invalid(stage):
        observation=original(stage)
        observation['report']['actual_start_joints_rad']=[0.,0.,0.,0.,0.,.1]
        return observation
    rig.observe=invalid
    with pytest.raises(RuntimeError,match='new synchronized'):
        D1CubeTask(rig).observe('FINETUNE_GRASP')
