import json
from piper_l_task.terminal_status import perception_problem,explain_failure,format_failure


def test_finetune_reports_current_support_failure_not_archived_pair(tmp_path):
    current=tmp_path/'finetune'/'round_0'/'reference'/'analysis'/'report.json'
    archived=tmp_path/'finetune'/'round_0_ground_normal_failed'/'reference'/'analysis'/'report.json'
    for path in (current,archived):
        path.parent.mkdir(parents=True)
        path.write_text(json.dumps(dict(status='BLOCKED_NO_EXECUTION',target_class='yellow_cube',
            reason='refined ground normal violates gravity constraint')))
    assert explain_failure(tmp_path,RuntimeError('worker'),'run_cube_finetune.py')['report']==str(current)
    current.unlink()
    issue=explain_failure(tmp_path,RuntimeError('FINETUNE ground-normal recapture did not obtain two new frames'),
                          'run_cube_finetune.py')
    assert issue['code']=='TASK_STEP_FAILED'
    assert 'did not obtain two new frames' in issue['cause']


def report(candidates=None,measured=None):
    return dict(target_class='zucchini',perception_policy=dict(stage='coarse',
        detector_confidence=.5,coarse_minimum_confidence=.7,
        attempts=[dict(raw_candidates=candidates or [],detections=measured or [])]),detections=[])


def test_empty_detection_does_not_claim_target_is_absent_from_camera():
    r=perception_problem(report())
    assert r['code']=='TARGET_NOT_DETECTED'
    assert '未输出' in r['cause'] and '0.50' in r['cause']


def test_collision_failure_names_phase_and_bodies(tmp_path):
    (tmp_path/'contact.collision.json').write_text(json.dumps(dict(stages=[dict(
        phase='close_on_cube',invalid_states=2,examples=[dict(contacts=[['grasp_cube','gripper_link1']])])])))
    result=explain_failure(tmp_path,ValueError('完整抓取路径未通过'))
    assert result['code']=='COLLISION_PATH_BLOCKED'
    assert 'close_on_cube' in result['cause'] and 'gripper_link1' in result['cause']


def test_diagnostic_keeps_first_input_candidate_when_last_input_was_empty():
    d=report([dict(class_name='zucchini',confidence=.62)])
    d['perception_policy']['attempts'].append(dict(raw_candidates=[],detections=[]))
    result=perception_problem(d)
    assert result['code']=='TARGET_CONFIDENCE_LOW'
    assert '0.620' in result['cause'] and '0.70' in result['cause']


def test_depth_failure_distinguished_from_missing_class():
    d=report([dict(class_name='zucchini',confidence=.9)],
        [dict(class_name='zucchini',confidence=.9,accepted=False,status='rejected',reject_reasons=['invalid_depth'])])
    assert perception_problem(d)['code']=='TARGET_DEPTH_REJECTED'


def test_nested_traceback_is_hidden_in_terminal_and_report_is_linked(tmp_path):
    path=tmp_path/'top_observe/coarse_hint/analysis';path.mkdir(parents=True)
    d=report();d.update(status='BLOCKED_NO_EXECUTION',reason='D1 coarse observation found no eligible zucchini')
    (path/'report.json').write_text(json.dumps(d))
    r=explain_failure(tmp_path,RuntimeError('Traceback\nCalledProcessError: nested wrapper'),
        'run_d1_top_observation.py',tmp_path/'06.log')
    shown=format_failure(r)
    assert '[任务停止] 粗定位｜目标：西葫芦' in shown
    assert 'Traceback' not in shown and 'CalledProcessError' not in shown
    assert '现场图像' in shown and '详细日志' in shown


def test_camera_and_controller_failures_stay_distinct(tmp_path):
    r=explain_failure(tmp_path,RuntimeError('8766 Connection refused'),'collect_hand_eye_sample.py')
    assert r['code']=='CAMERA_UNAVAILABLE'
    r=explain_failure(tmp_path,RuntimeError('TrackingDeviation: incremental disagreement\nCalledProcessError'), 'run_bench_home.py')
    assert r['cause']=='incremental disagreement'

def test_complete_log_recovers_original_keyerror_outside_wrapper_tail(tmp_path):
    path=tmp_path/'stage.log'
    path.write_text("Traceback\nKeyError: 'top_corners_base_m'\n"+'wrapper\n'*2000)
    r=explain_failure(tmp_path,RuntimeError('run_d1_top_observation.py exit1'),'run_d1_top_observation.py',path)
    assert r['code']=='RENDER_CLASS_SCHEMA_ERROR'
    assert '方块专用' in r['cause']


def test_nested_return_failure_shows_root_geometry_error(tmp_path):
    error=RuntimeError('RuntimeError: empty return planning failed: Traceback\nValueError: bounded empty-return object envelope required')
    info=explain_failure(tmp_path,error,'run_return_ready_planning.py')
    assert info['cause']=='bounded empty-return object envelope required'


def test_mixed_depth_and_confidence_rejection_does_not_blame_optical_distance():
    d=report([dict(class_name='zucchini',confidence=.815),dict(class_name='zucchini',confidence=.509)],
        [dict(class_name='zucchini',confidence=.815,accepted=False,status='rejected',reject_reasons=['size_out_of_range']),
         dict(class_name='zucchini',confidence=.509,accepted=True,status='depth_verified',reject_reasons=[])])
    r=perception_problem(d)
    assert r['code']=='TARGET_CANDIDATES_REJECTED'
    assert 'size_out_of_range' in r['cause'] and '0.509' in r['cause']
    assert '光轴距离' not in r['cause']


def test_wrong_class_detection_is_reported_without_relabelling_it():
    d=report();d['target_class']='bowl'
    d['perception_policy']['attempts'][0]['raw_candidates']=[dict(class_name='zucchini',confidence=.754)]
    r=perception_problem(d)
    assert r['code']=='TARGET_CLASS_MISMATCH'
    assert '西葫芦 0.754' in r['cause'] and '碗' in r['cause']


def test_encoder_timeout_identifies_joint_target_and_actual_from_logged_evidence(tmp_path):
    log=tmp_path/'motion.log';rows=[dict(phase='STREAM_ENCODER_PROGRESS_TIMEOUT',data=dict(
        target_deg=[0,0,0,0,89.2397,0],inferred_deg=[0,0,0,0,88.995,0])),
        dict(phase='FAILED_NO_AUTOMATIC_RETRY',data="TrackingDeviation('stream has no encoder progress')")]
    log.write_text('\n'.join(json.dumps(r)for r in rows))
    r=explain_failure(tmp_path,RuntimeError('wrapper failure'),'run_d1_top_observation.py',log)
    assert r['code']=='EXECUTION_PROGRESS_STALLED'
    assert 'J5' in r['cause'] and '89.240' in r['cause'] and '88.995' in r['cause']


def test_damping_after_arrival_or_speed_fault_is_not_reported_as_safe_hold(tmp_path):
    log=tmp_path/'motion.log'
    log.write_text('\n'.join(json.dumps(r)for r in [
        dict(phase='FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED',data={}),
        dict(phase='FAILED_NO_AUTOMATIC_RETRY',data="TimeoutError('trajectory_stream timeout; no retry')")]))
    info=explain_failure(tmp_path,RuntimeError('wrapper'),'run_d1_top_observation.py',log)
    assert info['code']=='MOTION_FAULT_DAMPING_STOP'
    assert '保持未验证' in info['cause'] and '撤去保持力' in info['cause']


def test_calibrated_depth_rejection_does_not_claim_recognition_failed(tmp_path):
    path=tmp_path/'reference/analysis';path.mkdir(parents=True)
    (path/'report.json').write_text(json.dumps(dict(status='BLOCKED_NO_EXECUTION',target_class='yellow_cube',
        reason='cube has no verified depth inside calibration interval',depth_domain_diagnostic=dict(
            valid_raw_depth_m=[.209,.269],target_raw_depth_quantiles_m=[.195,.202,.210]))))
    info=explain_failure(tmp_path,RuntimeError('wrapper'),'run_cube_finetune.py')
    assert info['code']=='TARGET_DEPTH_DOMAIN_REJECTED'
    assert '已识别' in info['cause'] and '195/202/210' in info['cause']


def test_support_shortage_is_distinguished_from_target_classification(tmp_path):
    path=tmp_path/'reference/analysis';path.mkdir(parents=True)
    (path/'report.json').write_text(json.dumps(dict(status='BLOCKED_NO_EXECUTION',target_class='yellow_cube',
        reason='insufficient visible support-surface depth')))
    info=explain_failure(tmp_path,RuntimeError('wrapper'),'run_cube_finetune.py')
    assert info['code']=='SUPPORT_DEPTH_INSUFFICIENT'
    assert '支撑面' in info['cause'] and '背景误识别' not in info['action']


def test_go2_static_scene_collision_is_explained_from_nested_plan_not_argv(tmp_path):
    from piper_l_task.terminal_status import explain_failure
    import json
    log=tmp_path/'07_run_d1_top_observation.log'
    log.write_text('{"argv":["/usr/bin/python3","run_d1_top_observation.py"]}\nCalledProcessError')
    nested=tmp_path/'top_observe'/'coarse_hint'
    nested.mkdir(parents=True)
    plan=nested/'top_view_plan.json'
    reason="planned start collides; no implicit start-state jiggle: [('no_contact_cube_envelope', 'go2_stationary_body_envelope')]"
    plan.write_text(json.dumps(dict(status='NO_TOP_OBSERVATION_PLAN',attempts=[dict(success=False,reason=reason) for _ in range(20)])))
    result=explain_failure(tmp_path,RuntimeError('wrapper'), 'run_d1_top_observation.py',log)
    assert result['code']=='TOP_OBSERVATION_START_COLLISION'
    assert '20个候选' in result['cause']
    assert 'argv' not in result['cause']
    assert result['report']==str(plan)
