"""Operator-facing stage names and failure summaries; no hardware operations."""
import json
import re
from pathlib import Path

OBJECTS={'yellow_cube':'黄色方块','bowl':'碗','zucchini':'西葫芦'}
STEPS={
 'prepare_sdk_native_task.py':'生成SDK原生运动候选（离线，不执行）',
 'prepare_sdk_native_short.py':'绑定原生关节短测目标（不执行）',
 'collect_hand_eye_sample.py':'采集相机与关节状态',
 'run_empty_gripper_test.py':'初始化空载夹爪',
 'run_calibration_collision_check.py':'检查运动路径碰撞',
 'run_bench_home.py':'执行机械臂动作与反馈监控',
 'run_d1_top_observation.py':'粗定位并移动到细观察位置',
 'prepare_side_observation.py':'规划目标侧粗观察（不要求预先识别物体）',
 'run_side_observation_planning.py':'规划对应侧首次俯视观察（不依赖平视识别）',
 'run_cube_finetune.py':'视觉精定位与微调',
 'plan_full_grasp_offline.py':'规划抓取轨迹',
 'run_full_grasp_collision_screening.py':'检查抓取与携物碰撞',
 'run_carry_return_planning.py':'规划携物收回与原位返回',
 'capture_grasp_ready.py':'核验抓取前保持状态',
 'check_payload_follow.py':'核验物体随动',
 'prepare_carry_return_design.py':'生成携物任务',
 'recover_home.py':'恢复初始准备姿态',
 'universal_recover_zero.py':'通用防碰撞恢复至正向零位与准备开度',
 'run_calibration_viewer.py':'相机服务（保持运行）',
 'run_grasp_monitor.py':'任务与深度监视器（保持运行）',
 'prepare_return_ready_scene.py':'检查空载返回条件',
 'run_return_ready_planning.py':'规划返回初始准备姿态',
}


def perception_problem(report):
    policy=report.get('perception_policy',{});target=report.get('target_class','')
    name=OBJECTS.get(target,target);stage='粗定位' if policy.get('stage')=='coarse' else '精定位'
    attempts=policy.get('attempts',[])
    candidates=[x for a in attempts for x in a.get('raw_candidates',[]) if x.get('class_name')==target]
    measured=[x for a in attempts for x in a.get('detections',[]) if x.get('class_name')==target]
    # Older reports did not retain each inference input; keep their evidence.
    if not candidates:candidates=[x for x in report.get('detections',[]) if x.get('class_name')==target]
    if not measured:measured=[x for x in report.get('detections',[]) if x.get('class_name')==target]
    limit=policy.get('coarse_minimum_confidence',.7)
    if not candidates:
        code='TARGET_NOT_DETECTED'
        cause=f'模型未输出{name}候选（模型检测门槛{policy.get("detector_confidence",.5):.2f}）'
        action='查看保存图和实时画面，确认目标完整入镜；检查遮挡、反光与光照。'
        others=[x for attempt in attempts for x in attempt.get('raw_candidates',[]) if x.get('class_name')!=target]
        if others:
            labels='、'.join(f'{OBJECTS.get(x["class_name"],x["class_name"])} {float(x["confidence"]):.3f}'for x in others)
            code='TARGET_CLASS_MISMATCH';cause+=f'；当前模型候选为：{labels}'
            action='核对保存图中的真实物体以及模型和推理配置；不把其他类别当作本次目标继续抓取。'
    else:
        best=max(float(x['confidence']) for x in candidates)
        if policy.get('stage')=='coarse' and best<limit:
            code='TARGET_CONFIDENCE_LOW';cause=f'{name}最高置信度{best:.3f}，低于D1粗定位门槛{limit:.2f}'
            action='目标已被模型识别，但可信度不足；检查画面质量，不会降低门槛后自动运动。'
        elif all(x.get('clipped_by_input') for x in candidates):
            code='TARGET_CLIPPED';cause=f'{name}掩膜被图像输入边界截断'
            action='让目标完整入镜后重新采集。'
        elif measured and not any(x.get('accepted') and x.get('status')=='depth_verified' for x in measured):
            reasons=sorted({str(v) for x in measured for v in x.get('reject_reasons',[])})
            code='TARGET_DEPTH_REJECTED';cause=f'{name}已识别，深度或尺寸检查未通过'+('：'+', '.join(reasons) if reasons else '')
            action='检查目标表面深度、反光和遮挡；查看分析报告中的拒绝原因。'
        elif policy.get('stage')=='coarse' and measured and not any(
            x.get('accepted') and x.get('status')=='depth_verified' and float(x.get('confidence',0))>=limit for x in measured):
            details=[]
            for x in measured:
                reasons=list(x.get('reject_reasons',[]))
                confidence=float(x.get('confidence',0))
                if confidence<limit:reasons.append(f'置信度低于{limit:.2f}')
                if not x.get('accepted') and not reasons:reasons.append('深度/尺寸未通过')
                details.append(f'{confidence:.3f}：'+', '.join(reasons))
            code='TARGET_CANDIDATES_REJECTED';cause=f'{name}候选分别未通过：'+'；'.join(details)
            action='查看检测框是否落在真实目标上；候选可能是背景误识别，不能据此认定只是光轴距离问题。'
        else:
            code='TARGET_ASSOCIATION_REJECTED';cause=f'{name}候选未通过D1目标筛选（光轴距离等条件）'
            action='查看分析报告及图像中的目标位置，不使用旧坐标继续。'
    return dict(code=code,stage=stage,target=name,cause=cause,action=action)


def explain_failure(folder,error,script='',log=None):
    folder=Path(folder);detail=str(error)
    # The wrapper tail may contain only nested CalledProcessError messages.
    # Read the complete recorded stage log to retain the original exception.
    if log is not None and Path(log).is_file():detail=Path(log).read_text(errors='replace')
    if isinstance(error,KeyboardInterrupt):
        return dict(code='OPERATOR_STOP',stage='用户中止',cause='已收到Ctrl+C',
            action='等待停止处理结束，确认现场状态后再操作。')
    # Resolve a nested MoveIt result before the outer traceback/argv wrapper.
    # The original console surfaced its JSON argv as the error even though
    # attempts[] recorded a precise collision pair for every candidate.
    if script=='run_d1_top_observation.py':
        from collections import Counter
        for path in sorted(folder.rglob('top_view_plan.json'),reverse=True):
            try:plan=json.loads(path.read_text())
            except (ValueError,OSError):continue
            if plan.get('status')!='NO_TOP_OBSERVATION_PLAN':continue
            reasons=Counter(str(a.get('reason','unknown')) for a in plan.get('attempts',[]) if not a.get('success'))
            if not reasons:continue
            main,count=reasons.most_common(1)[0]
            fixed_pair='no_contact_cube_envelope' in main and 'go2_stationary_body_envelope' in main
            return dict(code='TOP_OBSERVATION_START_COLLISION' if fixed_pair else 'TOP_OBSERVATION_PLAN_FAILED',
                stage='二次俯视观察规划',
                cause=f'{sum(reasons.values())}个候选均失败，最常见原因（{count}次）：{main}',
                action=('静止目标包络与Go2机身保守包络重叠；只允许该固定物体对的碰撞例外，活动关节与所有障碍仍必须检查。'
                        if fixed_pair else '读取规划记录中的各候选失败原因，不放宽真实运动碰撞条件。'),
                report=str(path),log=str(log or ''))
    if '路径未通过' in detail:
        for path in folder.glob('*.collision.json'):
            try:report=json.loads(path.read_text())
            except (ValueError,OSError):continue
            bad=[s for s in report.get('stages',[]) if s.get('invalid_states',0)]
            if not bad:continue
            parts=[]
            for stage in bad:
                pairs=sorted({' ↔ '.join(pair) for example in stage.get('examples',[])
                              for pair in example.get('contacts',[])})
                parts.append(stage['phase']+'：'+str(stage['invalid_states'])+'个无效状态'+
                             ('（'+'；'.join(pairs)+'）' if pairs else ''))
            return dict(code='COLLISION_PATH_BLOCKED',stage='抓取路径碰撞检查',cause='；'.join(parts),
                action='保持当前位置；检查报告中的接触部位和操作阶段，未通过不下降或闭爪。',report=str(path))
    if script in ('run_d1_top_observation.py','run_cube_finetune.py','analyze_tabletop.py'):
        for path in sorted(folder.rglob('analysis/report.json'),key=lambda p:p.stat().st_mtime,reverse=True):
            # Failed pairs are kept for replay. Once replaced, they are no
            # longer the current failure, even if a later capture has no report.
            if script=='run_cube_finetune.py' and path.parents[2].name.endswith('_ground_normal_failed'):
                continue
            try:report=json.loads(path.read_text())
            except (ValueError,OSError):continue
            if report.get('status')=='BLOCKED_NO_EXECUTION' and 'observation found no eligible' in report.get('reason',''):
                answer=perception_problem(report)
                answer.update(image=str(path.parent/'detections.jpg'),report=str(path),log=str(log or ''))
                return answer
            if report.get('status')=='BLOCKED_NO_EXECUTION' and report.get('reason'):
                reason=report['reason'];target=OBJECTS.get(report.get('target_class'),report.get('target_class',''))
                cause=reason
                if reason=='refined ground normal violates gravity constraint':
                    return dict(code='SUPPORT_NORMAL_REJECTED',stage='支撑面法向核验',target=target,
                        cause='当前深度拟合的支撑面法向超出已验证范围，不能确认下降方向',
                        action='保留当前姿态，查看本轮深度数据和桌面取样区域；若新帧仍超限，核对该位置的观测几何。',
                        image=str(path.parent/'detections.jpg'),report=str(path),log=str(log or ''))
                if 'insufficient' in reason and any(s in reason for s in (
                    'support-surface depth','support plane','factory-depth orientation support')):
                    return dict(code='SUPPORT_DEPTH_INSUFFICIENT',stage='支撑面测距核验',target=target,
                        cause='目标已进入定位流程，但当前支撑面的有效深度样本不足，尚不能确认安全下降高度',
                        action='检查当前帧支撑面取样及深度有效范围；不能把缺少桌面深度误认为目标未识别，也不能沿用历史高度下降。',
                        image=str(path.parent/'detections.jpg'),report=str(path),log=str(log or ''))
                if report.get('depth_domain_diagnostic'):
                    measured=report['depth_domain_diagnostic'];lo,hi=measured['valid_raw_depth_m']
                    observed=measured.get('target_raw_depth_quantiles_m')
                    cause=f'方块已识别，但目标深度未通过核验；已验证原始深度范围{lo*1000:.0f}～{hi*1000:.0f}mm'
                    if observed:cause+=f'，目标原始深度P10/P50/P90为{observed[0]*1000:.0f}/{observed[1]*1000:.0f}/{observed[2]*1000:.0f}mm'
                    return dict(code='TARGET_DEPTH_DOMAIN_REJECTED',stage='精观察测距范围核验',target=target,cause=cause,
                        action='重新规划有效测距范围内的细观察位并重新采集；不能用图像轮廓代替目标深度继续下降。',
                        image=str(path.parent/'detections.jpg'),report=str(path),log=str(log or ''))
                if reason=='bowl circle/model dimension mismatch':
                    cause='碗口圆拟合尺寸或轮廓支持率与已知实物不符'
                    measured=report.get('geometry_failure',{})
                    if measured.get('measurement')=='bowl_rim_circle':
                        cause+=f'：拟合半径{1000*measured["radius_m"]:.1f}mm，轮廓支持率{measured["circle_support"]:.3f}'
                return dict(code='TARGET_GEOMETRY_REJECTED',stage='视觉几何核验',target=target,cause=cause,
                    action='检查检测掩膜是否覆盖真实目标；背景误识别不能用于抓取，不放宽尺寸检查继续下降。',
                    image=str(path.parent/'detections.jpg'),report=str(path),log=str(log or ''))
    if '8766' in detail and any(s in detail for s in ('Connection refused','腕相机服务不可用','URLError')):
        return dict(code='CAMERA_UNAVAILABLE',stage='相机采图',cause='腕相机服务不可用，未取得新图像',
            action='另开终端运行 bash run_desktop.sh camera，确认8766页面有实时画面。',log=str(log or ''))
    if script=='run_empty_gripper_test.py':
        for line in reversed(detail.splitlines()):
            marker='FAILED_ARM_HOLD_NOT_CHANGED '
            if not line.startswith(marker):continue
            try:reason=json.loads(line[len(marker):])
            except ValueError:continue
            if isinstance(reason,str):
                return dict(code='GRIPPER_PREPARATION_FAILED',stage='初始化空载夹爪',
                    cause=reason,action='检查夹爪、机械臂保持状态和详细日志。',log=str(log or ''))
    faults=[];progress=[]
    for line in detail.splitlines():
        try:row=json.loads(line)
        except (ValueError,TypeError):continue
        if isinstance(row,dict) and row.get('phase')=='FAILED_NO_AUTOMATIC_RETRY':faults.append(str(row.get('data')))
        if isinstance(row,dict) and row.get('phase')=='STREAM_ENCODER_PROGRESS_TIMEOUT':progress.append(row.get('data',{}))
    if faults:
        raw=faults[-1]
        if 'control heartbeat timeout' in raw:
            return dict(code='CONTROL_LOOP_HEARTBEAT_TIMEOUT',stage='控制程序心跳监控',
                cause='执行线程超过允许时间未更新心跳；这不等于机械臂CAN反馈中断',
                action='核对超时前是否发送运动及是否进入耗时文件校验、日志写入或计算；夹持状态下不要重新运行空载初始化。',
                log=str(log or ''))
        if ('FAULT_STOP_CALL_RETURNED_PHYSICAL_STOP_UNVERIFIED' in detail
            and any(x in raw for x in ('ReportedSpeedLimitExceeded','trajectory_stream timeout','stream trajectory deadline'))):
            return dict(code='MOTION_FAULT_DAMPING_STOP',stage='运动或保持核验失败后阻尼停止',
                cause=raw+'；位置保持未验证，程序已调用可能撤去保持力的阻尼停止，不能视为保持成功',
                action='停止重试抓取和自动恢复；若有异响或下坠，先可靠机械承托，检查原始位置、速度、电流及停止记录。',
                log=str(log or ''))
        cause=('速度反馈核验未通过' if 'ReportedSpeedLimitExceeded' in raw else
               '关节位置或轨迹跟踪核验未通过' if 'TrackingDeviation' in raw else '执行监控报告异常')
        if 'stream has no encoder progress' in raw and progress:
            d=progress[-1];target=d.get('target_deg',[]);actual=d.get('inferred_deg',[])
            if len(target)==len(actual)==6 and all(isinstance(v,(int,float)) for v in target+actual):
                axis=max(range(6),key=lambda i:abs(target[i]-actual[i]))
                cause=f'运动跟随停滞：J{axis+1}目标{target[axis]:.3f}°，反馈估计{actual[axis]:.3f}°，偏差{abs(target[axis]-actual[axis]):.3f}°；3秒内无足够电机进展'
                return dict(code='EXECUTION_PROGRESS_STALLED',stage='机械臂执行监控',cause=cause,
                    action='保持当前状态，核对目标关节余量和原始反馈；不增大到位容差或自动重试。',log=str(log or ''))
        return dict(code='EXECUTION_MONITOR_FAILED',stage='机械臂执行监控',cause=cause+'：'+raw,
            action='检查停止后的现场状态及反馈日志，不自动复位重试。',log=str(log or ''))
    if "KeyError: 'top_corners_base_m'" in detail and '警告：规划图生成失败' not in detail:
        return dict(code='RENDER_CLASS_SCHEMA_ERROR',stage='生成规划图',
            cause='绘图脚本读取了方块专用顶点字段，当前物体没有该字段',
            action='修复三类物体绘图兼容性；此错误不代表识别或碰撞检查失败。',log=str(log or ''))
    matches=re.findall(r'(?:RuntimeError|ValueError|KeyError|FileNotFoundError|ModuleNotFoundError|TimeoutError|ReportedSpeedLimitExceeded|TrackingDeviation): ([^\n]+)',detail)
    cause=matches[-1] if matches else detail.splitlines()[0] if detail else '未知错误'
    return dict(code='TASK_STEP_FAILED',stage=STEPS.get(script,script) or '任务执行',cause=cause,
        action='保留现场状态并检查日志；不要反复复位或重放旧轨迹。',log=str(log or ''))


def format_failure(info):
    lines=[f'[任务停止] {info["stage"]}'+('｜目标：'+info['target'] if info.get('target') else ''),
           '原因：'+info['cause'],'处理：'+info['action']]
    for key,label in (('image','现场图像'),('report','分析报告'),('log','详细日志')):
        if info.get(key):lines.append(label+'：'+info[key])
    return '\n'.join(lines)
