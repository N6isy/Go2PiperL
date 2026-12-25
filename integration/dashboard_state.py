"""Chinese operator-facing labels and clocks, separate from robot control."""
from datetime import datetime
import math

NAMES = {
    'yellow_cube': '黄色立方体',
    'zucchini': '西葫芦',
    'bowl': '碗',
    'yellow_basket': '黄色篮子',
    'crumpled paper ball': '废纸团',
    'crumpled_paper_ball': '废纸团',
    'paper ball': '纸团',
    'plastic bottle': '塑料瓶',
    'paper cup': '纸杯',
    'banana': '香蕉',
    'banana peel': '香蕉皮',
    'can': '易拉罐',
    'soda can': '易拉罐',
    'box': '纸盒',
    'cup': '杯子',
    'bottle': '瓶子',
    'open_target': '当前锁定目标',
}
ARM = {0: '正在初始化', 1: '已收拢，等待任务', 2: '已收拢到携带姿态', 3: '正在尝试抓取',
       4: '正在投放', 5: '正在安全收回', 6: '正在恢复携带姿态', 7: '故障，任务已停止'}
PHASE = {'ENSURE_STOWED': '确认机械臂已收拢', 'PLAN_OBSERVE': '调整观察姿态',
         'MOVE_OBSERVE': '移动到观察位置', 'CLASSIFY_TARGET': '腕部相机辨认物体',
         'PREPARE_GRASP': '计算抓取姿态', 'ESTIMATE_POSE': '估计物体位置',
         'MOVE_PREGRASP': '伸向物体上方', 'FINETUNE_GRASP': '微调抓取位置',
         'DESCEND': '向物体下降', 'GRASP': '闭爪抓取', 'LIFT': '抬起物体',
         'GRASP_AND_CARRY': '收拢并确认是否抓住', 'CARRY': '收拢到携带姿态'}
VISUAL = {'search': '寻找目标物体', 'align': '对准目标物体', 'approach': '靠近目标',
          'reacquire': '重新寻找目标', 'yaw_search': '原地左右寻找篮子',
          'turn': '原地对准篮子', 'turn_reacquire': '按篮子边缘修正方向',
          'approach_partial': '根据篮子前沿慢速靠近', 'reverse_reacquire': '受限后退调整距离或恢复视野',
          'confirm': '确认已到停靠位置', 'aligned': '已停靠，准备投放', 'hold': '停车等待有效画面'}


def timestamp(value, fallback):
    try:
        return datetime.fromisoformat(value).timestamp()
    except (TypeError, ValueError):
        return fallback


def human_view(status, now):
    mission = status.get('mission') or {}
    arm = status.get('arm') or {}
    piper = status.get('piper_arm') or {}
    perception = status.get('perception') or {}
    completed = mission.get('completed', [])
    stopped = mission.get('status') in ('stopped', 'complete')
    end = timestamp(mission.get('finished_at'), mission.get('_mtime', now)) if stopped else now
    start = timestamp(mission.get('started_at'), end)
    cycle = timestamp(mission.get('cycle_started_at'), timestamp(mission.get('stage_started_at'), start))
    phase = status.get('task_phase') or {}
    phase_code = (phase.get('stage') if phase.get('mission_started_at') == mission.get('started_at')
                  and mission.get('started_at') else None)
    if (mission.get('status') == 'discover'
            or ('cycle_started_at' in phase and
                phase['cycle_started_at'] != mission.get('cycle_started_at'))):
        phase_code = None  # Previous cycle's placement is not this cycle's phase.
    phase_labels = {
        'pickup': ('寻找与模拟拾取', '视觉寻找当前目标，靠近后执行空载拾取演示。'),
        'return': ('返篮 · 地图导航', '机械臂保持贴背收拢；沿全向直行路线返回篮前，发现篮子即可交接视觉。'),
        'align': ('对齐 · 视觉停靠', '按篮子边缘摆正；近处覆盖画面中央后直行，以 0.30 m 前沿深度停车。'),
        'place': ('放置 · 前伸演示', 'Go2 保持停稳，机械臂向前伸出并收回；固定腕空载模式不操作夹爪。'),
    }
    if mission.get('status') == 'complete':
        stage, note = '三轮完成', '已在篮旁停止，机械臂空载收拢。'
    elif mission.get('status') == 'stopped':
        stage, note = '任务已停止', '本轮未完成；请核对现场。不会自动重试。'
    elif not mission:
        if perception.get('fresh') and perception.get('source') != 'observe_only':
            stage = VISUAL.get(perception.get('state'), '实时视觉引导中')
            note = '单轮联调模式运行中 · 实时监看双相机、导航定位与四足电机温度。'
        else:
            stage, note = '就绪监看中', '只读实时监看台已连接（不主动发送任何机器人运动指令）。'
    elif mission.get('status') != 'discover' and phase_code in phase_labels:
        stage, note = phase_labels[phase_code]
    elif mission.get('mode') == 'fixed_wrist_empty_demo':
        stage = ('进入巡检区 / 寻找下一件' if mission.get('status') == 'discover'
                 else '寻找与模拟拾取')
        note = '腕部固定、夹爪不动作；展示机械臂伸出收回，不代表真实抓取成功。'
    elif arm.get('state') in (3, 4, 5, 6, 7):
        stage = PHASE.get(arm.get('active_phase'), ARM.get(arm.get('state'), '机械臂执行中'))
        note = 'Go2 应保持停稳，由机械臂执行当前阶段。'
    elif perception.get('fresh') and perception.get('source') != 'observe_only':
        stage = VISUAL.get(perception.get('state'), '视觉处理中')
        note = '按当前相机识别结果进行调整。'
    elif mission.get('status') == 'discover':
        stage, note = '进入巡检区 / 寻找下一件', '途中发现有效目标就交给视觉，不必走到入口。'
    else:
        stage, note = '导航 / 等待视觉接管', '到篮前后由视觉对准并停靠，再执行前伸投放。'

    detections = []
    if perception.get('fresh'):
        for d in perception.get('detections', []):
            cls_name = str(d.get('class_name') or '').strip()
            detections.append({**d, 'label': NAMES.get(cls_name, cls_name or '其他物体'),
                'verification': ('仅监看识别，不发运动命令' if perception.get('source') == 'observe_only'
                    else '有效识别' if d.get('accepted') else '搜索线索 / 未通过靠近条件')})
    cycles = mission.get('cycles', [])
    classes = []
    for name in ('yellow_cube', 'zucchini', 'bowl'):
        result = next((c for c in cycles if c.get('class_name') == name), {})
        label = ('空载机械臂演示完成 · 未真实抓取' if result.get('pickup_outcome') == 'simulated_fixed_wrist'
                 else '底盘验收完成 · 未抓取投放' if result.get('pickup_outcome') == 'skipped_fixed_arm'
                 else '空载流程已完成' if result.get('pickup_outcome') == 'safe_empty_fallback'
                 else '抓取投放已完成') if name in completed else (
                     ('本轮中断，未完成' if mission.get('status') == 'stopped' else '本轮处理中')
                     if mission.get('current_class') == name else '尚未处理')
        classes.append({'name': NAMES[name], 'state': label, 'completed': name in completed})

    if piper.get('connected'):
        folded = piper.get('folded_carry')
        enabled = piper.get('all_enabled')
        grip_mm = piper.get('gripper_width_mm')
        task_msg = piper.get('task_reason')
        arm_label = (
            f"PiPER-L · {'贴背平衡位' if folded else '活动姿态'}"
            + ('（6轴使能）' if enabled else '（待机未使能）')
        )
        payload = f"夹爪开度 {grip_mm:.1f} mm" if isinstance(grip_mm, (int, float)) else "夹爪状态正常"
        pose = (
            f"贴背偏差 {piper.get('max_carry_delta_deg', 0.0):.1f}°"
            if folded
            else f"偏离贴背位 {piper.get('max_carry_delta_deg', 0.0):.1f}°"
        )
        arm_note = task_msg or 'PiPER-L 六轴实时 CAN 只读监看已连接，抓取时请保持工作空间清空。'
    else:
        payload = {0: '空夹爪', 1: '系统已确认携带物体', 2: '负载状态未确认'}.get(arm.get('payload_state'), '等待机械臂状态')
        pose = {0: 'STOWED · 已收拢', 1: 'CARRY · 携带姿态', 2: '执行姿态', 3: '姿态未确认'}.get(arm.get('canonical_pose'), '等待姿态信息')
        detail = arm.get('detail', '')
        arm_note = ('地面估计不可靠，未继续抓取，已按安全流程处理。' if 'gravity constraint' in detail else
                    '未确认抓住物体，按空载流程继续。' if 'unsecured' in detail else
                    '请保持机械臂活动范围清空。')
        arm_label = ARM.get(arm.get('state'), '等待机械臂状态')

    if mission.get('mode') == 'base_only_fixed_arm':
        arm_label = '机械臂禁用 · 底盘空载验收'
        arm_note = '本轮不执行抓取、前伸或张爪；收拢及松动部件须由现场可靠固定。'
        payload = '空载 · 抓取与投放均模拟'
        pose = '现场固定，不由任务控制'
    elif mission.get('mode') == 'fixed_wrist_empty_demo':
        arm_label = '固定腕部 · 空载伸出收回演示'
        if phase_code in ('return', 'align'):
            arm_label = '机械臂已折叠 · 随底盘移动'
        elif phase_code == 'place':
            arm_label = '空载前伸放置演示 · 随后收回'
        arm_note = '不操作夹爪。旧抓取状态未清除；此模式独立验证演示路径和收回结果。'
        payload = '空载 · 未真实拾取或投放'
        pose = '演示往返后必须验证已折叠'
    return {'stage': stage, 'note': note, 'arm_label': arm_label,
            'phase_code': (None if stopped else phase_code),
            'arm_note': arm_note, 'payload': payload, 'pose': pose,
            'target': NAMES.get(mission.get('current_class'), '寻找下一件物体'),
            'round': min(3, len(completed)+1), 'completed': len(completed), 'classes': classes,
            'total_elapsed_s': max(0, end-start), 'round_elapsed_s': max(0, end-cycle),
            'timer_running': bool(mission) and not stopped, 'stage_elapsed_s': 0,
            'detections': detections}
