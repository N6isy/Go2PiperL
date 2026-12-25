#!/usr/bin/env python3
"""Go2 自动捡垃圾 pipeline 的最小状态机约定。"""

from __future__ import annotations

from enum import Enum
from time import monotonic
from typing import Callable


# 单次连续搜索的最长时间；设为 None 表示仅由视觉模块的 CLEAR 状态结束搜索。
SEARCH_TIMEOUT_S: float | None = 120.0
# 任务结束后停留在 DONE 的时间，随后自动回到 WAITING。
DONE_HOLD_S = 5.0


class GO2:
    """机器狗整体状态，例如 ``GO2.BUSY.SEARCHING``。"""

    class IDLE(Enum):
        WAITING = "WAITING"  # 等待开始指令；运控保持工作，其余模块不工作。
        DONE = "DONE"  # 本轮任务结束；停止工作，5 秒后回到 WAITING。

    class BUSY(Enum):
        SEARCHING = "SEARCHING"  # 视觉配合运控原地搜索垃圾。
        NAVIGATING_TARGET = "NAVIGATING_TARGET"  # 向目标垃圾移动并调整抓取位姿。
        GRASPING = "GRASPING"  # 机身保持稳定，机械臂抓取垃圾。
        NAVIGATING_BIN = "NAVIGATING_BIN"  # 机械臂保持 HOLD，机器狗前往垃圾桶。
        PLACING = "PLACING"  # 机身在垃圾桶前保持稳定，机械臂放置垃圾。


class MODULE:
    """各模块向整体状态机汇报的粗粒度状态。"""

    class CONTROL(Enum):
        START = "START"  # 外部开始指令。
        STOP = "STOP"  # 外部或任一模块发出的结束指令。

    class VISION(Enum):
        OFF = "OFF"  # 视觉模块不工作。
        SEARCHING = "SEARCHING"  # 正在检测场地中的垃圾。
        FOUND = "FOUND"  # 已稳定检测到一个可导航的垃圾目标。
        TRACKING = "TRACKING"  # 正在持续跟踪已选中的垃圾目标。
        CLEAR = "CLEAR"  # 搜索范围覆盖达标，确认场地中没有待处理垃圾。

    class NAV(Enum):
        IDLE = "IDLE"  # 导航模块空闲，不输出移动目标。
        NAVIGATING_TRASH = "NAVIGATING_TRASH"  # 正在导航到目标垃圾。
        IN_POSITION_TRASH = "IN_POSITION_TRASH"  # 垃圾已进入抓取甜区。
        NAVIGATING_BIN = "NAVIGATING_BIN"  # 正在导航到垃圾桶。
        IN_POSITION_BIN = "IN_POSITION_BIN"  # 已到达垃圾桶放置位置。

    class LOCOMOTION(Enum):
        STOPPED = "STOPPED"  # 不执行运动。
        STANDING = "STANDING"  # 站立并等待任务开始。
        SEARCHING = "SEARCHING"  # 按搜索规则原地转动或扫描。
        MOVING = "MOVING"  # 执行导航模块给出的移动指令。
        HOLDING_POSITION = "HOLDING_POSITION"  # 保持机身位置和姿态稳定。

    class ARM(Enum):
        OFF = "OFF"  # 机械臂不工作。
        READY = "READY"  # 机械臂处于可开始抓取的准备状态。
        GRASPING = "GRASPING"  # 正在执行垃圾抓取动作。
        HOLD = "HOLD"  # 已抓稳并锁死垃圾。
        PLACING = "PLACING"  # 正在执行垃圾放置动作。
        RELEASED = "RELEASED"  # 已松开垃圾并完成放置。


TRANSITIONS: dict[tuple[Enum, Enum], Enum] = {
    # 收到开始指令：WAITING -> SEARCHING。
    (GO2.IDLE.WAITING, MODULE.CONTROL.START): GO2.BUSY.SEARCHING,
    # 视觉稳定发现垃圾：SEARCHING -> NAVIGATING_TARGET。
    (GO2.BUSY.SEARCHING, MODULE.VISION.FOUND): GO2.BUSY.NAVIGATING_TARGET,
    # 视觉确认场地已搜索完且无垃圾：SEARCHING -> DONE。
    (GO2.BUSY.SEARCHING, MODULE.VISION.CLEAR): GO2.IDLE.DONE,
    # 导航确认垃圾进入抓取甜区：NAVIGATING_TARGET -> GRASPING。
    (
        GO2.BUSY.NAVIGATING_TARGET,
        MODULE.NAV.IN_POSITION_TRASH,
    ): GO2.BUSY.GRASPING,
    # 机械臂确认已抓稳垃圾：GRASPING -> NAVIGATING_BIN。
    (GO2.BUSY.GRASPING, MODULE.ARM.HOLD): GO2.BUSY.NAVIGATING_BIN,
    # 导航确认到达垃圾桶：NAVIGATING_BIN -> PLACING。
    (GO2.BUSY.NAVIGATING_BIN, MODULE.NAV.IN_POSITION_BIN): GO2.BUSY.PLACING,
    # 机械臂确认已释放垃圾：PLACING -> SEARCHING，开始下一轮。
    (GO2.BUSY.PLACING, MODULE.ARM.RELEASED): GO2.BUSY.SEARCHING,
}

GO2_STATES = {*GO2.IDLE, *GO2.BUSY}


class State:
    """保存机器狗整体状态，并用模块状态触发合法转移。"""

    def __init__(
        self,
        value: Enum = GO2.IDLE.WAITING,
        *,
        search_timeout_s: float | None = SEARCH_TIMEOUT_S,
        done_hold_s: float = DONE_HOLD_S,
        clock: Callable[[], float] = monotonic,
    ) -> None:
        if value not in GO2_STATES:
            raise ValueError(f"not a GO2 state: {value!r}")
        self.value = value
        self.search_timeout_s = search_timeout_s
        self.done_hold_s = done_hold_s
        self._clock = clock
        self._entered_at = clock()

    def transit(self, module_state: Enum) -> bool:
        """尝试转移；非法触发返回 False，且当前状态保持不变。"""
        # STOP 可以让任意未结束状态立即进入 DONE。
        if module_state is MODULE.CONTROL.STOP and self.value is not GO2.IDLE.DONE:
            self._set(GO2.IDLE.DONE)
            return True

        next_state = TRANSITIONS.get((self.value, module_state))
        if next_state is None:
            return False

        self._set(next_state)
        return True

    def tick(self) -> bool:
        """执行计时转移；集成主循环每轮调用一次。"""
        elapsed = self._clock() - self._entered_at
        # DONE 保持 5 秒后自动回到 WAITING。
        if self.value is GO2.IDLE.DONE and elapsed >= self.done_hold_s:
            self._set(GO2.IDLE.WAITING)
            return True
        # 连续搜索超时仍未发现垃圾，认为本轮搜索结束并进入 DONE。
        if (
            self.value is GO2.BUSY.SEARCHING
            and self.search_timeout_s is not None
            and elapsed >= self.search_timeout_s
        ):
            self._set(GO2.IDLE.DONE)
            return True
        return False

    def _set(self, value: Enum) -> None:
        self.value = value
        self._entered_at = self._clock()

    def __repr__(self) -> str:
        return f"State({self.value.__class__.__qualname__}.{self.value.name})"


if __name__ == "__main__":
    state = State()
    for module_state in (
        MODULE.CONTROL.START,
        MODULE.VISION.FOUND,
        MODULE.NAV.IN_POSITION_TRASH,
        MODULE.ARM.HOLD,
        MODULE.NAV.IN_POSITION_BIN,
        MODULE.ARM.RELEASED,
        MODULE.VISION.CLEAR,
    ):
        previous = state.value
        changed = state.transit(module_state)
        print(f"{previous.value} + {module_state.value} -> {state.value.value} ({changed=})")
