"""Reuse commissioned descent feedback/hold checks for a bounded approach."""
from .bench_tabletop_descent import BenchTabletopDescent
from .cube_approach import validate_contract
from pathlib import Path

class BenchCubeApproach(BenchTabletopDescent):
    def approach(self,plan):
        root=Path(__file__).resolve().parents[1]
        validate_contract(plan,root)
        if self.speed_percent!=1:raise ValueError('1% only')
        return self.follow_no_contact(plan,maximum_commands=100,completed_phase='D1_CUBE_APPROACH_ABOVE_TARGET_HELD')
