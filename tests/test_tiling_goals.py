import math

import pytest

from feldfreund_devkit.config import TilingGoals


@pytest.mark.parametrize(('goals', 'refusal'), [
    ({'work_width': 0.0}, 'work_width has to be more than 0 m'),
    ({'work_width': math.nan}, 'work_width has to be a finite number'),
    ({'front_x': math.inf}, 'front_x has to be a finite number'),
    ({'tile_size': 2}, '^tile_size has to be at least 32 px$'),
    ({'overlap': -50}, 'overlap has to be at least 0 px and less than tile_size'),
    ({'min_overlap': 1024}, 'min_overlap has to be at least 0 px and less than tile_size'),
    ({'stream_step': 0}, 'stream_step has to be at least 1 px'),
])
def test_goals_no_tiling_can_be_computed_for_are_refused(goals: dict, refusal: str):
    """Every value the tiles cannot be computed for is refused where the goals are made, naming the goal."""
    with pytest.raises(ValueError, match=refusal):
        TilingGoals(**{'work_width': 1.2, 'tile_size': 1024, **goals})


def test_goals_a_tiling_can_be_computed_for_are_taken():
    """Goals without a front line and without any overlap are valid."""
    goals = TilingGoals(work_width=0.6, tile_size=640, front_x=None, overlap=0, min_overlap=0)

    assert goals.tile_size == 640
