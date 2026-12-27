"""Helpers shared by the tests that drive a simulated board."""

import numpy as np
import pytest

from qmrdk import device
from qmrdk.device import ConfigError


def random_source(seed=0):
    """Source of uniformly random codes for a board of either firmware;
    `served` keeps, per call, the arguments after `n` and then the codes."""
    rng = np.random.default_rng(seed)
    served = []

    def source(n, *args):
        served.append((*args, rng.integers(0, 65536, n, dtype=np.uint16)))
        return served[-1][-1]

    source.served = served
    return source


def write_checked(res, errs, cmd, code):
    """Write `cmd` on a drained error queue (`errs` drains it); the queue
    must then hold `code` alone, or nothing for None."""
    errs(res)
    res.write(cmd)
    assert errs(res) == ([] if code is None else [code])


def assert_rejected(dev, board, sweep, match, *limits):
    """`validate` rejects `sweep` with `match`, and `configure` rejects it
    before sending anything to the board."""
    with pytest.raises(ConfigError, match=match):
        device.validate(sweep, *limits)
    sent = len(board.log)
    with pytest.raises(ConfigError):
        dev.configure(sweep)
    assert len(board.log) == sent
