"""Bounded progress reporting for long solver runs.

A stage reports its own completed work, so the callback never has to know which
stage is running. ``StageProgress`` keeps the number of calls bounded and
enforces the contract every stage follows: one total, non-decreasing work, and a
final report where the work equals the total.
"""

from collections.abc import Callable

MAX_REPORTS = 200

# Called with the stage name, the work done and the total.
ProgressCallback = Callable[[str, int, int], None]


class StageProgress:
    """Report one stage's completed work at a bounded cadence.

    ``total`` is fixed by the first report. Later reports that repeat a value,
    go backwards or exceed the total are dropped, so the last report of a stage
    is always ``done == total``. A ``None`` callback costs one branch per call.
    """

    def __init__(self, callback: ProgressCallback | None, stage: str, total: float):
        self.callback = callback
        self.stage = stage
        self.total = max(1, int(total))
        # Round the cadence up so a stage never reports more than MAX_REPORTS
        # times before its closing call, whatever its total.
        self.step = max(1, -(-self.total // MAX_REPORTS))
        self.done = -1

    def advance(self, done: float) -> None:
        if self.callback is None:
            return
        done = max(0, min(self.total, int(done)))
        if done <= self.done or (done < self.total and done % self.step):
            return
        self.done = done
        self.callback(self.stage, done, self.total)

    def finish(self) -> None:
        self.advance(self.total)
