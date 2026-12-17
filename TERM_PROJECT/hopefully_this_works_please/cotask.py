"""Cooperative scheduling with a fixed, high-priority motor deadline."""

import gc
from time import ticks_add, ticks_diff, ticks_us

DISPATCH_MARGIN_US = 250
BUDGET_DECAY_US = 500
GC_FREE_THRESHOLD_BYTES = 12_288
GC_URGENT_THRESHOLD_BYTES = 6144
GC_MIN_FREE_BYTES = 2048
GC_CHECK_MARGIN_US = 1500


def forward_deadline(due, now, period):
    """Keep the periodic phase and skip stale releases."""
    late = ticks_diff(now, due)
    return ticks_add(due, (late // period + 1) * period)


class Task:
    def __init__(self, step, period_ms, offset_us, budget_us):
        self.step = step
        self.period_us = period_ms * 1000
        self.offset_us = offset_us
        self.initial_budget_us = budget_us
        self.budget_us = budget_us
        self.due = None

    def run_if_ready(self, now, slack_us):
        if ticks_diff(now, self.due) < 0 or slack_us < self.budget_us + DISPATCH_MARGIN_US:
            return False
        self.run(now)
        return True

    def run(self, now):
        self.due = forward_deadline(self.due, now, self.period_us)
        self.step()
        runtime_us = ticks_diff(ticks_us(), now)
        self.budget_us = max(self.initial_budget_us, runtime_us, self.budget_us - BUDGET_DECAY_US)


class Scheduler:
    def __init__(self, left_step, right_step, motor_period_us, jobs):
        self.left_step = left_step
        self.right_step = right_step
        self.motor_period_us = motor_period_us
        self.jobs = tuple(jobs)
        self.max_motor_gap_us = 0
        self.max_motor_late_us = 0
        self.motor_gaps_over_11ms = 0
        self.urgent_collections = 0
        self.max_urgent_gc_us = 0

    def run(self, gps):
        left_step, right_step = self.left_step, self.right_step
        period = self.motor_period_us
        # A single callback can consume the remaining heap before we can
        # schedule a collection. Keep MicroPython's on-demand GC available.
        gc.enable()
        start = ticks_us()
        gc.collect()
        gc_budget_us = max(1000, ticks_diff(ticks_us(), start))
        motor_due = ticks_us()
        previous_motor_us = None
        motor_runtime_us = 0
        gc_pending = gc_urgent = False
        for job in self.jobs:
            job.due = ticks_add(motor_due, job.offset_us)
        while gps.running:
            now = ticks_us()
            slack_us = ticks_diff(motor_due, now)
            if slack_us <= 0:
                motor_due = forward_deadline(motor_due, now, period)
                if previous_motor_us is not None:
                    gap_us = ticks_diff(now, previous_motor_us)
                    self.max_motor_gap_us = max(self.max_motor_gap_us, gap_us)
                    self.motor_gaps_over_11ms += gap_us > period + 1000
                previous_motor_us = now
                self.max_motor_late_us = max(self.max_motor_late_us, -slack_us)
                left_step()
                right_step()
                motor_runtime_us = max(motor_runtime_us, ticks_diff(ticks_us(), now))
                if motor_runtime_us >= period:
                    raise RuntimeError("Motor pair exceeded its 10 ms budget")

                # Check every frame so an urgent collection can run in this
                # frame, before dispatching more allocation-heavy callbacks.
                free_bytes = gc.mem_free()
                gc_pending = free_bytes < GC_FREE_THRESHOLD_BYTES
                gc_urgent = free_bytes < GC_URGENT_THRESHOLD_BYTES
                if not gc_urgent:
                    # A high runtime estimate or a late motor frame can
                    # otherwise leave a job waiting forever for enough slack.
                    # Give one overdue job the first slot after the motor pair.
                    now = ticks_us()
                    overdue_job = None
                    oldest_late_us = -1
                    for job in self.jobs:
                        late_us = ticks_diff(now, job.due)
                        if late_us >= job.period_us and late_us > oldest_late_us:
                            overdue_job = job
                            oldest_late_us = late_us
                    if overdue_job is not None:
                        overdue_job.run(ticks_us())
                continue

            # Recheck the motor clock after each job or collection. Poll the
            # normal jobs first unless the heap needs immediate attention.
            if not gc_urgent:
                ran_job = False
                for job in self.jobs:
                    if job.run_if_ready(now, slack_us):
                        ran_job = True
                        break
                if ran_job:
                    continue
            if gc_pending and (gc_urgent or slack_us >= gc_budget_us + GC_CHECK_MARGIN_US):
                gc.collect()
                gc_runtime_us = ticks_diff(ticks_us(), now)
                gc_budget_us = max(gc_budget_us, gc_runtime_us)
                if gc_urgent:
                    self.urgent_collections += 1
                    self.max_urgent_gc_us = max(self.max_urgent_gc_us, gc_runtime_us)
                    if gc.mem_free() < GC_MIN_FREE_BYTES:
                        raise MemoryError("Course heap remains low after collection")
                gc_pending = gc_urgent = False
