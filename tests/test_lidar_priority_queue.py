"""Priority scheduling contracts without lidar, model, or database access."""

from concurrent.futures import CancelledError
from threading import Event, Lock, Thread, current_thread

import pytest

from services.lidar_priority_queue import PriorityExecutor


def test_automatic_task_overtakes_queued_demo_after_running_task_returns():
    executor = PriorityExecutor()
    entered, release = Event(), Event()
    order = []

    def first():
        order.append("running")
        entered.set()
        assert release.wait(3)
        return "finished safely"

    try:
        running = executor.submit(first)
        assert entered.wait(3)
        manual = executor.submit(order.append, "manual", priority=10)
        automatic = executor.submit(order.append, "automatic", priority=0)
        assert not manual.done()
        assert not automatic.done()
        assert not running.cancel()
        release.set()
        assert running.result(timeout=3) == "finished safely"
        automatic.result(timeout=3)
        manual.result(timeout=3)
        assert order == ["running", "automatic", "manual"]
    finally:
        release.set()
        executor.shutdown()


def test_equal_priorities_are_fifo_and_call_arguments_are_preserved():
    executor = PriorityExecutor(thread_name_prefix="priority-test")
    entered, release = Event(), Event()
    order = []

    def first():
        entered.set()
        assert release.wait(3)

    def record(value, *, suffix):
        order.append(value + suffix)
        return current_thread().name

    try:
        executor.submit(first)
        assert entered.wait(3)
        futures = [executor.submit(record, value, suffix="!", priority=5)
                   for value in ("one", "two", "three")]
        release.set()
        names = [future.result(timeout=3) for future in futures]
        assert order == ["one!", "two!", "three!"]
        assert all(name.startswith("priority-test") for name in names)
    finally:
        release.set()
        executor.shutdown()


def test_priority_is_rechecked_while_drainer_is_already_active():
    executor = PriorityExecutor()
    entered, release = Event(), Event()
    second_entered, second_release = Event(), Event()
    order = []

    def first():
        entered.set()
        assert release.wait(3)

    def second():
        order.append("second")
        second_entered.set()
        assert second_release.wait(3)

    try:
        executor.submit(first)
        assert entered.wait(3)
        second_future = executor.submit(second)
        last_manual = executor.submit(order.append, "manual")
        release.set()
        assert second_entered.wait(3)
        automatic = executor.submit(order.append, "automatic", priority=0)
        second_release.set()
        second_future.result(timeout=3)
        automatic.result(timeout=3)
        last_manual.result(timeout=3)
        assert order == ["second", "automatic", "manual"]
    finally:
        release.set()
        second_release.set()
        executor.shutdown()


def test_cancelling_queued_future_skips_its_callable():
    executor = PriorityExecutor()
    entered, release = Event(), Event()
    order = []

    def first():
        entered.set()
        assert release.wait(3)

    try:
        executor.submit(first)
        assert entered.wait(3)
        cancelled = executor.submit(order.append, "cancelled", priority=0)
        kept = executor.submit(order.append, "kept")
        assert cancelled.cancel()
        release.set()
        kept.result(timeout=3)
        with pytest.raises(CancelledError):
            cancelled.result(timeout=3)
        assert order == ["kept"]
    finally:
        release.set()
        executor.shutdown()


def test_task_exception_does_not_stop_later_tasks():
    executor = PriorityExecutor()
    entered, release = Event(), Event()

    def fail():
        entered.set()
        assert release.wait(3)
        raise ValueError("bad scan")

    try:
        failed = executor.submit(fail)
        assert entered.wait(3)
        following = executor.submit(lambda: "next scan")
        release.set()
        with pytest.raises(ValueError, match="bad scan"):
            failed.result(timeout=3)
        assert following.result(timeout=3) == "next scan"
    finally:
        release.set()
        executor.shutdown()


def test_shutdown_can_cancel_queue_without_interrupting_running_task():
    executor = PriorityExecutor()
    entered, release = Event(), Event()
    order = []

    def first():
        entered.set()
        assert release.wait(3)
        order.append("running completed")
        return 42

    try:
        running = executor.submit(first)
        assert entered.wait(3)
        queued = executor.submit(order.append, "queued", priority=0)
        executor.shutdown(wait=False, cancel_futures=True)
        assert queued.cancelled()
        assert running.running()
        with pytest.raises(RuntimeError):
            executor.submit(lambda: None)
        release.set()
        assert running.result(timeout=3) == 42
        executor.shutdown(wait=True, cancel_futures=True)
        executor.shutdown()
        assert order == ["running completed"]
    finally:
        release.set()
        executor.shutdown()


def test_default_shutdown_finishes_queued_work_in_priority_order():
    executor = PriorityExecutor()
    entered, release = Event(), Event()
    order = []

    def first():
        entered.set()
        assert release.wait(3)

    try:
        executor.submit(first)
        assert entered.wait(3)
        manual = executor.submit(order.append, "manual")
        automatic = executor.submit(order.append, "automatic", priority=0)
        executor.shutdown(wait=False)
        with pytest.raises(RuntimeError):
            executor.submit(lambda: None)
        release.set()
        executor.shutdown(wait=True)
        assert manual.done() and automatic.done()
        assert order == ["automatic", "manual"]
    finally:
        release.set()
        executor.shutdown()


def test_cross_thread_submissions_are_not_lost_and_execute_one_at_a_time():
    executor = PriorityExecutor()
    entered, release = Event(), Event()
    state_lock = Lock()
    futures = []
    active = 0
    peak_active = 0

    def task(value, *, block=False):
        nonlocal active, peak_active
        with state_lock:
            active += 1
            peak_active = max(peak_active, active)
        try:
            if block:
                entered.set()
                assert release.wait(3)
            return value
        finally:
            with state_lock:
                active -= 1

    def submit_batch(offset):
        batch = [executor.submit(task, offset + i, priority=i % 2)
                 for i in range(20)]
        with state_lock:
            futures.extend(batch)

    try:
        running = executor.submit(task, -1, block=True)
        assert entered.wait(3)
        producers = [Thread(target=submit_batch, args=(offset,))
                     for offset in (0, 20, 40, 60)]
        for producer in producers:
            producer.start()
        for producer in producers:
            producer.join(timeout=3)
            assert not producer.is_alive()
        assert len(futures) == 80
        assert all(not future.done() for future in futures)
        release.set()
        assert running.result(timeout=3) == -1
        assert sorted(future.result(timeout=3) for future in futures) == list(range(80))
        assert peak_active == 1
    finally:
        release.set()
        executor.shutdown()
