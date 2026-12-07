"""One inference worker with priority ordering for tasks that have not started."""

from concurrent.futures import Future, ThreadPoolExecutor
import heapq
from itertools import count
from threading import RLock
from typing import Any, Callable


class PriorityExecutor:
    """Run lower priorities first, preserving submission order within a priority.

    Automatic lidar work uses priority 0; manual demo work defaults to 10.
    A running callable always finishes before another callable can start.
    The standard executor owns the worker and its interpreter-exit lifecycle.
    """

    def __init__(self, thread_name_prefix: str = "lidar-inference"):
        self._lock = RLock()
        self._queue = []
        self._sequence = count()
        self._closed = False
        self._draining = False
        # ThreadPoolExecutor starts its worker lazily when the drainer is submitted.
        self._pool = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix=thread_name_prefix
        )

    def submit(
        self, fn: Callable[..., Any], *args: Any, priority: int = 10, **kwargs: Any
    ) -> Future:
        """Schedule a callable; cancellation is possible until it starts."""
        future = Future()
        with self._lock:
            if self._closed:
                raise RuntimeError("cannot schedule new futures after shutdown")
            item = (priority, next(self._sequence), future, fn, args, kwargs)
            heapq.heappush(self._queue, item)
            if not self._draining:
                self._draining = True
                try:
                    self._pool.submit(self._drain)
                except BaseException:
                    self._draining = False
                    self._queue.remove(item)
                    heapq.heapify(self._queue)
                    raise
        return future

    def _drain(self) -> None:
        while True:
            with self._lock:
                if not self._queue:
                    self._draining = False
                    return
                _, _, future, fn, args, kwargs = heapq.heappop(self._queue)
                # Claim the task under the same lock used by shutdown, so only
                # tasks already running can escape queued-task cancellation.
                if not future.set_running_or_notify_cancel():
                    continue

            try:
                result = fn(*args, **kwargs)
            except BaseException as error:
                future.set_exception(error)
            else:
                future.set_result(result)

    def shutdown(self, wait: bool = True, cancel_futures: bool = False) -> None:
        """Close submissions, optionally cancel waiting work, and join if asked."""
        with self._lock:
            self._closed = True
            pending = []
            if cancel_futures:
                pending = [item[2] for item in self._queue]
                self._queue.clear()

        # Future callbacks may call back into the executor. Run them, and join
        # the worker, outside the queue lock to let an active drainer finish.
        for future in pending:
            future.cancel()
        self._pool.shutdown(wait=wait)
