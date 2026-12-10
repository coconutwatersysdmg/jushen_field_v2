"""Monitor Mech capture and baseline scans while the share may block in Windows I/O."""

from queue import Empty, SimpleQueue
from threading import Thread
from time import monotonic


MECH_SCAN_TIMEOUT_SECONDS = 60


def wait_for_mech_capture(process, pause_file, report, scan_deadline, *, cancel_event=None,
                          index_progress=False):
    lines = SimpleQueue()

    def drain_stdout():
        try:
            with process.stdout as stream:
                for line in stream:
                    lines.put(line.rstrip('\r\n'))
        except (ValueError, OSError) as exc:
            lines.put(f'日志读取异常：{exc}')
        finally:
            lines.put(None)
            process.wait()

    Thread(target=drain_stdout, name='mech-fetch-stdout', daemon=True).start()
    outcome = ('missing', '', '')
    last_count = 0
    no_output = object()
    try:
        while True:
            timeout = None if scan_deadline is None else max(0, scan_deadline - monotonic())
            scanning_pick = scan_deadline is not None and pause_file is not None
            if cancel_event is not None or scanning_pick:
                timeout = 0.2 if timeout is None else min(0.2, timeout)
            try:
                line = lines.get(timeout=timeout)
            except Empty:
                line = no_output
            if ((cancel_event is not None and cancel_event.is_set())
                    or (scanning_pick and pause_file.is_file())):
                stop_reason = 'cancelled'
                break
            if scan_deadline is not None and monotonic() >= scan_deadline:
                stop_reason = 'scan_timeout'
                break
            if line is no_output:
                continue
            if line is None:
                return outcome
            if index_progress and scan_deadline is not None and line.startswith('MECH_INDEX_PROGRESS:'):
                count = line.removeprefix('MECH_INDEX_PROGRESS:')
                if count.isdecimal() and int(count) > last_count:
                    last_count = int(count)
                    scan_deadline = monotonic() + MECH_SCAN_TIMEOUT_SECONDS
                continue
            if line == 'MECH_SCAN_COMPLETE' and scan_deadline is not None:
                # The child cannot select or copy any files until it receives this ACK.
                process.stdin.write('CONTINUE\n')
                process.stdin.flush()
                scan_deadline = None
                continue
            if scan_deadline is None and line == 'MECH_INDEX_READY':
                outcome = ('index_ready', '', '')
                continue
            if scan_deadline is None and line.startswith('MECH_BASELINE_READY:'):
                outcome = ('baseline_ready', line.removeprefix('MECH_BASELINE_READY:'), '')
                continue
            report(line)
            message = line.partition('] ')[2]  # camera_sync_core.log prepends the time.
            if scan_deadline is None and message.startswith('GROUP_READY:'):
                stamp, _, paths = message.removeprefix('GROUP_READY:').partition('|')
                outcome = ('ready', stamp.strip(), paths.strip())
            elif scan_deadline is None and message.startswith('AMBIGUOUS_CAPTURE:'):
                outcome = ('ambiguous', '', '')
        try:
            process.kill()
        except OSError as exc:
            if process.poll() is None:
                report(f'终止扫描失败：{exc}')
        return stop_reason, '', ''
    except OSError as exc:
        report(f'与拉取进程通信失败：{exc}')
        return outcome
    finally:
        try:
            process.stdin.close()
        except OSError:
            pass
