#!/usr/bin/env python3
"""Stop this workspace's launch trees, including orphaned Gazebo viewers."""
import argparse
import os
from pathlib import Path
import signal
import time


def processes():
    result = {}
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            argv = (entry / 'cmdline').read_bytes().decode().split('\0')
            stat = (entry / 'stat').read_text().rsplit(')', 1)[1].split()
            result[int(entry.name)] = (int(stat[1]), stat[19], argv)
        except (OSError, ValueError, UnicodeError):
            continue
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    root = str(Path(__file__).resolve().parents[1])
    snapshot = processes()
    selected = set()
    for pid, (_, _, argv) in snapshot.items():
        # Exact workspace paths distinguish this project from other Gazebo jobs.
        owned = any(a.startswith(root + '/install/cube_push_sim/') or
                    a.startswith(root + '/src/cube_push_sim/') for a in argv)
        if 'launch' in argv and 'cube_push_sim' in argv:
            try:
                owned = owned or str(Path(f'/proc/{pid}/cwd').resolve()) == root
            except OSError:
                pass
        if owned:
            selected.add(pid)
    while True:
        expanded = selected | {pid for pid, (parent, _, _) in snapshot.items() if parent in selected}
        if expanded == selected:
            break
        selected = expanded
    selected.discard(os.getpid())
    for pid in sorted(selected):
        print(pid, ' '.join(snapshot[pid][2]).strip())
    if args.dry_run or not selected:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        current = processes()
        remaining = {pid for pid in selected if pid in current and current[pid][1] == snapshot[pid][1]}
        if not remaining:
            break
        for pid in remaining:
            try:
                os.kill(pid, sig)
            except ProcessLookupError:
                pass
        if sig != signal.SIGKILL:
            time.sleep(2)


if __name__ == '__main__':
    main()
