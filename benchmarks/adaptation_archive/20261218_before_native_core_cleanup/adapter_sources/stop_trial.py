#!/usr/bin/env python3
"""Stop only the recorded process groups whose PID identity still matches."""
import argparse
import json
import os
from pathlib import Path
import signal
import time


def stop(directory):
    directory = Path(directory)
    record = json.loads((directory/'processes.json').read_text())
    # A manual stop and the supervisor may observe the same exit. A second
    # SIGINT would interrupt the recorder while it commits its final snapshot.
    try:
        with (directory/'stop_requested.json').open('x') as stream:
            json.dump(dict(requested_wall=time.time()), stream)
    except FileExistsError:
        return
    for item in reversed(record['processes']):
        try:
            proc = Path('/proc')/str(item['pid'])
            fields = proc.joinpath('stat').read_text().split(') ',1)[1].split()
            if fields[0] == 'Z' or fields[19] != item['start_ticks']:
                continue
            env = proc.joinpath('environ').read_bytes().split(b'\0')
            if ('GZ_PARTITION='+record['partition']).encode() not in env:
                raise RuntimeError('refusing to stop a process with different partition')
            os.killpg(item['pid'], signal.SIGINT)
            print('stopped owned',item['name'],item['pid'])
        except (FileNotFoundError, ProcessLookupError):
            pass


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('directory')
    stop(p.parse_args().directory)
