"""Chat-guided manual turns. Observe the recorder's file, retain its original bytes."""
import argparse
import bisect
import hashlib
import json
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path

CHECKS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(CHECKS / 'encoder-gyro-logger-20261116'))
from decode_logger import decode
from analyze_stationary_gyro import classify

PROTOCOL = 'chat-first-encoder-motion-60-v1'
PRE, POST, DEADLINE = 5_000_000, 55_000_000, 120_000_000


def digest(data):
    return hashlib.sha256(data).hexdigest().upper()


def inspect(data):
    rows, quality = decode(data)
    state = {'state': 'SETTLING'}
    if not rows:
        return state
    if (any(x['reason'] not in ('partial_last_line', 'unanchored_first_line') for x in quality['rejected_fragments'])
            or quality['metadata'] or any(e['kind'] != 'micros_wrap' for e in quality['events'])
            or any(classify(r) not in ('VALID', 'CLEAN_NOT_READY') for r in rows)):
        return {'state': 'REJECT_PARENT_STREAM'}
    t = [r['encoder_begin_unwrapped_us'] for r in rows]
    if any(b <= a or b-a > 15_000 for a,b in zip(t,t[1:])):
        return {'state': 'REJECT_DEVICE_TIMING'}
    t0 = t[0]
    base = [rows[0][k] for k in ('left_raw_signed', 'right_raw_signed')]
    event = None
    for i,r in enumerate(rows):
        diff = [((r[k]-v+2**31) % 2**32) - 2**31 for k,v in zip(('left_raw_signed', 'right_raw_signed'),base)]
        if t[i]-t0 < PRE and any(diff):
            return {'state': 'MOVED_DURING_INITIAL_QUIET'}
        if t[i]-t0 > DEADLINE:
            return {'state': 'NO_EVENT_WITHIN_120_SECONDS'}
        if max(map(abs,diff)) >= 4:
            event = i
            break
    if event is None:
        return {'state': 'ARMED' if t[-1]-t0 >= PRE else 'SETTLING'}
    start, end = t[event]-PRE, t[event]+POST
    result = {'state': 'WAITING_FOR_TAIL', 'event_sequence': rows[event]['sequence'],
              'event_parent_elapsed_sec': (t[event]-t0)/1e6,
              'requested_device_interval_us': [start,end], 'tail_remaining_sec': max(0, end-t[-1])/1e6}
    if t[-1] < end:
        return result
    # Select the closed interval at sample resolution, without interpolation.
    lo, hi = bisect.bisect_left(t, start), bisect.bisect_right(t, end)-1
    # The established decoder ignores raw line 1. Include the parent line before lo
    # so decoding this slice yields exactly the signals in [start,end].
    lines = data.splitlines(keepends=True)
    first_line = rows[lo]['line'] - 1
    last_line = rows[hi]['line']
    a = sum(map(len, lines[:first_line-1]))
    b = a + sum(map(len, lines[first_line-1:last_line]))
    def changed(i):
        return any(rows[i-1][key] != rows[i][key] for key in ('left_raw_signed','right_raw_signed'))
    result.update(state='WINDOW_AVAILABLE', byte_range_half_open=[a,b], framing_line=first_line,
                  first_sequence=rows[lo]['sequence'], last_sequence=rows[hi]['sequence'],
                  selected_rows=hi-lo+1, analysed_device_span_seconds=(t[hi]-t[lo])/1e6,
                  pre_window_encoder_change_rows=sum(changed(i) for i in range(1,lo+1)),
                  post_window_encoder_change_rows=sum(changed(i) for i in range(hi+1,len(rows))))
    return result


def emit(obj):
    print(json.dumps(obj, ensure_ascii=True), flush=True)


def watch(parent):
    # Opening/closing COM is exclusively the existing PowerShell recorder's job.
    limit = time.monotonic()+185
    raw = parent/'serial-raw.bin'
    meta = parent/'capture-metadata.json'
    previous = None
    while not meta.exists() and time.monotonic() < limit:
        state = inspect(raw.read_bytes()) if raw.exists() else {'state':'SETTLING'}
        phase = state['state']
        if phase != previous:
            emit(state)
            previous = phase
        if phase not in ('SETTLING', 'ARMED', 'WAITING_FOR_TAIL'):
            # A file signal requests a clean close; the original recorder appends its tail.
            (parent/'stop-requested.txt').touch(exist_ok=True)
            return
        time.sleep(min(10, max(1, state.get('tail_remaining_sec',1))))
    emit({'state':'RECORDER_CLOSED_OR_WAIT_EXPIRED', 'metadata_present':meta.exists()})


def export(parent, context):
    metadata = json.loads((parent/'capture-metadata.json').read_text(encoding='utf-8-sig'))
    if (metadata.get('serial_closed') is not True or metadata.get('exception')
            or metadata.get('exceptions') or metadata.get('application_bytes_written') != 0):
        raise ValueError('A cleanly closed read-only parent from capture_serial_readonly_until_done.ps1 is required')
    raw = (parent/'serial-raw.bin').read_bytes()
    if metadata['bytes_received'] != len(raw) or metadata['bytes_persisted'] != len(raw):
        raise ValueError('Parent recording length mismatch')
    context_bytes = context.read_bytes()
    ctx = json.loads(context_bytes.decode('utf-8-sig'))
    if (ctx.get('timing_protocol',{}).get('name') != PROTOCOL or not ctx.get('role_assigned_before_capture')
            or datetime.fromisoformat(ctx['assigned_utc']) >= datetime.fromisoformat(metadata['started_utc'])):
        raise ValueError('Preassigned motion60 trial context required')
    result = inspect(raw)
    if result['state'] != 'WINDOW_AVAILABLE':
        emit(result)
        raise SystemExit(2)
    a,b = result['byte_range_half_open']; selected = raw[a:b]
    child = parent.with_name(parent.name+'-motion60')
    if child.exists():
        raise FileExistsError(child)
    # A partial derived folder is never published as a complete window.
    with tempfile.TemporaryDirectory(dir=parent.parent, prefix='motion60-stage-') as staging:
        tmp = Path(staging)/'window'; tmp.mkdir()
        (tmp/'serial-raw.bin').write_bytes(selected)
        (tmp/'trial-context-preassigned.json').write_bytes(context_bytes)
        info = dict(result, protocol=PROTOCOL, parent_capture=str(parent),
                    parent_raw_sha256=digest(raw), raw_sha256=digest(selected),
                    selector_sha256=digest(Path(__file__).read_bytes()), context_sha256=digest(context_bytes),
                    parent_metadata_sha256=digest((parent/'capture-metadata.json').read_bytes()),
                    started_utc=metadata['started_utc'],
                    started_utc_meaning='Real host UTC for parent recording start (lower bound on selected start); per-row host receipt UTC unavailable.',
                    duration_seconds=60, duration_basis='Preassigned 60 s device interval; actual sample span recorded separately.',
                    serial_closed=True, application_bytes_written=0, bytes_received=len(selected),
                    port=metadata['port'], baud=metadata['baud'], output_directory=str(child),
                    qualification='Pending existing analyser, boundary checks and independent physical observation')
        (tmp/'capture-metadata.json').write_text(json.dumps(info,indent=2)+'\n', encoding='utf-8')
        tmp.rename(child)
    emit({'window':str(child),**result})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    cmds = parser.add_subparsers(dest='cmd', required=True)
    for cmd in ('watch','inspect','export'):
        p = cmds.add_parser(cmd); p.add_argument('parent', type=Path)
        if cmd == 'export': p.add_argument('--context', type=Path, required=True)
    args = parser.parse_args(); parent = args.parent.resolve()
    if args.cmd == 'inspect': emit(inspect((parent/'serial-raw.bin').read_bytes()))
    elif args.cmd == 'watch': watch(parent)
    else: export(parent,args.context)


if __name__=='__main__':
    main()
