#!/usr/bin/env python3
"""Inspect original EV6 dSPACE MAT metadata and locate possible signal definitions.

Read-only. Does not alter vehicle dynamics, MAT recordings or existing results.
Usage: python ev6_source_provenance_audit.py
       python ev6_source_provenance_audit.py --root C:\\path\\to\\vehicle-dynamics
"""
from __future__ import annotations
import argparse
import csv
import re
from pathlib import Path
import zipfile

import h5py
import numpy as np

SIGNALS_OF_INTEREST = {
    'ActTqLF_Nm', 'ActTqLR_Nm', 'ActTqRF_Nm', 'ActTqRR_Nm',
    'ActSpLF_rpm', 'ActSpLR_rpm', 'ActSpRF_rpm', 'ActSpRR_rpm',
    'ActVehSp_kph', 'VEH_vEgo'
}
SKIP_DIRS = {'.git', '.venv', 'venv', 'node_modules', '__pycache__',
             'results', '.mypy_cache', '.pytest_cache'}
SEARCH_EXTS = {'.m', '.txt', '.md', '.xml', '.json', '.yaml', '.yml',
               '.py', '.sdf', '.rta', '.slx', '.mdl'}
TERMS = re.compile(r'ActTq(?:LF|LR|RF|RR)_Nm|CDLogging|Standards\.(?:sdf|rta)|coastdown|road.?load', re.I)
MAX_FILE_BYTES = 30_000_000
MAX_HITS_PER_FILE = 8


def mat_text(node):
    arr = np.asarray(node)
    if arr.dtype.kind in 'ui':
        return ''.join(chr(int(v)) for v in arr.ravel(order='F') if int(v) != 0)
    if arr.dtype.kind in 'SU':
        return ''.join(str(v) for v in arr.ravel(order='F'))
    return ''


def mat_ref_text(f, ref):
    try:
        return mat_text(f[ref]).strip('\x00')
    except (KeyError, OSError, TypeError):
        return ''


def scan_mat(path):
    with h5py.File(path, 'r') as f:
        if path.stem not in f:
            raise ValueError('Expected MAT root group named after file stem')
        g = f[path.stem]
        dt = mat_text(g['Description/General/DateTime'])
        origin = mat_text(g['Description/General/Origin'])
        times = g['X/Data']
        t_first, t_last = float(times[0, 0]), float(times[-1, 0])
        channel_rows = []
        for index in range(g['Y/Name'].shape[0]):
            fields = {}
            for key in ('Name', 'Description', 'Path', 'Device', 'Unit', 'Raster'):
                fields[key] = mat_ref_text(f, g['Y/' + key][index, 0])
            # Empty MATLAB char arrays may contain NULs.
            fields = {k: v.strip('\x00<>') if k == 'Name' else v.strip('\x00')
                      for k, v in fields.items()}
            channel_rows.append({
                'mat_file': path.name, 'channel_index': index, 'name': fields['Name'],
                'description': fields['Description'], 'unit_metadata': fields['Unit'],
                'signal_path': fields['Path'], 'device': fields['Device'],
                'raster': fields['Raster']
            })
        record = {
            'mat_file': path.name, 'recording_datetime': dt,
            'sample_count': times.shape[0], 'first_time_s': t_first,
            'last_time_s': t_last, 'channel_count': len(channel_rows),
            'source_software': origin.replace('\r\n', ' | ').replace('\n', ' | '),
            'has_four_torque_channels': all(
                name in {r['name'] for r in channel_rows}
                for name in ['ActTqLF_Nm', 'ActTqLR_Nm', 'ActTqRF_Nm', 'ActTqRR_Nm']
            ),
            'torque_channel_descriptions_supplied': any(
                r['description'].strip() for r in channel_rows
                if r['name'].startswith('ActTq')
            )
        }
    return record, channel_rows


def source_candidates(root):
    # Filter directories before descending. Never parse big MAT/data files as source code.
    for directory, dirs, filenames in __import__('os').walk(root):
        dirs[:] = [d for d in dirs if d not in SKIP_DIRS and not d.startswith('.tox')]
        for fname in filenames:
            p = Path(directory) / fname
            if p.suffix.lower() in SEARCH_EXTS and p.stat().st_size <= MAX_FILE_BYTES:
                yield p


def inspect_source(p):
    hits = []
    if p.suffix.lower() == '.slx':
        try:
            with zipfile.ZipFile(p) as z:
                for inner in z.namelist():
                    if not inner.endswith(('.xml', '.rels')) or not inner.startswith('simulink/'):
                        continue
                    if z.getinfo(inner).file_size > 4_000_000:
                        continue
                    raw = z.read(inner).decode('utf-8', 'replace')
                    for match in list(TERMS.finditer(raw))[:MAX_HITS_PER_FILE - len(hits)]:
                        hits.append((inner, raw[max(0, match.start()-75):match.end()+75].replace('\n',' ')))
                    if len(hits) >= MAX_HITS_PER_FILE:
                        break
        except (OSError, zipfile.BadZipFile):
            pass
    else:
        try:
            # Skip binary-like input, even if a file ends in .sdf or .rta.
            raw = p.read_bytes()
            if b'\x00' in raw[:4096]:
                return hits
            decoded = raw.decode('utf-8', 'replace')
            for lineno, line in enumerate(decoded.splitlines(), start=1):
                if TERMS.search(line):
                    hits.append((str(lineno), line.strip()[:230]))
                    if len(hits) >= MAX_HITS_PER_FILE:
                        break
        except (OSError, UnicodeError):
            pass
    return hits


def write_csv(path, rows, cols):
    with path.open('w', newline='', encoding='utf-8-sig') as f:
        writer = csv.DictWriter(f, fieldnames=cols, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path('.'))
    parser.add_argument('--no-source-search', action='store_true')
    args = parser.parse_args()
    root = args.root.resolve()
    output = root / 'results' / 'ev6_validation' / 'source_provenance'
    output.mkdir(parents=True, exist_ok=True)

    paths = sorted((root / 'data' / 'ev6_raw').glob('standards_test_08142026_00[1-4].mat'))
    paths += sorted(root.glob('standards_test_08142026_00[1-4].mat'))
    paths = list(dict.fromkeys(paths))
    if not paths:
        print('No original MAT files found in data/ev6_raw or project root.')
        print('Specify --root for the folder containing your vehicle-dynamics project.')
    records, channels = [], []
    for p in paths:
        try:
            rec, rows = scan_mat(p)
        except (OSError, ValueError, KeyError) as e:
            print(f'Could not inspect {p}: {e}')
            continue
        records.append(rec)
        channels.extend(rows)
        torques = [r for r in rows if r['name'] in SIGNALS_OF_INTEREST]
        print(f"{p.name}: {rec['channel_count']} channels, {rec['sample_count']:,} samples, "
              f"{rec['recording_datetime']}; torque descriptions supplied: "
              f"{rec['torque_channel_descriptions_supplied']}")
        for r in torques:
            print(f"  {r['name']}: path={r['signal_path']!r}; description={r['description']!r}; unit metadata={r['unit_metadata']!r}")

    if records:
        write_csv(output / 'mat_recording_manifest.csv', records, list(records[0]))
        write_csv(output / 'mat_channel_metadata.csv', channels, list(channels[0]))

    hits = []
    if not args.no_source_search:
        for p in source_candidates(root):
            # Do not search the audit script itself or flood output with its known strings.
            if p.resolve() == Path(__file__).resolve():
                continue
            for location, snippet in inspect_source(p):
                hits.append({'source_file': str(p.relative_to(root)),
                             'location': location, 'match_context': snippet})
        if hits:
            write_csv(output / 'source_signal_hits.csv', hits,
                      ['source_file','location','match_context'])
        print(f'\nOther source-file hits: {len(hits)}')
        for row in hits[:18]:
            print(f"  {row['source_file']} [{row['location']}]: {row['match_context'][:145]}")

    print('\nSaved reports to:', output)
    print('A source-text hit is a lead, NOT proof of torque location.')
    print('To establish wheel-side torque, locate the CDLogging signal origins in the original model.')
    print('Look for dynamometer road-load configuration, vehicle test mass and wheel torque calibration.')

if __name__ == '__main__':
    main()
