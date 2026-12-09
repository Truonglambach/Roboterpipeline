"""Bounded, ROS-independent observation records; seeking never issues commands."""

import csv
import json
import math
import os
import tempfile
from bisect import bisect_right
from copy import deepcopy
from pathlib import Path


MAX_FILE_BYTES = 32 * 1024 * 1024
MAX_DATA_BYTES = 24 * 1024 * 1024
MAX_PAYLOAD_BYTES = 1024 * 1024
JOINTS = tuple(f'joint_a{i}' for i in range(1, 7))


def finite_time(value):
    """Accept real nonnegative times, excluding bool and nonfinite JSON values."""
    try:
        valid = (not isinstance(value, bool) and isinstance(value, (int, float))
                 and math.isfinite(value) and value >= 0)
    except OverflowError:
        valid = False
    if not valid:
        raise ValueError('Eine endliche nichtnegative Zeit ist erforderlich.')
    return float(value)


def json_dict(value):
    """Copy a bounded JSON dictionary without invoking arbitrary object hooks."""
    if not isinstance(value, dict):
        raise ValueError('Aufzeichnungsdaten müssen ein JSON-Objekt sein.')
    nodes = 0

    def validate(item, depth=0):
        nonlocal nodes
        nodes += 1
        if depth > 20 or nodes > 100000:
            raise ValueError('Aufzeichnungsdaten sind zu tief oder zu umfangreich.')
        if item is None or isinstance(item, (str, bool)):
            return
        if isinstance(item, (int, float)):
            try:
                finite = math.isfinite(item)
            except OverflowError:
                finite = False
            if not finite:
                raise ValueError('NaN/Inf sind keine gültigen Aufzeichnungswerte.')
            return
        if isinstance(item, dict):
            if not all(isinstance(key, str) for key in item):
                raise ValueError('JSON-Schlüssel müssen Zeichenketten sein.')
            for child in item.values():
                validate(child, depth + 1)
            return
        if isinstance(item, (list, tuple)):
            for child in item:
                validate(child, depth + 1)
            return
        raise ValueError('Nicht unterstützter Aufzeichnungsdatentyp.')

    validate(value)
    rendered = json.dumps(value, ensure_ascii=False, allow_nan=False)
    size = len(rendered.encode('utf-8'))
    if size > MAX_PAYLOAD_BYTES:
        raise ValueError('Ein Aufzeichnungsdatensatz ist zu groß.')
    return json.loads(rendered), size


class Recording:
    """Retain the first bounded observations and explicitly count any truncation."""

    def __init__(self, max_frames=20000, max_events=5000):
        if any(isinstance(v, bool) or not isinstance(v, int) or v <= 0
               for v in (max_frames, max_events)):
            raise ValueError('Positive ganzzahlige Aufzeichnungsgrenzen erforderlich.')
        self.max_frames = min(max_frames, 20000)
        self.max_events = min(max_events, 5000)
        self.frames = []
        self.events = []
        self.metadata = {}
        self.active = False
        self.complete = False
        self.outcome = 'not_started'
        self.dropped_frames = self.dropped_events = 0
        self._start = self._last = 0.0
        self._bytes = 0
        self._metadata_bytes = 0

    def start(self, metadata, now):
        """Start a new record, never silently overwrite an active observation."""
        if self.active:
            raise RuntimeError('Aufzeichnung läuft bereits.')
        now = finite_time(now)
        metadata, size = json_dict(metadata)
        self.frames, self.events = [], []
        self.metadata = metadata
        self.active = True
        self.complete = False
        self.outcome = 'recording'
        self.dropped_frames = self.dropped_events = 0
        self._start = self._last = now
        self._bytes = size
        self._metadata_bytes = size

    def update_metadata(self, updates):
        """Account for lazily obtained model provenance within the same byte budget."""
        updates, _ = json_dict(updates)
        merged, size = json_dict({**self.metadata, **updates})
        total = self._bytes - self._metadata_bytes + size
        if total > MAX_DATA_BYTES:
            raise ValueError('Modellmetadaten überschreiten das Aufzeichnungslimit.')
        self.metadata = merged
        self._metadata_bytes, self._bytes = size, total

    def _elapsed(self, now):
        if not self.active:
            raise RuntimeError('Keine aktive Aufzeichnung.')
        now = finite_time(now)
        if now < self._last:
            raise ValueError('Die Aufzeichnungszeit darf nicht rückwärts laufen.')
        return now - self._start

    def _append(self, records, limit, payload, now, kind=None):
        elapsed = self._elapsed(now)
        payload, size = json_dict(payload)
        self._last = float(now)
        if len(records) >= limit or self._bytes + size > MAX_DATA_BYTES:
            if kind is None:
                self.dropped_frames += 1
            else:
                self.dropped_events += 1
            return False
        record = {'t': elapsed, 'payload': payload}
        if kind is not None:
            record['kind'] = kind
        records.append(record)
        self._bytes += size
        return True

    def sample(self, payload, now):
        """Capture one independent observation; false means the retention cap was hit."""
        return self._append(self.frames, self.max_frames, payload, now)

    def event(self, kind, payload, now):
        """Retain a named event at its actual local observation time."""
        if not isinstance(kind, str) or not kind or len(kind) > 128:
            raise ValueError('Kurzer Ereignisname erforderlich.')
        return self._append(self.events, self.max_events, payload, now, kind)

    def stop(self, now, outcome):
        """End observation; the outcome is a label, never a physical-state claim."""
        self._elapsed(now)
        if not isinstance(outcome, str) or not outcome or len(outcome) > 256:
            raise ValueError('Kurze Ergebnisbeschreibung erforderlich.')
        self._last = float(now)
        self.outcome = outcome
        self.active = False
        self.complete = True

    @property
    def duration(self):
        """Observed relative duration, including a final stop timestamp."""
        return self._last - self._start

    def snapshot_at(self, elapsed):
        """Return the last retained frame at/before the cursor, without interpolation."""
        elapsed = finite_time(elapsed)
        index = bisect_right([frame['t'] for frame in self.frames], elapsed) - 1
        return deepcopy(self.frames[index]) if index >= 0 else None

    def _document(self):
        return {
            'schema_version': 1, 'metadata': self.metadata,
            'complete': self.complete, 'outcome': self.outcome,
            'duration': self.duration, 'frames': self.frames, 'events': self.events,
            'dropped_frames': self.dropped_frames, 'dropped_events': self.dropped_events,
        }

    def save(self, path):
        """Atomically save JSON; a file loaded later is always observational/inactive."""
        rendered = json.dumps(self._document(), ensure_ascii=False, allow_nan=False, indent=2)
        if len(rendered.encode('utf-8')) + 1 > MAX_FILE_BYTES:
            raise ValueError('Aufzeichnungsdatei überschreitet 32 MiB.')
        path = Path(path)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(
                    mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
                temporary = Path(stream.name)
                stream.write(rendered + '\n')
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, path)
        finally:
            if temporary is not None and temporary.exists():
                temporary.unlink()

    @classmethod
    def load(cls, path):
        """Validate a bounded schema and discard any authority to resume recording."""
        with Path(path).open('rb') as stream:
            raw = stream.read(MAX_FILE_BYTES + 1)
        if len(raw) > MAX_FILE_BYTES:
            raise ValueError('Aufzeichnungsdatei überschreitet 32 MiB.')
        try:
            document = json.loads(raw)
        except (ValueError, UnicodeError, RecursionError) as error:
            raise ValueError('Ungültige Aufzeichnungsdatei.') from error
        required = {'schema_version', 'metadata', 'complete', 'outcome', 'duration',
                    'frames', 'events', 'dropped_frames', 'dropped_events'}
        if (not isinstance(document, dict) or set(document) != required
                or type(document['schema_version']) is not int
                or document['schema_version'] != 1 or type(document['complete']) is not bool):
            raise ValueError('Unbekanntes Aufzeichnungsschema.')
        result = cls()
        result.metadata, result._bytes = json_dict(document['metadata'])
        result._metadata_bytes = result._bytes
        result._last = finite_time(document['duration'])
        if (not isinstance(document['outcome'], str) or not document['outcome']
                or len(document['outcome']) > 256):
            raise ValueError('Ungültiges Aufzeichnungsergebnis.')
        result.outcome = document['outcome']
        result.complete = document['complete']
        for key, cap in (('frames', result.max_frames), ('events', result.max_events)):
            records = document[key]
            if not isinstance(records, list) or len(records) > cap:
                raise ValueError('Zu viele oder ungültige Aufzeichnungsdatensätze.')
            previous = 0.0
            for record in records:
                fields = {'t', 'payload'} | ({'kind'} if key == 'events' else set())
                if not isinstance(record, dict) or set(record) != fields:
                    raise ValueError('Ungültiges Datensatzschema.')
                timestamp = finite_time(record['t'])
                if not previous <= timestamp <= result.duration:
                    raise ValueError('Ungültige Zeitfolge in Aufzeichnung.')
                previous = timestamp
                payload, size = json_dict(record['payload'])
                result._bytes += size
                if result._bytes > MAX_DATA_BYTES:
                    raise ValueError('Aufzeichnungsdaten überschreiten das Speicherlimit.')
                if key == 'events' and (not isinstance(record['kind'], str)
                                        or not record['kind'] or len(record['kind']) > 128):
                    raise ValueError('Ungültiger Ereignisname.')
                getattr(result, key).append(dict(record, payload=payload))
        for key in ('dropped_frames', 'dropped_events'):
            count = document[key]
            if type(count) is not int or count < 0:
                raise ValueError('Ungültiger Kürzungszähler.')
            setattr(result, key, count)
        return result

    def export_csv(self, path):
        """Export finite canonical arm values; no formulas or arbitrary payload cells."""
        with Path(path).open('w', encoding='utf-8', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t_seconds', *[name + '_rad' for name in JOINTS]])
            for frame in self.frames:
                positions = frame['payload'].get('positions', {})
                if not isinstance(positions, dict):
                    positions = {}
                row = [frame['t']]
                for name in JOINTS:
                    value = positions.get(name)
                    finite = type(value) in (int, float) and math.isfinite(value)
                    row.append(value if finite else '')
                writer.writerow(row)
