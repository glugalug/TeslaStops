#!/usr/bin/env python3
"""
tesla_stops.py - build one video from only the stationary parts of Tesla dashcam footage, or only
the hard acceleration, with speed, time, location and heading burned in.

    python tesla_stops.py S:\\TeslaCam\\RecentClips --dry-run     (list the stops, encode nothing)
    python tesla_stops.py S:\\TeslaCam\\RecentClips -o stops.mp4 --camera all
    python tesla_stops.py S:\\TeslaCam\\RecentClips --from "2026-12-18 15:00" --to 2026-12-19
    python tesla_stops.py S:\\TeslaCam\\RecentClips --accel 3 --accel-window 0.6 --pad 3
    python tesla_stops.py S:\\TeslaCam -r -o stops.mp4          (search subfolders too)

Needs Python 3.9+ and ffmpeg (on PATH, or `pip install imageio-ffmpeg`). No other packages.

Telemetry is the per-frame SEI data documented at https://github.com/teslamotors/dashcam
(firmware 2025.44.25 or later, HW3 or above). Source files are only ever read.
"""
import argparse
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, field, replace
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import List, Optional

CAMERAS = ("front", "back", "left_repeater", "right_repeater", "left_pillar", "right_pillar")
CLIP_RE = re.compile(r"(\d{4}-\d\d-\d\d_\d\d-\d\d-\d\d)-(%s)\.mp4" % "|".join(CAMERAS), re.I)
GEAR_PARK = 0
MAX_JOIN_GAP = 3.0      # s; clips closer together than this are one continuous recording
MAX_SEI_GAP = 1.0       # s; a telemetry dropout this short is bridged if stopped on both sides
MAX_BLIP = 0.25         # s; a speed blip this short, under twice the limit, doesn't end a stop
RANGE_MARGIN = timedelta(minutes=3)     # see load_clips
MP4_EPOCH = datetime(1904, 1, 1, tzinfo=timezone.utc)
COMPASS = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")


class ClipError(Exception):
    """The clip can't be used; the message says why."""


# ---------------------------------------------------------------- telemetry

@dataclass(frozen=True)
class Telemetry:
    speed: float = 0.0               # m/s
    gear: int = GEAR_PARK
    lat: Optional[float] = None
    lon: Optional[float] = None
    heading: Optional[float] = None  # degrees clockwise from north
    approx: bool = False             # position came from event.json
    right: float = 0.0               # sideways acceleration, m/s^2 (positive in a right turn)
    forward: float = 0.0             # m/s^2 (negative when braking)
    sei: Optional[tuple] = field(default=None, compare=False)   # (path, offset, size) of the NAL


def _varint(buf, pos):
    value = shift = 0
    while True:
        byte = buf[pos]
        pos += 1
        value |= (byte & 0x7F) << shift
        if not byte & 0x80:
            return value, pos
        shift += 7
        if shift > 63:
            raise ValueError("bad varint")


def decode_sei_metadata(buf: bytes) -> Telemetry:
    """Decode the fields we need from a SeiMetadata protobuf (see dashcam.proto).

    proto3 omits fields that equal zero, so an absent speed really means 0 m/s.
    """
    f, pos = {}, 0
    while pos < len(buf):
        key, pos = _varint(buf, pos)
        num, wire = key >> 3, key & 7
        if wire == 0:
            f[num], pos = _varint(buf, pos)
        elif wire == 1:
            f[num], pos = struct.unpack_from("<d", buf, pos)[0], pos + 8
        elif wire == 5:
            f[num], pos = struct.unpack_from("<f", buf, pos)[0], pos + 4
        elif wire == 2:
            size, pos = _varint(buf, pos)
            pos += size
        else:
            raise ValueError("unexpected wire type")
    if pos != len(buf):
        raise ValueError("truncated message")
    lat, lon = f.get(11, 0.0), f.get(12, 0.0)
    fix = (lat or lon) and math.isfinite(lat) and math.isfinite(lon)
    heading = f.get(13, 0.0)
    return Telemetry(
        speed=f.get(4, 0.0), gear=f.get(2, 0),
        lat=lat if fix else None, lon=lon if fix else None,
        heading=heading % 360 if fix and math.isfinite(heading) else None,
        # Tesla's x axis points right and y backward, checked against changes in speed and
        # heading. Gravity is already removed. The vertical axis, z, is mostly bumps: not used.
        right=f.get(14, 0.0), forward=-f.get(15, 0.0))


def parse_sei_nal(nal: bytes) -> Optional[Telemetry]:
    """Tesla's payload is: 06 05 <size> 42.. 69 <protobuf> 80, same rule as sei_extractor.py."""
    if len(nal) < 6 or nal[0] & 0x1F != 6 or nal[1] != 5:
        return None
    i = 3
    while i < len(nal) and nal[i] == 0x42:
        i += 1
    if i == 3 or i >= len(nal) - 1 or nal[i] != 0x69:
        return None
    out, zeros = bytearray(), 0
    for b in nal[i + 1:-1]:                       # drop H.264 emulation-prevention bytes
        if zeros >= 2 and b == 3:
            zeros = 0
            continue
        out.append(b)
        zeros = zeros + 1 if b == 0 else 0
    try:
        return decode_sei_metadata(bytes(out))
    except (ValueError, IndexError, struct.error):
        return None


# ---------------------------------------------------------------- MP4 parsing

def _boxes(buf, pos, end):
    while pos + 8 <= end:
        size, kind = struct.unpack_from(">I4s", buf, pos)
        head = 8
        if size == 1:
            size, head = struct.unpack_from(">Q", buf, pos + 8)[0], 16
        elif size == 0:
            size = end - pos
        if size < head or pos + size > end:
            return
        yield kind, pos + head, pos + size
        pos += size


def _child(buf, span, *path):
    for name in path:
        for kind, a, b in _boxes(buf, *span):
            if kind == name:
                span = (a, b)
                break
        else:
            return None
    return span


def _read_moov(fp, file_size):
    pos = 0
    while pos + 8 <= file_size:
        fp.seek(pos)
        size, kind = struct.unpack(">I4s", fp.read(8))
        head = 8
        if size == 1:
            size, head = struct.unpack(">Q", fp.read(8))[0], 16
        elif size == 0:
            size = file_size - pos
        if size < head or pos + size > file_size:
            break
        if kind == b"moov":
            return fp.read(size - head)
        pos += size
    raise ClipError("incomplete MP4 (recording was cut off)")


@dataclass
class VideoInfo:
    width: int
    height: int
    created: Optional[datetime]
    pts: List[float]                        # seconds from the first frame, in display order
    duration: float
    telemetry: List[Optional[Telemetry]]    # one entry per frame
    reordered: bool = False                 # has B-frames
    skip: int = 0                           # opening frames that can't be decoded


def read_video(path: Path) -> VideoInfo:
    """Read frame times and per-frame telemetry without decoding any video."""
    try:
        with open(path, "rb", buffering=4096) as fp:
            return _read_video(fp, path.stat().st_size, str(path))
    except (struct.error, IndexError, ZeroDivisionError, TypeError) as e:
        raise ClipError("damaged MP4 (%s)" % e) from e


def _read_video(fp, file_size, name) -> VideoInfo:
    moov = _read_moov(fp, file_size)
    root = (0, len(moov))

    created = None
    a, _ = _child(moov, root, b"mvhd")
    secs = struct.unpack_from(">Q" if moov[a] == 1 else ">I", moov, a + 4)[0]
    if secs:
        try:
            created = MP4_EPOCH + timedelta(seconds=secs)
        except OverflowError:
            pass

    for kind, a, b in _boxes(moov, *root):
        if kind != b"trak":
            continue
        hdlr = _child(moov, (a, b), b"mdia", b"hdlr")
        if hdlr and moov[hdlr[0] + 8:hdlr[0] + 12] == b"vide":
            trak = (a, b)
            break
    else:
        raise ClipError("no video track")

    a, _ = _child(moov, trak, b"mdia", b"mdhd")
    timescale = struct.unpack_from(">I", moov, a + (20 if moov[a] == 1 else 12))[0]
    stbl = _child(moov, trak, b"mdia", b"minf", b"stbl")

    def table(name, fmt):
        span = _child(moov, stbl, name)
        if not span:
            return None
        n = struct.unpack_from(">I", moov, span[0] + 4)[0]
        step = struct.calcsize(fmt)
        return [struct.unpack_from(fmt, moov, span[0] + 8 + i * step) for i in range(n)]

    stsd = _child(moov, stbl, b"stsd")
    codec, a, b = next(_boxes(moov, stsd[0] + 8, stsd[1]))
    if codec not in (b"avc1", b"avc3"):
        raise ClipError("unsupported codec %s" % codec.decode("latin1"))
    width, height = struct.unpack_from(">HH", moov, a + 24)
    avcc = _child(moov, (a + 78, b), b"avcC")
    len_size = (moov[avcc[0] + 4] & 3) + 1

    a, _ = _child(moov, stbl, b"stsz")
    fixed, count = struct.unpack_from(">II", moov, a + 4)
    sizes = [fixed] * count if fixed else struct.unpack_from(">%dI" % count, moov, a + 12)
    chunks = [c[0] for c in table(b"stco", ">I") or table(b"co64", ">Q") or []]
    stsc = table(b"stsc", ">III")
    if not count or not chunks:
        raise ClipError("no video frames")

    # decode-order timestamps, plus composition offsets if the encoder used B-frames
    dts, t = [], 0
    for n, delta in table(b"stts", ">II"):
        for _ in range(n):
            dts.append(t)
            t += delta
    shift = [o for n, o in table(b"ctts", ">Ii") or [] for _ in range(n)] or [0] * count

    # sample -> file offset
    offsets, si = [], 0
    for ci, chunk in enumerate(chunks, 1):
        while si + 1 < len(stsc) and stsc[si + 1][0] <= ci:
            si += 1
        pos = chunk
        for _ in range(stsc[si][1]):
            if len(offsets) == count:
                break
            offsets.append(pos)
            pos += sizes[len(offsets) - 1]

    n = min(count, len(offsets), len(dts), len(shift))
    while n and offsets[n - 1] + sizes[n - 1] > file_size:
        n -= 1                                # frames lost because the file was cut short
    if not n:
        raise ClipError("no complete frames")
    t = dts[n] if n < len(dts) else t
    frames = []
    for i in range(n):
        frames.append((dts[i] + shift[i], _frame_telemetry(fp, offsets[i], sizes[i], len_size, name)))
    # Some clips start mid-stream: nothing before the first keyframe can be decoded.
    sync = table(b"stss", ">I")
    key = sync[0][0] - 1 if sync else 0
    key_time = dts[key] + shift[key] if key < n else 0
    skip = sum(fr[0] < key_time for fr in frames) if key else 0
    frames.sort(key=lambda fr: fr[0])
    first = frames[0][0]
    pts = [(p - first) / timescale for p, _ in frames]
    return VideoInfo(width, height, created, pts, t / timescale, [m for _, m in frames],
                     any(shift), skip)


def _frame_telemetry(fp, offset, size, len_size, name):
    """Walk the NAL units ahead of the picture data in one frame, looking for Tesla's SEI."""
    end = offset + size
    while offset + len_size + 2 <= end:
        fp.seek(offset)
        head = fp.read(len_size + 2)
        if len(head) < len_size + 2:
            return None
        nal_size = int.from_bytes(head[:len_size], "big")
        kind = head[len_size] & 0x1F
        if 1 <= kind <= 5:                        # picture data; the SEI always precedes it
            return None
        if kind == 6 and head[len_size + 1] == 5 and nal_size <= 4096:
            meta = parse_sei_nal(head[len_size:] + fp.read(nal_size - 2))
            if meta:
                return replace(meta, sei=(name, offset + len_size, nal_size))
        offset += len_size + nal_size
    return None


# ---------------------------------------------------------------- timeline

@dataclass
class Clip:
    path: Path
    info: VideoInfo
    local: datetime                         # wall-clock start
    utc: datetime
    offset: Optional[timedelta]             # local - UTC, if the file reveals it
    keep: List[bool] = field(default_factory=list)
    shown: List[Optional[Telemetry]] = field(default_factory=list)
    barred: List[bool] = field(default_factory=list)    # left out on purpose; never padding
    hot: List[bool] = field(default_factory=list)       # over the --accel threshold
    used: float = 0.0                       # seconds of the clip inside the date range

    @property
    def end(self):
        return self.utc + timedelta(seconds=self.info.duration)


@dataclass
class Segment:
    clip: Clip
    first: int                              # frame indexes, inclusive
    last: int

    @property
    def seconds(self):
        pts = self.clip.info.pts
        end = pts[self.last + 1] if self.last + 1 < len(pts) else self.clip.info.duration
        return end - pts[self.first]


def utc_offset(local: datetime, created: Optional[datetime]) -> Optional[timedelta]:
    """File names are local time and the MP4 header is UTC, so the difference is the time zone."""
    if not created:
        return None
    diff = (local - created.replace(tzinfo=None)).total_seconds()
    snapped = round(diff / 900) * 900
    if abs(diff - snapped) > 90 or abs(snapped) > 14 * 3600:
        return None
    return timedelta(seconds=snapped)


def nearest_telemetry(info: VideoInfo, donor: VideoInfo) -> List[Optional[Telemetry]]:
    """Match another camera's telemetry to this camera's frames by time."""
    out, j = [], 0
    for t in info.pts:
        while j + 1 < len(donor.pts) and abs(donor.pts[j + 1] - t) <= abs(donor.pts[j] - t):
            j += 1
        out.append(donor.telemetry[j] if abs(donor.pts[j] - t) <= 0.1 else None)
    return out


def load_clips(folder: Path, camera: str, warn, recursive: bool = False,
               since: Optional[datetime] = None, until: Optional[datetime] = None,
               park_context: bool = True) -> List[Clip]:
    """Read one camera's clips, in time order.

    With a date range, clips well outside it aren't opened, except as many on each side as it
    takes to reach one with the car in gear. Those show whether the car was already parked at the
    edge of the range, and for how long. park_context=False skips those.
    """
    files = []
    for path in sorted(folder.rglob("*") if recursive else folder.iterdir()):
        m = CLIP_RE.fullmatch(path.name)
        if m and m[2].lower() == camera:
            try:
                files.append((datetime.strptime(m[1], "%Y-%m-%d_%H-%M-%S"), m[1], path))
            except ValueError as e:
                warn("skipped %s: %s" % (path, e))
    files.sort(key=lambda f: f[0])

    clips, seen, silent = [], set(), set()

    def load(local, stem, path) -> Optional[Clip]:
        try:
            info = read_video(path)
        except (ClipError, OSError) as e:
            warn("skipped %s: %s" % (path, e))
            return None
        key = (local, info.created)
        if key in seen:                       # same clip in RecentClips and SavedClips
            return None
        seen.add(key)
        if not any(info.telemetry):
            # every camera normally carries the telemetry; ask one other before giving up
            sibling = path.with_name("%s-%s.mp4" % (stem, "back" if camera == "front" else "front"))
            if sibling not in silent and sibling.exists():
                try:
                    donor = read_video(sibling)
                    if any(donor.telemetry):
                        info.telemetry = nearest_telemetry(info, donor)
                    else:
                        silent.add(sibling)
                except (ClipError, OSError):
                    pass
        offset = utc_offset(local, info.created)
        if offset is not None:
            # The header is the better clock: file names have been seen 19 s off.
            utc, local = info.created, info.created.replace(tzinfo=None) + offset
        else:
            utc = local.astimezone(timezone.utc)
        clip = Clip(path, info, local, utc, offset)
        clips.append(clip)
        print("\rReading telemetry: %d clips" % len(clips), end="", file=sys.stderr, flush=True)
        return clip

    times = [f[0] for f in files]
    # the margin covers clip length and file names that are a little off
    first = bisect_left(times, since - RANGE_MARGIN) if since else 0
    last = bisect_left(times, until + RANGE_MARGIN) if until else len(files)
    if first < last:
        for f in files[first:last]:
            load(*f)
        for outward in (reversed(files[:first]), files[last:]) if park_context else ():
            for f in outward:
                clip = load(*f)
                if clip and any(m and m.gear != GEAR_PARK for m in clip.info.telemetry):
                    break
    if clips:
        print(file=sys.stderr)
    clips.sort(key=lambda c: c.utc)
    return clips


def limit_to_range(clips: List[Clip], since: Optional[datetime],
                   until: Optional[datetime]) -> List[Clip]:
    """Drop frames outside the range, by the time shown in the overlay, and clips left empty."""
    inside = []
    for clip in clips:
        pts = clip.info.pts
        a = bisect_left(pts, (since - clip.local).total_seconds()) if since else 0
        b = bisect_left(pts, (until - clip.local).total_seconds()) if until else len(pts)
        if a < b:
            clip.keep[:a] = [False] * a
            clip.keep[b:] = [False] * (len(pts) - b)
            clip.barred[:a] = [True] * a
            clip.barred[b:] = [True] * (len(pts) - b)
            clip.used = (pts[b] if b < len(pts) else clip.info.duration) - pts[a]
            inside.append(clip)
    return inside


def event_location(clip: Clip) -> Telemetry:
    """Sentry/saved event folders carry an approximate position in event.json."""
    try:
        data = json.loads((clip.path.parent / "event.json").read_text("utf-8"))
        lat, lon = float(data["est_lat"]), float(data["est_lon"])
        if lat or lon:
            return Telemetry(lat=lat, lon=lon, approx=True)
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return Telemetry()


@dataclass
class ParkedPeriod:
    begin: datetime                         # wall clock, for display
    start: float                            # UTC seconds
    end: float
    place: Telemetry
    runs: list = field(default_factory=list)    # [clip, first frame, last frame]


def parked_periods(clips: List[Clip]) -> List[ParkedPeriod]:
    """Each time the car was left in Park, until it was next in gear.

    Length is wall-clock time, so a pause in recording while parked still counts. Being somewhere
    else after such a pause means an unrecorded drive, which starts a new period.
    """
    def moved(a, b):
        return (a.lat is not None and b.lat is not None and not a.approx and not b.approx
                and math.hypot(a.lat - b.lat,
                               (a.lon - b.lon) * math.cos(math.radians(a.lat))) > 0.001)  # ~110 m

    periods: List[ParkedPeriod] = []
    current = None
    for clip in clips:
        base = clip.utc.timestamp()
        for k, m in enumerate(clip.shown):
            if m is None:
                continue
            if m.gear != GEAR_PARK:
                current = None
                continue
            now = base + clip.info.pts[k]
            if current is None or moved(current.place, m):
                current = ParkedPeriod(clip.local + timedelta(seconds=clip.info.pts[k]),
                                       now, now, m)
                periods.append(current)
            current.end = max(current.end, now)
            run = current.runs[-1] if current.runs else None
            if run and run[0] is clip and run[2] == k - 1:
                run[2] = k
            else:
                current.runs.append([clip, k, k])
    return periods


def drop_repeats(clips: List[Clip]) -> None:
    """Two differently named clips can cover the same minute; show that time once.

    Also drops opening frames that can't be decoded.
    """
    covered = None            # latest moment already covered by an earlier clip
    for clip in clips:
        clip.keep[:clip.info.skip] = [False] * clip.info.skip
        overlap = (covered - clip.utc).total_seconds() if covered else 0
        for k, t in enumerate(clip.info.pts):
            if overlap > MAX_JOIN_GAP and t < overlap:
                clip.keep[k], clip.barred[k] = False, True
        covered = max(covered, clip.end) if covered else clip.end


def mark_stationary(clips: List[Clip], max_speed: float, include_missing: bool,
                    max_parked: Optional[float] = None) -> List[ParkedPeriod]:
    """Fill clip.keep and clip.shown for every frame.

    Parked periods of max_parked seconds or more are left out, and returned.
    """
    def stopped(m):
        return math.isfinite(m.speed) and abs(m.speed) <= max_speed

    def fill(clip, i, j, m):
        clip.keep[i:j] = [True] * (j - i)
        clip.shown[i:j] = [m] * (j - i)

    # Tesla writes no telemetry for most of the time a car is parked. Footage without any is
    # known to be parked if it runs on from, or leads straight up to, telemetry showing Park.
    parked = None             # last telemetry, while the car is known to have been left in Park
    waiting = []              # frames without telemetry since the recording began
    started = False           # telemetry seen since the recording began
    prev_end = None
    for clip in clips:
        pts, tel = clip.info.pts, clip.info.telemetry
        if prev_end is None or (clip.utc - prev_end).total_seconds() > MAX_JOIN_GAP:
            parked, waiting, started = None, [], False
        prev_end = clip.end
        fallback = event_location(clip) if include_missing and not any(tel) else None
        n, i = len(pts), 0
        clip.keep, clip.shown, clip.barred = [False] * n, list(tel), [False] * n
        while i < n:
            if tel[i]:
                clip.keep[i] = stopped(tel[i])
                parked = tel[i] if clip.keep[i] and tel[i].gear == GEAR_PARK else None
                if not started and parked:
                    for run in waiting:
                        fill(*run, parked)
                started, waiting = True, []
                i += 1
                continue
            j = i
            while j < n and not tel[j]:
                j += 1
            before, after = tel[i - 1] if i else None, tel[j] if j < n else None
            if before and after and pts[j] - pts[i - 1] <= MAX_SEI_GAP:
                if stopped(before) and stopped(after):
                    fill(clip, i, j, before)
            elif parked:
                fill(clip, i, j, parked)
            else:
                if fallback:
                    fill(clip, i, j, fallback)
                if not started:
                    waiting.append((clip, i, j))
            i = j

        # the car rocking on its brakes can read just over the limit for a few frames
        i = 0
        while i < n:
            j = i
            while j < n and not clip.keep[j]:
                j += 1
            if (0 < i < j < n and pts[j] - pts[i] <= MAX_BLIP
                    and all(m and abs(m.speed) <= 2 * max_speed for m in tel[i:j])):
                clip.keep[i:j] = [True] * (j - i)
            i = j + 1

    drop_repeats(clips)
    if max_parked is None:
        return []
    dropped = [p for p in parked_periods(clips) if p.end - p.start >= max_parked]
    for period in dropped:
        for clip, first, last in period.runs:
            clip.keep[first:last + 1] = [False] * (last + 1 - first)
            clip.barred[first:last + 1] = [True] * (last + 1 - first)
    return dropped


@dataclass
class Burst:
    """A window whose average acceleration is over the threshold."""
    clip: Clip                              # where the window's first frame is
    frame: int
    average: float                          # mean magnitude, m/s^2
    right: float                            # mean of each direction
    forward: float


def mark_acceleration(clips: List[Clip], threshold: float, window: float) -> List[Burst]:
    """Keep every frame inside any window whose average acceleration is above the threshold.

    The magnitude combines forward, backward and sideways acceleration. Averages are weighted by
    time, as frames are unevenly spaced, and windows run on across clip files.
    """
    bursts: List[Burst] = []

    def scan(run):
        """run: (time, clip, frame, telemetry) with no long gaps"""
        times = [r[0] for r in run]
        if times[-1] - times[0] < window:
            return
        values = [(math.hypot(r[3].right, r[3].forward), r[3].right, r[3].forward) for r in run]
        total = [(0.0, 0.0, 0.0)]           # integral from the first frame to each frame
        for i in range(1, len(run)):
            dt = times[i] - times[i - 1]
            total.append(tuple(c + (a + b) / 2 * dt
                               for c, a, b in zip(total[-1], values[i - 1], values[i])))

        def integral(t):
            i = min(max(bisect_right(times, t) - 1, 0), len(times) - 2)
            dt, span = t - times[i], times[i + 1] - times[i]
            return [c + a * dt + (b - a) * dt * dt / (2 * span) if span else c
                    for c, a, b in zip(total[i], values[i], values[i + 1])]

        starts = [t for t in times if t + window <= times[-1]]
        starts += [t - window for t in times if t - window >= times[0]]
        done = 0                            # frames before this are already kept
        for start in sorted(starts):
            mean = [(b - a) / window for a, b in zip(integral(start), integral(start + window))]
            if mean[0] <= threshold:
                continue
            first = bisect_left(times, start - 1e-9)
            last = bisect_right(times, start + window + 1e-9)
            bursts.append(Burst(run[first][1], run[first][2], *mean))
            for _, clip, k, _ in run[max(first, done):last]:
                clip.keep[k] = True
            done = max(done, last)

    run, prev, base = [], None, 0.0
    for clip in clips:
        n = len(clip.info.pts)
        clip.keep, clip.shown, clip.barred = [False] * n, list(clip.info.telemetry), [False] * n
        # clip start times are whole seconds, so place a clip that carries straight on from the
        # one before by that one's length instead
        if prev and abs((clip.utc - prev.end).total_seconds()) <= MAX_JOIN_GAP:
            base += prev.info.duration
        else:
            if run:
                scan(run)
            run, base = [], 0.0
        for k, (t, m) in enumerate(zip(clip.info.pts, clip.info.telemetry)):
            if m and math.isfinite(m.right) and math.isfinite(m.forward):
                if run and base + t - run[-1][0] > MAX_SEI_GAP:
                    scan(run)
                    run = []
                run.append((base + t, clip, k, m))
        prev = clip
    if run:
        scan(run)
    # include frames without telemetry that fall inside a kept stretch
    for clip in clips:
        known = None
        for k, m in enumerate(clip.info.telemetry):
            if m:
                if known is not None and clip.keep[known] and clip.keep[k]:
                    if clip.info.pts[k] - clip.info.pts[known] <= MAX_SEI_GAP:
                        clip.keep[known:k] = [True] * (k - known)
                known = k
        clip.hot = list(clip.keep)
    fill_shown(clips)
    drop_repeats(clips)
    return bursts


def burst_text(b: Burst) -> str:
    """Peak average and its main direction."""
    if abs(b.forward) >= abs(b.right):
        way = "braking" if b.forward < 0 else "speeding up"
    else:
        way = "turning right" if b.right > 0 else "turning left"
    return "%4.1f m/s2 %s" % (b.average, way)


def find_stops(clips: List[Clip], min_seconds: float) -> List[List[Segment]]:
    """Group kept frames into stops. A stop may run across several one-minute clips."""
    stops: List[List[Segment]] = []
    for clip in clips:
        n, i = len(clip.keep), 0
        while i < n:
            if not clip.keep[i]:
                i += 1
                continue
            j = i
            while j + 1 < n and clip.keep[j + 1]:
                j += 1
            seg = Segment(clip, i, j)
            tail = stops[-1][-1] if stops else None
            if (tail and tail.clip is not clip and i <= clip.info.skip
                    and tail.last == len(tail.clip.keep) - 1
                    and (clip.utc - tail.clip.end).total_seconds() <= MAX_JOIN_GAP):
                stops[-1].append(seg)
            else:
                stops.append([seg])
            i = j + 1
    return [s for s in stops if sum(x.seconds for x in s) >= min_seconds]


def drop_unparked_stops(clips: List[Clip]) -> None:
    """Leave out stops made entirely in gear, such as red lights and stop signs."""
    for stop in find_stops(clips, 0):
        if not any(m.gear == GEAR_PARK for s in stop for m in s.clip.shown[s.first:s.last + 1] if m):
            for s in stop:
                s.clip.keep[s.first:s.last + 1] = [False] * (s.last + 1 - s.first)


def pad_stops(clips: List[Clip], stops: List[List[Segment]], before: float,
              after: float) -> List[List[Segment]]:
    """Add up to `before` and `after` seconds of footage around each stop.

    Padding runs on into neighbouring clips, but ends at a break in the recording and at footage
    that was left out on purpose: long parks, anything outside the date range, and repeats. Stops
    whose padding meets become one.
    """
    if not before and not after:
        return stops
    index = {id(c): i for i, c in enumerate(clips)}
    for clip in clips:
        clip.keep = [False] * len(clip.keep)

    def extend(clip, k, step, seconds):
        origin = clip.utc.timestamp() + clip.info.pts[k]
        while True:
            k += step
            if not 0 <= k < len(clip.keep):
                i = index[id(clip)] + step
                if not 0 <= i < len(clips):
                    return
                early, late = (clip, clips[i]) if step > 0 else (clips[i], clip)
                if (late.utc - early.end).total_seconds() > MAX_JOIN_GAP:
                    return
                clip = clips[i]
                k = 0 if step > 0 else len(clip.keep) - 1
            if clip.barred[k]:
                return
            if k < clip.info.skip:
                continue
            if abs(clip.utc.timestamp() + clip.info.pts[k] - origin) > seconds + 1e-4:
                return
            clip.keep[k] = True

    for stop in stops:
        for seg in stop:
            seg.clip.keep[seg.first:seg.last + 1] = [True] * (seg.last + 1 - seg.first)
        if before:
            extend(stop[0].clip, stop[0].first, -1, before)
        if after:
            extend(stop[-1].clip, stop[-1].last, 1, after)

    fill_shown(clips)
    return find_stops(clips, 0)


def fill_shown(clips: List[Clip]) -> None:
    """Moving frames can lack telemetry: bridge brief dropouts, otherwise say it's unavailable."""
    for clip in clips:
        known = None
        for k, m in enumerate(clip.shown):
            if m:
                known = k
            elif clip.keep[k]:
                recent = known is not None and clip.info.pts[k] - clip.info.pts[known] <= MAX_SEI_GAP
                clip.shown[k] = clip.shown[known] if recent else Telemetry()


# ---------------------------------------------------------------- overlay

def location_text(m: Telemetry) -> str:
    if m.lat is None:
        return "Location unavailable"
    digits = 4 if m.approx else 6
    return "%.*f°%s  %.*f°%s%s" % (
        digits, abs(m.lat), "N" if m.lat >= 0 else "S",
        digits, abs(m.lon), "E" if m.lon >= 0 else "W",
        "  (approx.)" if m.approx else "")


def heading_text(m: Telemetry) -> str:
    if m.heading is None:
        return "Heading unavailable"
    return "Heading %03d° %s" % (round(m.heading) % 360, COMPASS[round(m.heading / 45) % 8])


def speed_text(m: Telemetry) -> str:
    if m.sei is None or not math.isfinite(m.speed):     # no recorded telemetry behind it
        return "-- mph"
    return "%d mph" % round(abs(m.speed) * 3600 / 1609.344)


def zone_text(offset: Optional[timedelta]) -> str:
    if offset is None:
        return ""
    minutes = int(offset.total_seconds() // 60)
    h, m = divmod(abs(minutes), 60)
    return "  UTC%s%d%s" % ("-" if minutes < 0 else "+", h, ":%02d" % m if m else "")


FAST_REFRESH = 5           # times a second that speed and acceleration can change


def accel_texts(seg: Segment, threshold: Optional[float] = None) -> List[str]:
    """The acceleration line for each frame: the average over each 1/FAST_REFRESH second.

    With a threshold, frames in a stretch found by --accel get the total in red, along with any
    single direction that is over the threshold by itself.
    """
    pts, tel, hot = seg.clip.info.pts, seg.clip.info.telemetry, seg.clip.hot
    texts, i, held, held_at = [], seg.first, None, 0.0

    def line(values, red):
        if values is None:
            return "Accel unavailable"
        forward, right, total = values
        return "Accel  fwd %s  right %s  total %s m/s²" % (
            highlight(signed(forward), red and abs(forward) > threshold),
            highlight(signed(right), red and abs(right) > threshold),
            highlight("%.1f" % total, red))

    while i <= seg.last:
        part, j = int(pts[i] * FAST_REFRESH), i
        while j <= seg.last and int(pts[j] * FAST_REFRESH) == part:
            j += 1
        have = [m for m in tel[i:j] if m]
        if have:
            right = sum(m.right for m in have) / len(have)
            forward = sum(m.forward for m in have) / len(have)
            held, held_at = (forward, right, math.hypot(right, forward)), pts[i]
        elif held and pts[i] - held_at > MAX_SEI_GAP:
            held = None
        texts += [line(held, bool(threshold and hot and hot[k])) for k in range(i, j)]
        i = j
    return texts


def highlight(text: str, on: bool) -> str:
    """Bright red and bold, as subtitle markup."""
    return r"{\b1\c&H0000FF&}%s{\r}" % text if on else text


def signed(value: float) -> str:
    """+1.2 or \u22121.2; a real minus sign is as wide as the plus, so the text doesn't jiggle."""
    return ("%+.1f" % (round(value, 1) + 0.0)).replace("-", "\u2212")


def strip_layout(tile_width: int, tile_height: int, accel: bool):
    """Text size and height of the strip between the front and back views in --tiled-gap."""
    size = max(12, round(min(tile_height * 0.045, tile_width / 28)))
    return size, round(size * (4.4 if accel else 3.2) / 2) * 2


def make_ass(seg: Segment, width: int, height: int, box=None, accel=False, strip=0,
             threshold=None) -> str:
    """Subtitle script. The text refreshes once per wall-clock second, but speed and
    acceleration FAST_REFRESH times a second.

    box = (x, y, w, h) puts the text in the bottom-left of that part of the frame instead. With
    strip, a text size, it is centred in the box, on fewer lines.
    """
    def stamp(t):
        cs = max(0, round(t * 100))
        return "%d:%02d:%02d.%02d" % (cs // 360000, cs // 6000 % 60, cs // 100 % 60, cs % 100)

    clip, pts = seg.clip, seg.clip.info.pts
    zero, events, last, part = pts[seg.first], [], None, None
    accel_lines = accel_texts(seg, threshold) if accel else None
    for i in range(seg.first, seg.last + 1):
        now = clip.local + timedelta(seconds=pts[i])
        second = now.replace(microsecond=0)
        if part != int(pts[i] * FAST_REFRESH):
            part, speed = int(pts[i] * FAST_REFRESH), speed_text(clip.shown[i])
        extra = [accel_lines[i - seg.first]] if accel else []
        if (second, speed, extra) == last:
            continue
        if last is None or second != last[0]:
            m = clip.shown[i]
            when = second.strftime("%Y-%m-%d  %H:%M:%S") + zone_text(clip.offset)
            place_now, heading = location_text(m), heading_text(m)
        where = ([when + "    " + speed, place_now + "    " + heading] if strip
                 else [when, place_now, heading + "    " + speed])
        last = (second, speed, extra)
        # switch halfway between two frames, so rounding to 1/100 s can't pick the wrong one
        start = 0.0 if i == seg.first else (pts[i] + pts[i - 1]) / 2 - zero
        events.append((start, r"\N".join(where + extra)))
    bx, by, bw, bh = box or (0, 0, width, height)
    size = max(14, round(bh * 0.03))
    pad, margin = round(size * 0.4), round(size * 0.9)
    left, bottom = bx + margin, height - (by + bh) + margin
    place = ""
    if strip:
        size, pad = strip, 0
        place = r"{\an5\pos(%d,%d)}" % (bx + bw // 2, by + bh // 2)
    lines = [
        "[Script Info]", "ScriptType: v4.00+", "WrapStyle: 2", "ScaledBorderAndShadow: yes",
        "PlayResX: %d" % width, "PlayResY: %d" % height, "",
        "[V4+ Styles]",
        "Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, "
        "BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, "
        "BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding",
        "Style: D,Arial,%d,&H00FFFFFF,&H00FFFFFF,&H00000000,&H70000000,-1,0,0,0,100,100,0,0,"
        "4,0,%d,1,%d,%d,%d,1" % (size, pad, left, margin, bottom), "",
        "[Events]",
        "Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text"]
    ends = [e[0] for e in events[1:]] + [seg.seconds + 1]
    for (start, text), end in zip(events, ends):
        lines.append("Dialogue: 0,%s,%s,D,,0,0,0,,%s" % (stamp(start), stamp(end), place + text))
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------- encoding

def find_ffmpeg() -> str:
    exe = shutil.which("ffmpeg")
    if not exe:
        try:
            import imageio_ffmpeg
            exe = imageio_ffmpeg.get_ffmpeg_exe()
        except ImportError:
            sys.exit("ffmpeg not found. Install it (winget install Gyan.FFmpeg) "
                     "or run: pip install imageio-ffmpeg")
    filters = subprocess.run([exe, "-hide_banner", "-filters"], capture_output=True, text=True)
    if not re.search(r"^\s*\S+\s+ass\s", filters.stdout, re.M):
        sys.exit("%s was built without libass, which draws the overlay. Use a full build." % exe)
    return exe


def encoder_args(name: str, quality: int) -> List[str]:
    q = str(quality)
    return ["-c:v", name] + {
        "h264_amf": ["-quality", "balanced", "-rc", "cqp", "-qp_i", q, "-qp_p", q, "-qp_b", q],
        "h264_nvenc": ["-preset", "p5", "-rc", "constqp", "-qp", q],
        "h264_qsv": ["-global_quality", q],
        "libx264": ["-preset", "veryfast", "-crf", q],
    }[name]


# Keep every frame at its own time. Without the finer clock, ffmpeg rounds times to an even frame
# rate, and the cameras' frames are unevenly spaced (10 to 43 ms is common).
KEEP_TIMING = ["-fps_mode", "passthrough", "-enc_time_base", "1:90000"]


def pick_encoder(ffmpeg, wanted, quality, width, height) -> str:
    """Use the first GPU encoder that really works at this frame size, else the CPU."""
    if wanted != "auto":
        return wanted
    for name in ("h264_amf", "h264_nvenc", "h264_qsv"):
        test = subprocess.run(
            [ffmpeg, "-v", "error", "-nostdin", "-f", "lavfi", "-i",
             "color=s=%dx%d:r=30:d=0.2" % (width, height), "-pix_fmt", "yuv420p"]
            + KEEP_TIMING + encoder_args(name, quality) + ["-f", "null", "-"], capture_output=True)
        if test.returncode == 0:
            return name
    return "libx264"


def input_args(path: Path, info: VideoInfo) -> List[str]:
    """Tesla's edit list hides the last frame of each clip, so have ffmpeg ignore it. Files with
    reordered frames need theirs for correct start times (Tesla's have none)."""
    whole = [] if info.reordered else ["-ignore_editlist", "1"]
    return whole + ["-i", str(path.resolve())]


def run_ffmpeg(cmd, cwd):
    done = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, errors="replace")
    if done.returncode:
        raise RuntimeError("ffmpeg failed:\n" + done.stderr.strip()[-2000:])


def render(stops, out: Path, ffmpeg, encoder, quality, max_height, accel=False,
           threshold=None) -> None:
    segments = [s for stop in stops for s in stop]
    clips = list({id(s.clip): s.clip for s in segments}.values())
    width, height = max(((c.info.width, c.info.height) for c in clips), key=lambda d: d[0] * d[1])
    if max_height and height > max_height:
        width, height = width * max_height / height, max_height
    width, height = round(width / 2) * 2, round(height / 2) * 2
    encoder = pick_encoder(ffmpeg, encoder, quality, width, height)
    total, done = sum(s.seconds for s in segments), 0.0
    print("Encoding %dx%d with %s" % (width, height, encoder))

    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".tesla_stops_", dir=out.parent) as tmp:
        names = []
        for n, seg in enumerate(segments):
            info = seg.clip.info
            # cut midway between frames; real clips have uneven spacing (6 to 90 ms seen)
            start = (info.pts[seg.first - 1] + info.pts[seg.first]) / 2 if seg.first else 0.0
            after = seg.last + 1
            end = ((info.pts[seg.last] + info.pts[after]) / 2 if after < len(info.pts)
                   else info.duration + 1)
            length = end - info.pts[seg.first]
            # ffmpeg runs inside tmp, so the filter needs no Windows path escaping
            Path(tmp, "overlay.ass").write_text(make_ass(seg, width, height, accel=accel, threshold=threshold), "utf-8")
            # -t counts loosely, so it only limits decoding; trim makes the exact cut
            chain = ["setpts=PTS-STARTPTS", "trim=end=%.6f" % length]
            if (info.width, info.height) != (width, height):
                chain += ["scale=%d:%d:force_original_aspect_ratio=decrease" % (width, height),
                          "pad=%d:%d:(ow-iw)/2:(oh-ih)/2" % (width, height)]
            # every source frame is kept with its own timing (the cameras' frame rate varies),
            # so each output frame can carry its source frame's telemetry
            chain += ["setsar=1", "ass=overlay.ass", "format=yuv420p"]
            name = "%06d.mp4" % n
            run_ffmpeg([ffmpeg, "-v", "error", "-nostdin", "-y",
                        "-ss", "%.6f" % start, "-t", "%.6f" % (length + 0.5),
                        *input_args(seg.clip.path, info),
                        "-map", "0:v:0", "-vf", ",".join(chain)] + KEEP_TIMING
                       + encoder_args(encoder, quality)
                       + ["-video_track_timescale", "90000", name], tmp)
            copy_telemetry(Path(tmp, name), seg)
            names.append(name)
            done += seg.seconds
            print("\r  %3d%%  segment %d of %d" % (100 * done / (total or 1), n + 1, len(segments)),
                  end="", flush=True)
        print("\nJoining...")
        Path(tmp, "list.txt").write_text("".join("file '%s'\n" % n for n in names), "ascii")
        run_ffmpeg([ffmpeg, "-v", "error", "-nostdin", "-y", "-f", "concat", "-i", "list.txt",
                    "-c", "copy", "-movflags", "+faststart", "joined.mp4"], tmp)
        os.replace(Path(tmp, "joined.mp4"), out)


# 3 x 2 grid as seen from the driver's seat: (camera, column, row)
TILES = (("left_pillar", 0, 0), ("front", 1, 0), ("right_pillar", 2, 0),
         ("left_repeater", 0, 1), ("back", 1, 1), ("right_repeater", 2, 1))
MAX_H264_WIDTH = 4096       # GPU H.264 encoders stop here


def speed_curve(info: VideoInfo):
    pts = [t for t, m in zip(info.pts, info.telemetry) if m and math.isfinite(m.speed)]
    return pts, [m.speed for m in info.telemetry if m and math.isfinite(m.speed)]


def camera_offset(ref: VideoInfo, other: VideoInfo) -> Optional[float]:
    """How far other's clock runs from ref's, found by lining up their vehicle-speed readings.

    Every camera records the same speed, but cameras start recording at different moments (the
    rear cameras run about 0.28 s behind the front). A frame at ref time t matches other's frame
    at t + offset. None when the car didn't change speed enough to tell.
    """
    rt, rv = speed_curve(ref)
    ot, ov = speed_curve(other)
    if len(rt) < 72 or len(ot) < 72 or max(rv) - min(rv) < 0.5 or max(ov) - min(ov) < 0.5:
        return None

    def at(t):
        k = bisect_left(ot, t)
        if k == 0 or k == len(ot):
            return None
        a, b = ot[k - 1], ot[k]
        return ov[k - 1] + (ov[k] - ov[k - 1]) * (t - a) / (b - a) if b > a else ov[k]

    samples = list(zip(rt[::4], rv[::4]))

    def error(d):
        diffs = [abs(v - w) for t, v in samples if (w := at(t + d)) is not None]
        return sum(diffs) / len(diffs) if len(diffs) > len(samples) // 2 else float("inf")

    best = min((error(k / 100), k / 100) for k in range(-100, 101))
    best = min((error(best[1] + k / 1000), best[1] + k / 1000) for k in range(-10, 11))
    return best[1] if best[0] < 0.05 else None


class Siblings:
    """The other cameras' clips for the same minutes as the front-camera clips."""

    def __init__(self):
        self.cache = {}

    def path(self, clip: Clip, camera: str) -> Optional[Path]:
        stem = CLIP_RE.fullmatch(clip.path.name)[1]
        p = clip.path.with_name("%s-%s.mp4" % (stem, camera))
        return p if p.exists() else None

    def info(self, clip: Clip, camera: str) -> Optional[VideoInfo]:
        key = (id(clip), camera)
        if key not in self.cache:
            p = self.path(clip, camera)
            try:
                self.cache[key] = read_video(p) if p else None
            except (ClipError, OSError):
                self.cache[key] = None
        return self.cache[key]


def render_tiled(stops, out: Path, ffmpeg, encoder, quality, max_height, accel=False,
                 gap=False, threshold=None) -> None:
    """One video with all six cameras in a grid, timed and tagged by the front camera.

    With gap, the front view moves up and the back view down, and the text goes between them.
    """
    segments = [s for stop in stops for s in stop]
    sib = Siblings()

    # each camera's clock offset, per minute; minutes where the car sat still borrow one
    offsets, found = {}, {c: [] for c, _, _ in TILES}
    for seg in segments:
        for camera, _, _ in TILES:
            other = None if camera == "front" else sib.info(seg.clip, camera)
            d = 0.0 if camera == "front" else other and camera_offset(seg.clip.info, other)
            offsets[(id(seg.clip), camera)] = d
            if d is not None:
                found[camera].append((seg.clip.utc, d))
    for seg in segments:
        for camera, _, _ in TILES:
            if offsets[(id(seg.clip), camera)] is None:
                near = sorted(found[camera], key=lambda f: abs((f[0] - seg.clip.utc).total_seconds()))
                offsets[(id(seg.clip), camera)] = near[0][1] if near else 0.0
    for camera, _, _ in TILES[:]:
        if camera != "front" and not found[camera]:
            print("note: couldn't measure the %s camera's timing (the car never changed speed); "
                  "it may be up to 0.3 s out" % camera)

    sizes = [(i.width, i.height) for seg in segments for c, _, _ in TILES
             if c != "front" and (i := sib.info(seg.clip, c))]
    tw, th = min(sizes, key=lambda d: d[0] * d[1]) if sizes else (
        segments[0].clip.info.width, segments[0].clip.info.height)
    if max_height and th > max_height:
        tw, th = tw * max_height / th, max_height
    if encoder != "libx264" and 3 * tw > MAX_H264_WIDTH:
        tw, th = MAX_H264_WIDTH / 3, th * MAX_H264_WIDTH / 3 / tw
    tw, th = int(tw) // 2 * 2, int(th) // 2 * 2
    strip, space = strip_layout(tw, th, accel) if gap else (0, 0)
    width, height = 3 * tw, 2 * th + space
    # the middle column is spread to the full height; the side columns are centred against it
    spots = {c: (col * tw, row * (th + space) if col == 1 else space // 2 // 2 * 2 + row * th)
             for c, col, row in TILES}
    text_box = (tw, th, tw, space) if gap else (tw, 0, tw, th)
    encoder = pick_encoder(ffmpeg, encoder, quality, width, height)
    total, done = sum(s.seconds for s in segments), 0.0
    print("Encoding %dx%d (six %dx%d tiles) with %s" % (width, height, tw, th, encoder))

    out.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=".tesla_stops_", dir=out.parent) as tmp:
        names = []
        for n, seg in enumerate(segments):
            info = seg.clip.info
            start = (info.pts[seg.first - 1] + info.pts[seg.first]) / 2 if seg.first else 0.0
            after = seg.last + 1
            end = ((info.pts[seg.last] + info.pts[after]) / 2 if after < len(info.pts)
                   else info.duration + 1)
            length = end - info.pts[seg.first]
            Path(tmp, "overlay.ass").write_text(
                make_ass(seg, width, height, text_box, accel, strip, threshold), "utf-8")

            inputs, graph = [], []          # inputs: one list of arguments per file

            def add_input(path, path_info, at, dur):
                inputs.append(["-ss", "%.6f" % max(0.0, at), "-t", "%.6f" % (dur + 0.5),
                               *input_args(path, path_info)])
                return len(inputs) - 1

            fit = ("scale=%d:%d:force_original_aspect_ratio=decrease,"
                   "pad=%d:%d:(ow-iw)/2:(oh-ih)/2,setsar=1" % (tw, th, tw, th))
            k = add_input(seg.clip.path, info, start, length)
            graph.append("[%d:v]setpts=PTS-STARTPTS,trim=end=%.6f,%s,pad=%d:%d:%d:0[base0]"
                         % (k, length, fit, width, height, tw))
            layer = 0
            for camera, (x, y) in spots.items():
                if camera == "front":
                    continue
                path = sib.path(seg.clip, camera)
                if not path or not sib.info(seg.clip, camera):
                    continue                      # no recording for this camera: black tile
                # Start on the picture that was showing at this moment. A camera that starts its
                # file later than the front didn't record the time between files at all, so its
                # first picture is held until it catches up; one that ends sooner has its last
                # picture held. Either way there is always a picture to read.
                other = sib.info(seg.clip, camera)
                at = info.pts[seg.first] + offsets[(id(seg.clip), camera)]
                f = min(max(bisect_right(other.pts, at) - 1, other.skip), len(other.pts) - 1)
                delay = other.pts[f] - at             # negative if it was already showing
                seek = (other.pts[f - 1] + other.pts[f]) / 2 if f else 0.0
                j = add_input(path, other, seek, max(0.0, length - delay) + 0.05)
                tile = "t%d" % layer
                # the end is held too if the file ends early; the front camera alone decides
                # where the output ends, so every output frame is a front-camera frame
                # tpad must come first: from ffmpeg 7 it does nothing after setpts, which drops
                # the frame rate. The start is held by delaying every frame but the first.
                # Times never go below zero or repeat, even when that camera had already ended.
                graph.append("[%d:v]tpad=stop=-1:stop_mode=clone,"
                             "setpts='if(eq(N,0),0,max(N,PTS-STARTPTS+%.6f/TB))',%s[%s]"
                             % (j, delay, fit, tile))
                graph.append("[base%d][%s]overlay=%d:%d:shortest=1[base%d]"
                             % (layer, tile, x, y, layer + 1))
                layer += 1
            graph.append("[base%d]ass=overlay.ass,format=yuv420p[out]" % layer)
            name = "%06d.mp4" % n
            run_ffmpeg([ffmpeg, "-v", "error", "-nostdin", "-y"] + sum(inputs, [])
                       + ["-filter_complex", ";".join(graph), "-map", "[out]"]
                       + KEEP_TIMING
                       + encoder_args(encoder, quality)
                       + ["-video_track_timescale", "90000", name], tmp)
            copy_telemetry(Path(tmp, name), seg)
            names.append(name)
            done += seg.seconds
            print("\r  %3d%%  segment %d of %d" % (100 * done / (total or 1), n + 1, len(segments)),
                  end="", flush=True)
        print("\nJoining...")
        Path(tmp, "list.txt").write_text("".join("file '%s'\n" % n for n in names), "ascii")
        run_ffmpeg([ffmpeg, "-v", "error", "-nostdin", "-y", "-f", "concat", "-i", "list.txt",
                    "-c", "copy", "-movflags", "+faststart", "joined.mp4"], tmp)
        os.replace(Path(tmp, "joined.mp4"), out)


def expand_sample_sizes(data: bytes) -> bytes:
    """Give an MP4 a frame size table with one entry per frame.

    ffmpeg writes a single shared size when all frames are equally big, which is always so for a
    segment of one frame. Adding telemetry changes the sizes, so each frame needs its own.
    """
    path = (b"moov", b"trak", b"mdia", b"minf", b"stbl", b"stsz")
    spans = [_child(data, (0, len(data)), *path[:i + 1]) for i in range(len(path))]
    a, b = spans[-1]
    fixed, count = struct.unpack_from(">II", data, a + 4)
    if not fixed:
        return data
    mdat = _child(data, (0, len(data)), b"mdat")
    if not mdat:
        raise RuntimeError("unexpected MP4 layout from ffmpeg (no video data)")
    out = bytearray(data)
    if mdat[0] > spans[0][0]:               # the video follows the index, so it moves along
        for name, fmt in ((b"stco", ">I"), (b"co64", ">Q")):
            table = _child(data, spans[-2], name)
            if table:
                for i in range(struct.unpack_from(">I", data, table[0] + 4)[0]):
                    at = table[0] + 8 + i * struct.calcsize(fmt)
                    struct.pack_into(fmt, out, at, struct.unpack_from(fmt, data, at)[0] + 4 * count)
    for start, end in spans:                # every enclosing box grows by the new table
        struct.pack_into(">I", out, start - 8, end - start + 8 + 4 * count)
    struct.pack_into(">I", out, a + 4, 0)
    out[a + 12:b] = struct.pack(">%dI" % count, *[fixed] * count)
    return bytes(out)


def copy_telemetry(path: Path, seg: Segment) -> None:
    """Put each source frame's Tesla SEI message into the matching frame of an encoded segment.

    The NAL units are copied byte for byte, so the output reads like a Tesla clip: every field
    (speed, gear, GPS, steering, pedals, acceleration, frame_seq_no...) is kept. Frames that had
    no telemetry in the source get none.
    """
    data = expand_sample_sizes(path.read_bytes())
    top = {kind: (a, b) for kind, a, b in _boxes(data, 0, len(data))}
    if b"moov" not in top or b"mdat" not in top:
        raise RuntimeError("unexpected MP4 layout from ffmpeg")
    stbl = _child(data, top[b"moov"], b"trak", b"mdia", b"minf", b"stbl")
    a, _ = _child(data, top[b"moov"], b"trak", b"mdia", b"mdhd")
    timescale = struct.unpack_from(">I", data, a + (20 if data[a] == 1 else 12))[0]
    stsd = _child(data, stbl, b"stsd")
    _, a, b = next(_boxes(data, stsd[0] + 8, stsd[1]))
    len_size = (data[_child(data, (a + 78, b), b"avcC")[0] + 4] & 3) + 1

    def table(name, fmt):
        span = _child(data, stbl, name)
        if not span:
            return None, []
        n = struct.unpack_from(">I", data, span[0] + 4)[0]
        step = struct.calcsize(fmt)
        return span[0] + 8, [struct.unpack_from(fmt, data, span[0] + 8 + i * step)
                             for i in range(n)]

    a, _ = _child(data, stbl, b"stsz")
    count = struct.unpack_from(">I", data, a + 8)[0]
    stsz_at = a + 12
    sizes = list(struct.unpack_from(">%dI" % count, data, stsz_at))
    co_at, co = table(b"stco", ">I")
    co_fmt = ">I"
    if not co:
        co_at, co = table(b"co64", ">Q")
        co_fmt = ">Q"
    chunks = [c[0] for c in co]
    stsc = table(b"stsc", ">III")[1]
    dts, t = [], 0
    for n, delta in table(b"stts", ">II")[1]:
        for _ in range(n):
            dts.append(t)
            t += delta
    shift = [o for n, o in table(b"ctts", ">Ii")[1] for _ in range(n)] or [0] * count

    offsets, first_of_chunk, si = [], [], 0
    for ci, chunk in enumerate(chunks, 1):
        while si + 1 < len(stsc) and stsc[si + 1][0] <= ci:
            si += 1
        first_of_chunk.append(len(offsets))
        pos = chunk
        for _ in range(stsc[si][1]):
            offsets.append(pos)
            pos += sizes[len(offsets) - 1]

    # output frame -> source frame: by position, or by time if a frame was lost or repeated
    src = seg.clip.info
    order = sorted(range(count), key=lambda i: dts[i] + shift[i])
    position = {i: k for k, i in enumerate(order)}
    times = [src.pts[i] for i in range(seg.first, seg.last + 1)]
    zero = min(d + s for d, s in zip(dts, shift))
    files, extra = {}, []
    try:
        for i in range(count):
            want = times[0] + (dts[i] + shift[i] - zero) / timescale
            k = bisect_left(times, want)
            if k == len(times) or (k and want - times[k - 1] < times[k] - want):
                k -= 1
            if count == len(times):
                k = position[i]
            meta = src.telemetry[seg.first + k]
            if meta is None or meta.sei is None:
                extra.append(b"")
                continue
            name, at, size = meta.sei
            if name not in files:
                files[name] = open(name, "rb")
            files[name].seek(at)
            extra.append(size.to_bytes(len_size, "big") + files[name].read(size))
    finally:
        for fp in files.values():
            fp.close()

    # rebuild mdat with the SEI placed ahead of each frame's picture data
    mdat_a, mdat_b = top[b"mdat"]
    body, pos, new_offsets = bytearray(), mdat_a, [0] * count
    for i in sorted(range(count), key=lambda i: offsets[i]):
        body += data[pos:offsets[i]]
        new_offsets[i] = mdat_a + len(body)
        end = offsets[i] + sizes[i]
        sample = data[offsets[i]:end]
        if extra[i]:
            p = 0
            while p + len_size < len(sample) and not 1 <= sample[p + len_size] & 0x1F <= 5:
                p += len_size + int.from_bytes(sample[p:p + len_size], "big")
            sample = sample[:p] + extra[i] + sample[p:]
        body += sample
        sizes[i] = len(sample)
        pos = end
    body += data[pos:mdat_b]
    if 8 + len(body) >= 1 << 32 or (co_fmt == ">I" and max(new_offsets) >= 1 << 32):
        raise RuntimeError("segment too large to add telemetry")

    moov = bytearray(data[slice(*top[b"moov"])])
    moov_base = top[b"moov"][0]
    struct.pack_into(">%dI" % count, moov, stsz_at - moov_base, *sizes)
    step = struct.calcsize(co_fmt)
    for ci, first in enumerate(first_of_chunk):
        struct.pack_into(co_fmt, moov, co_at - moov_base + ci * step, new_offsets[first])

    # moov keeps its size, so nothing ahead of mdat moves and the new chunk offsets hold
    out, pos = bytearray(), 0
    for kind, a, b in _boxes(data, 0, len(data)):
        if kind == b"moov":
            out += data[pos:a] + moov
        elif kind == b"mdat":
            if a - pos != 8:
                raise RuntimeError("unexpected MP4 layout from ffmpeg (64-bit mdat)")
            out += struct.pack(">I4s", 8 + len(body), b"mdat") + body
        else:
            out += data[pos:b]
        pos = b
    path.write_bytes(bytes(out))


# ---------------------------------------------------------------- command line

def clock(seconds: float) -> str:
    s = round(seconds)
    return "%d:%02d:%02d" % (s // 3600, s // 60 % 60, s % 60)


def camera_list(text: str) -> List[str]:
    names = list(CAMERAS) if text.lower() == "all" else text.lower().split(",")
    for name in names:
        if name not in CAMERAS:
            raise argparse.ArgumentTypeError(
                "unknown camera '%s'; use all, or any of %s" % (name, ", ".join(CAMERAS)))
    return list(dict.fromkeys(names))


def padding(text: str):
    """Parse "5" (both sides) or "5,2" (before, after)."""
    try:
        values = [float(v) for v in text.split(",")]
    except ValueError:
        values = []
    if len(values) not in (1, 2) or not all(0 <= v < math.inf for v in values):
        raise argparse.ArgumentTypeError(
            "can't read '%s'; use seconds like 5, or 5,2 for before,after" % text)
    return values[0], values[-1]


def positive(text: str) -> float:
    try:
        value = float(text)
    except ValueError:
        value = 0.0
    if not 0 < value < math.inf:
        raise argparse.ArgumentTypeError("must be a number above 0, not '%s'" % text)
    return value


def moment(text: str, end: bool) -> datetime:
    """Parse a date or date and time. A date alone as the end means through the end of that day."""
    text = text.strip()
    try:
        day = datetime.strptime(text, "%Y-%m-%d")
        return day + timedelta(days=1) if end else day
    except ValueError:
        pass
    for fmt in ("%Y-%m-%d %H:%M", "%Y-%m-%d %H:%M:%S", "%Y-%m-%dT%H:%M", "%Y-%m-%dT%H:%M:%S",
                "%Y-%m-%d_%H-%M-%S"):                    # the last is how clips are named
        try:
            return datetime.strptime(text, fmt)
        except ValueError:
            pass
    raise argparse.ArgumentTypeError(
        "can't read '%s'; use 2026-12-18 or \"2026-12-18 15:30\"" % text)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(
        description="Make one video of only the stationary parts of Tesla dashcam footage, or "
                    "only the hard acceleration, with speed, time, location and heading burned in.")
    ap.add_argument("folder", type=Path, help="folder of dashcam clips, e.g. TeslaCam\\RecentClips")
    ap.add_argument("-r", "--recursive", action="store_true",
                    help="search subfolders too, e.g. for all of TeslaCam or SavedClips")
    ap.add_argument("--from", dest="since", metavar="WHEN", type=lambda t: moment(t, False),
                    help="start of the date range, in local time as shown in the overlay: "
                         "2026-12-18 or \"2026-12-18 15:30\"")
    ap.add_argument("--to", dest="until", metavar="WHEN", type=lambda t: moment(t, True),
                    help="end of the date range. A date alone includes that whole day")
    ap.add_argument("-o", "--output", type=Path,
                    help="default stops.mp4, or accel.mp4 with --accel")
    ap.add_argument("-y", "--overwrite", action="store_true", help="replace an existing output")
    ap.add_argument("--camera", type=camera_list, default=["front"], metavar="NAME[,NAME...]",
                    help="one camera (default front), several separated by commas, or all. More "
                         "than one makes a separate video for each, with the camera name added "
                         "to the output name. Cameras: " + ", ".join(CAMERAS))
    ap.add_argument("--tiled", action="store_true",
                    help="one video with all six cameras in a 3 x 2 grid (pillars and front on "
                         "top, repeaters and back below), synced to the front camera")
    ap.add_argument("--tiled-gap", action="store_true",
                    help="like --tiled, but the front view moves up a bit and the back view down, "
                         "with the text in the space between them instead of over the picture")
    ap.add_argument("--show-accel", action="store_true",
                    help="add forward and sideways acceleration to the text on the video. With "
                         "--accel, it turns red while over the threshold")
    ap.add_argument("--accel", type=positive, metavar="M/S2",
                    help="instead of stops, keep hard acceleration, braking and cornering: every "
                         "stretch where the average over --accel-window is above this, e.g. 3")
    ap.add_argument("--accel-window", type=positive, metavar="SECONDS",
                    help="length of the sliding window for --accel (default 0.6)")
    ap.add_argument("--max-speed", type=float, metavar="M/S",
                    help="speed that still counts as stationary (default 0.1 m/s, 0.2 mph)")
    ap.add_argument("--min-stop", type=float, metavar="SECONDS",
                    help="ignore stops shorter than this (default 1; 0 keeps everything)")
    ap.add_argument("--pad", type=padding, default=(0.0, 0.0), metavar="SECONDS[,SECONDS]",
                    help="also keep this much footage before and after each stop (or --accel "
                         "segment), e.g. 5, or 5,2 for 5 before and 2 after. Any closer together than that are joined")
    park = ap.add_mutually_exclusive_group()
    park.add_argument("--max-parked", type=float, metavar="MINUTES",
                      help="leave out each parked period lasting this long or longer, e.g. 15 "
                           "(default: keep all parked time)")
    park.add_argument("--skip-parked", dest="max_parked", action="store_const", const=0.0,
                      help="leave out all parked time, same as --max-parked 0")
    ap.add_argument("--parked-only", action="store_true",
                    help="keep only stops where the car was in Park at some point, leaving out red "
                         "lights and stop signs. Combine with --max-parked to leave out long parks")
    ap.add_argument("--include-no-telemetry", action="store_true",
                    help="also keep clips with no telemetry at all, such as Sentry clips. Only "
                         "safe if none were recorded while driving on older firmware")
    ap.add_argument("--max-height", type=int, metavar="PIXELS",
                    help="downscale, e.g. 1080 (with --tiled, the height of each tile)")
    ap.add_argument("--encoder", default="auto",
                    choices=("auto", "h264_amf", "h264_nvenc", "h264_qsv", "libx264"))
    ap.add_argument("--quality", type=int, default=23, help="lower is better and larger (23)")
    ap.add_argument("--dry-run", action="store_true", help="list the stops without encoding")
    args = ap.parse_args(argv)

    if args.accel:
        for name in ("max_speed", "min_stop", "max_parked", "parked_only", "include_no_telemetry"):
            value = getattr(args, name)
            if value is not None and value is not False:
                ap.error("%s is about stops, so it can't be used with --accel" % (
                    "--max-parked/--skip-parked" if name == "max_parked"
                    else "--" + name.replace("_", "-")))
    elif args.accel_window:
        ap.error("--accel-window needs --accel")
    args.accel_window = args.accel_window or 0.6
    args.max_speed = 0.1 if args.max_speed is None else args.max_speed
    args.min_stop = 1.0 if args.min_stop is None else args.min_stop
    args.output = args.output or Path("accel.mp4" if args.accel else "stops.mp4")
    if args.max_parked is not None and not args.max_parked >= 0:
        ap.error("--max-parked can't be negative")
    if args.parked_only and args.max_parked == 0:
        ap.error("--parked-only keeps parked stops and --skip-parked leaves them out; use one")
    if args.since and args.until and args.since >= args.until:
        ap.error("--from must be earlier than --to")
    if not args.folder.is_dir():
        ap.error("not a folder: %s" % args.folder)
    if args.output.suffix.lower() != ".mp4":
        ap.error("the output name must end in .mp4")
    args.tiled = args.tiled or args.tiled_gap
    if args.tiled:
        if args.camera != ["front"]:
            ap.error("--tiled always uses all six cameras; leave out --camera")
    outputs = {c: args.output if len(args.camera) == 1 else
               args.output.with_name("%s-%s.mp4" % (args.output.stem, c)) for c in args.camera}
    if not args.dry_run and not args.overwrite:
        for path in outputs.values():
            if path.exists():
                ap.error("%s already exists; add -y to replace it" % path)
    ffmpeg = None if args.dry_run else find_ffmpeg()

    # find every camera's stops before starting the slow part
    jobs, listed = [], False
    for camera in args.camera:
        if len(args.camera) > 1:
            print("[%s]" % camera, flush=True)
        stops = camera_stops(args, camera, listed)
        listed = listed or bool(stops)
        if stops:
            jobs.append((camera, stops))
    if not jobs:
        return 1
    if args.dry_run:
        return 0
    for camera, stops in jobs:
        out = outputs[camera]
        if len(args.camera) > 1:
            print("[%s]" % camera)
        try:
            if args.tiled:
                render_tiled(stops, out.resolve(), ffmpeg, args.encoder, args.quality,
                             args.max_height, args.show_accel, args.tiled_gap, args.accel)
            else:
                render(stops, out.resolve(), ffmpeg, args.encoder, args.quality,
                       args.max_height, args.show_accel, args.accel)
        except RuntimeError as e:
            print("\n%s\nIf this is a GPU encoder problem, try --encoder libx264" % e,
                  file=sys.stderr)
            return 2
        print("Wrote %s (%.0f MB)" % (out, out.stat().st_size / 1e6))
    return 0


def camera_stops(args, camera: str, brief: bool) -> List[List[Segment]]:
    """Find and report one camera's stops; brief leaves out the stop-by-stop list."""
    warnings: List[str] = []
    clips = load_clips(args.folder, camera, warnings.append, args.recursive,
                       args.since, args.until, park_context=not args.accel)
    for w in warnings:
        print("warning: " + w, file=sys.stderr)
    ranged = " in that date range" if args.since or args.until else ""
    if not clips:
        hint = "" if args.recursive else " (add -r to search its subfolders)"
        print("No readable %s-camera clips found in %s%s%s" % (camera, args.folder, ranged, hint))
        return []
    if args.accel:
        return accel_segments(args, clips, camera, ranged, brief)
    limit = None if args.max_parked is None else args.max_parked * 60
    dropped = mark_stationary(clips, args.max_speed, args.include_no_telemetry, limit)
    if args.parked_only:
        # before the date range is applied, so a stop is judged as a whole
        drop_unparked_stops(clips)
    clips = limit_to_range(clips, args.since, args.until)
    if not clips:
        print("No %s-camera footage%s" % (camera, ranged))
        return []
    ids = {id(c) for c in clips}
    dropped = [p for p in dropped if any(id(run[0]) in ids for run in p.runs)]
    stops = find_stops(clips, args.min_stop)

    silent = [c for c in clips if not any(c.info.telemetry)]
    unused = sum(not any(c.shown) for c in silent)
    if unused and args.max_parked != 0:
        print("%d of %d clips have no telemetry and were left out "
              "(--include-no-telemetry keeps them)" % (unused, len(clips)))
    for period in [] if brief or not limit else dropped:
        print("left out: parked %s from %s" % (clock(period.end - period.start),
              period.begin.strftime("%Y-%m-%d %H:%M:%S")))
    for i, stop in enumerate([] if brief else stops, 1):
        seg = stop[0]
        begin = seg.clip.local + timedelta(seconds=seg.clip.info.pts[seg.first])
        m = seg.clip.shown[seg.first]
        print("%4d  %s  %8s  %s  %s" % (i, begin.strftime("%Y-%m-%d %H:%M:%S"),
              clock(sum(s.seconds for s in stop)), location_text(m), heading_text(m)))
    footage = sum(c.used for c in clips)
    kept = sum(s.seconds for stop in stops for s in stop)
    park = sum(b - a for stop in stops for s in stop
               for m, a, b in zip(s.clip.shown[s.first:s.last], s.clip.info.pts[s.first:],
                                  s.clip.info.pts[s.first + 1:]) if m.gear == GEAR_PARK)
    print("%d stops, %s of %s of footage (%s of it parked)"
          % (len(stops), clock(kept), clock(footage), clock(park)))
    return add_padding(args, clips, stops)


def add_padding(args, clips, stops):
    if stops and any(args.pad):
        stops = pad_stops(clips, stops, *args.pad)
        print("with %g s before and %g s after: %d segments, %s" % (
            *args.pad, len(stops), clock(sum(s.seconds for stop in stops for s in stop))))
    return stops


def accel_segments(args, clips, camera: str, ranged: str, brief: bool) -> List[List[Segment]]:
    """Find and report the hard-acceleration segments for --accel."""
    bursts = mark_acceleration(clips, args.accel, args.accel_window)
    clips = limit_to_range(clips, args.since, args.until)
    if not clips:
        print("No %s-camera footage%s" % (camera, ranged))
        return []
    silent = sum(not any(c.info.telemetry) for c in clips)
    if silent:
        print("%d of %d clips have no telemetry, so they can't be checked" % (silent, len(clips)))
    segments = find_stops(clips, 0)
    best = {}                               # (clip, frame) -> strongest window starting there
    for b in bursts:
        key = (id(b.clip), b.frame)
        if key not in best or b.average > best[key].average:
            best[key] = b
    for i, parts in enumerate([] if brief else segments, 1):
        seg = parts[0]
        begin = seg.clip.local + timedelta(seconds=seg.clip.info.pts[seg.first])
        inside = [best[key] for s in parts for k in range(s.first, s.last + 1)
                  if (key := (id(s.clip), k)) in best]
        peak = burst_text(max(inside, key=lambda b: b.average)) if inside else ""
        print("%4d  %s  %5.1f s  %-24s  %s" % (
            i, begin.strftime("%Y-%m-%d %H:%M:%S"), sum(s.seconds for s in parts), peak,
            location_text(seg.clip.shown[seg.first])))
    print("%d segments above %g m/s2 over %g s, %s of %s of footage" % (
        len(segments), args.accel, args.accel_window,
        clock(sum(s.seconds for parts in segments for s in parts)),
        clock(sum(c.used for c in clips))))
    return add_padding(args, clips, segments)


if __name__ == "__main__":
    # Windows consoles and redirected output may not be UTF-8; never crash on a degree sign
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(errors="replace")
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit("\nStopped.")
