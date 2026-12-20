# TeslaStops

Builds a video from only the parts of Tesla dashcam footage where the car is stationary, with the
time, location and heading burned into each frame. It uses the per-frame telemetry Tesla embeds in
dashcam clips ([teslamotors/dashcam](https://github.com/teslamotors/dashcam); firmware 2025.44.25+, HW3 or later).

## Requirements

- Python 3.9+ (no packages needed)
- ffmpeg with libass, on PATH (`winget install Gyan.FFmpeg`), or `pip install imageio-ffmpeg`

## Usage

```
python tesla_stops.py S:\TeslaCam\RecentClips --dry-run                  # list stops, encode nothing
python tesla_stops.py S:\TeslaCam\RecentClips -o stops.mp4
python tesla_stops.py S:\TeslaCam\RecentClips --camera all -o stops.mp4  # stops-front.mp4, stops-back.mp4, ...
python tesla_stops.py S:\TeslaCam -r --max-parked 15 -o stops.mp4
```

| Option | Meaning |
|---|---|
| `-r`, `--recursive` | Search subfolders too |
| `--camera NAME[,NAME...]` | `front` (default), several cameras, or `all`; one video per camera |
| `--max-parked MINUTES` | Leave out each parked period lasting this long or longer |
| `--skip-parked` | Leave out all parked time (same as `--max-parked 0`) |
| `--max-speed M/S` | Speed that still counts as stopped (default 0.1) |
| `--min-stop SECONDS` | Ignore shorter stops (default 1) |
| `--include-no-telemetry` | Also keep clips with no telemetry, e.g. Sentry clips, with the approximate location from `event.json` |
| `--max-height PIXELS` | Downscale, e.g. 1080 |
| `--encoder` | `auto` (tries AMD, NVIDIA, Intel, then CPU), or a specific encoder |
| `--quality` | Lower is better and larger (default 23) |
| `-y` | Overwrite existing output |

## How stops are found

- A frame counts as stopped when its speed is at or under `--max-speed`. Stops can span several clips.
- Tesla stops writing telemetry for most of the time a car is parked. Footage without telemetry is kept
  when it directly follows or leads up to telemetry showing Park, using that position and heading.
- Clip times come from the MP4 header (UTC) plus the time zone implied by the file name, since file
  names can be off by several seconds.
- The same clip found twice (RecentClips and SavedClips) is used once.
- Source files are only read, never changed.

## Limitations

- Each camera's video is made separately, so the six are not frame-synced (cameras start up to ~0.3 s apart).
- A parked period is only measured within the footage in the folder, so a long park cut off at the
  folder's first or last clip can look short.
