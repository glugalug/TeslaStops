# TeslaStops

Builds a video from only the parts of Tesla dashcam footage where the car is stationary, or only the
hard acceleration, braking and cornering, with the speed (mph), time, location and heading burned into each frame. It uses the per-frame telemetry Tesla embeds in
dashcam clips ([teslamotors/dashcam](https://github.com/teslamotors/dashcam); firmware 2025.44.25+, HW3 or later).

## Requirements

- Python 3.9+ (no packages needed)
- ffmpeg with libass, on PATH (`winget install Gyan.FFmpeg`), or `pip install imageio-ffmpeg`

## Usage

```
python tesla_stops.py S:\TeslaCam\RecentClips --dry-run                  # list stops, encode nothing
python tesla_stops.py S:\TeslaCam\RecentClips -o stops.mp4
python tesla_stops.py S:\TeslaCam\RecentClips --camera all -o stops.mp4  # stops-front.mp4, stops-back.mp4, ...
python tesla_stops.py S:\TeslaCam\RecentClips --tiled -o stops.mp4      # all six cameras in one 3 x 2 grid
python tesla_stops.py S:\TeslaCam\RecentClips --from "2026-12-18 15:00" --to "2026-12-18 17:30" -o stops.mp4
python tesla_stops.py S:\TeslaCam\RecentClips --parked-only --max-parked 15 --pad 5 -o stops.mp4  # errands, not red lights
python tesla_stops.py S:\TeslaCam\RecentClips --accel 3 --accel-window 0.6 --pad 3 --tiled-gap --show-accel  # writes accel.mp4
python tesla_stops.py S:\TeslaCam -r --max-parked 15 -o stops.mp4
```

| Option | Meaning |
|---|---|
| `-r`, `--recursive` | Search subfolders too |
| `--from WHEN`, `--to WHEN` | Date range, either end optional: `2026-12-18` or `"2026-12-18 15:30"`, in local time as shown in the overlay. A date alone in `--to` includes that whole day |
| `--camera NAME[,NAME...]` | `front` (default), several cameras, or `all`; one video per camera |
| `--tiled` | One video with all six cameras in a grid: pillars and front on top, repeaters and back below |
| `--tiled-gap` | Like `--tiled`, but with the front view moved up and the back view down, and the text between them |
| `--show-accel` | Add forward and sideways acceleration to the text on the video |
| `--accel M/S2` | Instead of stops, keep every stretch where average acceleration is above this, e.g. `3` |
| `--accel-window SECONDS` | Length of the sliding window for `--accel` (default 0.6) |
| `--pad SECONDS[,SECONDS]` | Also keep footage around each stop or `--accel` segment: `5` for both sides, `5,2` for 5 s before and 2 s after |
| `--max-parked MINUTES` | Leave out each parked period lasting this long or longer |
| `--skip-parked` | Leave out all parked time (same as `--max-parked 0`) |
| `--parked-only` | Keep only stops where the car was in Park at some point, leaving out red lights and stop signs. Works with `--max-parked` |
| `--max-speed M/S` | Speed that still counts as stopped (default 0.1) |
| `--min-stop SECONDS` | Ignore shorter stops (default 1) |
| `--include-no-telemetry` | Also keep clips with no telemetry, e.g. Sentry clips, with the approximate location from `event.json` |
| `--max-height PIXELS` | Downscale, e.g. 1080 (with `--tiled`, the height of each tile) |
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
- A date range cuts to the exact frame. Some clips outside it are still read (never output), going
  outwards until one shows the car in gear, so a park that crosses the edge of the range is
  recognised and `--max-parked` measures its full length.
- Padding (`--pad`) continues across clip files, and stops whose padding meets are joined. It ends early
  at a break in the recording, at the edge of the date range, and at parked time left out by
  `--max-parked` or `--skip-parked`.

## How acceleration is measured

- `--accel` slides a window along the footage and keeps every frame inside any window whose
  time-weighted average acceleration is above the threshold. Windows run on across clip files.
- The figure is the size of the horizontal acceleration: forward, backward and sideways combined.
  Tesla's vertical axis is left out, as it mostly shows bumps.
- Gravity is already removed by the car, but on a slope a little can remain (about 0.5 m/s² seen
  while parked).
- `--show-accel` shows forward (negative when braking), right (negative in a left turn) and total,
  averaged over each fifth of a second.
- With `--accel`, the total turns red on the frames inside a window over the threshold, along with any
  single direction that is over it by itself. Footage added by `--pad` stays white. The total shown can
  briefly read below the threshold while red, as the test uses the average over the whole window.
- Options about stops, such as `--min-stop` and `--max-parked`, can't be combined with `--accel`.

## Output

- The speed in the text updates five times a second. It shows `-- mph` where no telemetry was recorded.
- Every output frame keeps its source frame's timing, and carries that frame's original Tesla SEI
  telemetry message byte for byte, so Tesla's `sei_extractor.py` and viewer read the output like a
  dashcam clip. Frames that had no telemetry in the source have none in the output.
- Tiled videos take their timing and telemetry from the front camera. The other cameras start
  recording at slightly different moments (the rear cameras about 0.28 s after the front), so each
  one is lined up by matching its recorded vehicle speed against the front camera's. Minutes where
  the car didn't change speed reuse the nearest measured offset.
- Tiled videos are capped at 4096 pixels wide unless `--encoder libx264` is used, since GPU H.264
  encoders don't go wider. A camera with no recording for a minute shows as a black tile.

## Limitations

- Separate per-camera videos (`--camera all`) are each made on their own and aren't frame-synced;
  use `--tiled` for synced views.
- In a tiled video, a rear camera's first picture of each new file is held for about 0.28 s, because
  the rear cameras don't record the moment between files.
- Some Tesla clips start mid-stream, and their first half second or so can't be decoded. Those frames are
  left out, or in a tiled video that camera's first readable picture is held.
- A parked period is only measured within the footage in the folder, so a long park cut off at the
  folder's first or last clip can look short.
