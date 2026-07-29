# Examples

## `goa-chorla/` — a Goa → Chorla waterfall **motorcycle** ride

A genuine 164 km round trip logged by the MotoNav tracker: out through the
villages, up the Chorla ghat to the waterfall, and back — 12 SD-card ride files,
~118k samples at 10 Hz. Run the toolkit on it with **no hardware required**:

```bash
# from the toolkit/ directory
python -m motonav examples/goa-chorla --out out/
open out/report.html            # macOS  (xdg-open on Linux)
```

Add `--bridge` to road-route the GPS gaps for a continuous map (needs network,
cached after the first run):

```bash
python -m motonav examples/goa-chorla --out out/ --bridge
```

### What it shows

The generated dashboard ([pre-rendered here](goa-chorla-report/report.html),
[screenshot](goa-chorla-report/report.png)) demonstrates every feature:

- one **session** auto-assembled from 12 ride files
- a **switchable, pan/zoom map** — colour by speed, lean, surface, or GPS-fix
- **348 corners** with left/right split, lean distribution, and a 37° deepest lean
- **rough & off-road detection** from chassis vibration (the dirt near the waterfall shows up)
- **hard-jolt markers** (2 g+ impacts)

### Honesty notes

This sample is real telemetry, lightly sanitised so it can be public:

- **Home is removed.** Every GPS fix within 5 km of the rider's home was dropped,
  so the start/end sits ~5 km out and the address can't be inferred. Nothing on
  the map is closer to home than that.
- **Timestamps normalised.** This unit's RTC backup cell was failing, so the raw
  wall-clock was unreliable. The `epoch_ms` values were rewritten to one coherent
  morning so the ride groups as a single clean session. Everything else — GPS,
  lean, speed, IMU — is exactly as recorded.

## `brevet-400/` — a 400 km **bicycle** brevet (no IMU)

A real 400 km audax/randonneuring ride from a Garmin bike computer — proof the
toolkit works on ordinary bicycle GPS logs (Garmin/Strava `.fit`/`.gpx`), not
just the MotoNav tracker.

```bash
python -m motonav examples/brevet-400 --out out/ && open out/report.html
```

Shows the 404 km loop, **2276 m of climbing** (elevation profile), speed,
19½ h moving time, and cornering. Because the device has no accelerometer, the
**surface and hard-jolt panels don't appear** — the toolkit skips the features it
has no data for.

### Honesty note

A bike computer records GPS only — no lean sensor. The `lean` values here are
**derived from the route geometry** (the physical lean a bike needs for its
speed and turn rate, `lean = atan(v·ω/g)`), so cornering shows up on the map and
charts. GPS, speed, altitude, and timestamps are exactly as recorded.
