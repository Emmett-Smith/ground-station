# Ground Station

**[Try it in your browser](https://emmett-smith.github.io/ground-station/web/)**. Nothing to install. Press **Fly the mission**.

A ground station for drones and RC planes, with a built-in flight simulator, so everything works with no hardware.

**On your computer:** double-click `Start Ground Station.command`, or run `npm start` and open http://127.0.0.1:8420. Needs Node 20 or newer, nothing to install, works offline. Then press **Fly the mission**.

![Flying a mission over the terrain chart](screenshots/chart.png)

| Satellite | 3D chase view |
| --- | --- |
| ![Satellite map](screenshots/satellite.png) | ![3D view](screenshots/3d.png) |


## The website version

The same server code runs inside the browser tab instead of on your computer, so the simulator, telemetry, alerts, flight logs and replay all work. Two differences: flights you record disappear when you close the page (export them first), and it can't listen for telemetry from other programs.

Everything you see fly is simulated and computed live. The terrain heights and satellite images are real, saved from USGS.

After changing the app or the server, rebuild with `npm run build-web`.

## What it does

- **Map:** a contour chart drawn from real terrain, USGS satellite imagery, or a 3D view (chase, cockpit, from the field). Bundled sites: Stanford foothills and Garden of the Gods.
- **Instruments:** artificial horizon, speed and altitude tapes, flight director, flight path marker, compass with wind and home.
- **Mission planning:** click to add waypoints and drag to move them, camera surveys over a drawn area, a height profile against the terrain, checks before upload. Opens and saves the `.waypoints` format of Mission Planner and QGroundControl.
- **Alerts:** terrain ahead, low airspeed, battery, GPS, link, fence, height above ground, bank and more, with adjustable limits and optional speech.
- **Flights:** each flight is recorded as a standard `.tlog`, with replay, scrubbing, statistics, and CSV and KML export. You can import `.tlog` files from elsewhere.
- **Simulator:** a 1.5 m trainer or a 450 quad, wind and gusts, 1 to 8 times speed, and failures for GPS, motor, link and airspeed sensor. Fly by hand with the keyboard or a gamepad.

## It cannot control real aircraft

Commands exist only as an in-memory call to the simulator (`server/gcs/sources.js`). The app has no serial or network path to send anything. "Listen" receives MAVLink on this Mac's own UDP port and never replies. Tests enforce this. The bundled places are for simulation; they are not cleared for real flying.

## How it is built

| Folder | Contents |
|---|---|
| `server/mavlink` | MAVLink 1 and 2 codec, full ArduPilot dialect (301 messages) |
| `server/sim` | rigid-body physics at 400 Hz, Kalman navigation filter, autopilots, simulated vehicle |
| `server/gcs` | vehicle state, alerts, recorder, replay, station |
| `shared` | geodesy, terrain and mission code used by both sides |
| `public` | the interface: plain JavaScript, canvas, three.js |

The simulated vehicle speaks real MAVLink bytes, so the ground station decodes it just as it would a real one.

**Aerodynamics:** coefficients follow the Aerosonde set in Beard and McLain, *Small Unmanned Aircraft*, with size, mass, inertia and stall angle changed for a trainer. They are plausible, not measured from an airframe. The quad reads wind from the simulator plus noise. Ground height comes from the terrain data, without trees or buildings.

**Tests:** `npm test`. The codec is compared byte for byte with the official pymavlink library.

**Another site:** `node scripts/fetch-site.js <id> "<name>" <lat> <lon>` downloads terrain and US imagery (about 20 MB). Pick a flat field.

## Credits

- Imagery: USGS The National Map, public domain. Terrain: USGS 3DEP via [AWS Terrain Tiles](https://registry.opendata.aws/terrain-tiles/).
- Message definitions: [MAVLink](https://mavlink.io) and ArduPilot dialects, exported with pymavlink.
- [three.js](https://threejs.org) (MIT) and the B612 typeface (SIL OFL); licenses sit beside the files.

A learning project, tested only against its own simulator and the codec fixtures, never with a real aircraft. Built with AI assistance.
