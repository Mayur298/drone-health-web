# Drone Log Health Report

A simple tool that turns a drone flight log into a clear, one-page health
report (PDF) that anyone can understand — no charts knowledge needed.

**Live web app:** https://drone-health-web.onrender.com

Challenge 10 (Forgewell Technology Competence Challenge 2026): an
easy-to-understand post-flight health analysis for an agri-drone fleet.

## What it does

Upload one flight log, enter the pilot name and serial number, and get a
plain-language report with a green / amber / red verdict for every check:

| Check | What is reported |
|---|---|
| **Battery** | Pack voltage through the flight, lowest point, warning level, capacity used, peak current, voltage sag at peak load |
| **Shaking (vibration)** | Worst vibration value with a green / amber / red gauge, whether the sensor limit was hit |
| **Motors** | Average motor output difference and the worst moment — all motors should work evenly |
| **GPS** | Satellite count and accuracy (HDOP) |
| **Warnings** | Battery / failsafe / error messages found in the log |

- A normal flight produces a **1-page** report.
- If a crash is detected, a **second page** explains what happened and the
  likely causes. The drone is marked "do not fly".
- The first page shows the flight location (place name, latitude, longitude,
  altitude) when GPS data is present in the log.
- Report headline is in plain words, e.g. "All 5 checks passed" or
  "3 of 5 checks need attention - do not fly", with a score out of 5.

### Supported logs

- **ArduPilot** DataFlash `.bin` logs
- **PX4** ULog `.ulg` logs (decoded into the same checks)
- One log at a time on the web (max 50 MB), no login required

### Check limits (starting values)

Limits are read from the log's own parameters where possible (battery cells,
capacity, low/critical voltages). The fleet-wide starting limits are:

| Check | Good | Bad |
|---|---|---|
| Vibration | under 30 m/s² | 60 m/s² and above |
| Battery voltage sag at peak current | 15% or less | above 25% |
| Battery capacity used | under 80% | 100% |
| GPS satellites | 10 or more | under 6 |
| GPS accuracy (HDOP) | 1.5 or less | above 2.5 |
| Motor average difference | 10% or less | above 15% |
| Motor worst-moment spread | 40% or less | above 60% |

Sources: ArduPilot Vibration / Battery Failsafe / GPS / Motor Test
documentation. These are starting values — tune them to your own fleet after
collecting 10+ known-good logs.

## How to use

### Web app

1. Open https://drone-health-web.onrender.com
2. Enter **Pilot Name** and **S.No.**
3. Choose one flight log (`.bin` or `.ulg`, up to 50 MB)
4. Tap **Generate Report** and wait a few seconds
5. Preview the report page(s), tap a page to open it full size, then tap
   **Download PDF Report**

### Desktop app (Windows, offline)

```bash
python Drone_Health_Report.py
```

- Drag and drop a log file — or a whole folder of logs — onto the window
- One PDF report per log, plus `summary.csv` and `trends.pdf` for folders

### Command line

```bash
python Drone_Health_Report.py flight.bin                 # -> flight_report.pdf
python Drone_Health_Report.py flight.bin -o my.pdf       # custom output name
python Drone_Health_Report.py logs_folder/               # batch: PDFs + summary + trends
python Drone_Health_Report.py crash.bin --ref healthy.bin  # compare settings with a healthy drone
```

## Run the web app locally

```bash
pip install -r requirements.txt
python app.py
```

Then open http://localhost:5000 in your browser.
The port can be set with the `PORT` environment variable (used by Render).

## Deploy (Render)

1. Push this folder to a GitHub repository.
2. On Render, create a **Web Service** from the repository.
3. Build command: `pip install -r requirements.txt`
4. Start command: `gunicorn app:app`
5. Deploy — the app listens on `0.0.0.0:$PORT`.

## Project structure

```
app.py                    Flask web app (upload, preview, download)
Drone_Health_Report.py    Log parser + health checks + PDF report + desktop/CLI
requirements.txt          Python dependencies
static/                   Web app assets (icons, loading video)
```

## Tech stack

Python · Flask · Matplotlib · pypdfium2 · Pillow · pypdf · Gunicorn (deploy)

## Notes

- Voltage dips under heavy motor load are normal — the report says so where
  relevant, so a healthy dip is not mistaken for a battery fault.
- Health readings stop at the impact point in a crash, so the crash itself
  (a huge vibration/voltage spike) is not misread as a component fault.
- Nothing is hard-coded per drone: battery size, capacity and failsafe
  voltages are read from the parameters stored inside each log.
