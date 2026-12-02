import os
import sys
import uuid
import subprocess
import tempfile
from pathlib import Path
from flask import Flask, request, render_template_string, send_file, redirect, url_for, flash

app = Flask(__name__)
app.secret_key = "drone-health-2026"
app.config["MAX_CONTENT_LENGTH"] = 50 * 1024 * 1024

BASE_DIR = Path(__file__).resolve().parent
HR_SCRIPT = BASE_DIR / "Drone_Health_Report.py"
UPLOAD_FOLDER = Path(tempfile.gettempdir()) / "drone_health_uploads"
UPLOAD_FOLDER.mkdir(parents=True, exist_ok=True)


def merge_explain(pdf_path, uid):
    """CLI writes a crash explanation as a second PDF; web serves one 2-page file."""
    explain_path = UPLOAD_FOLDER / f"{uid}_explain.pdf"
    if not explain_path.exists():
        return
    try:
        from pypdf import PdfReader, PdfWriter
        writer = PdfWriter()
        for src in (pdf_path, explain_path):
            reader = PdfReader(str(src))
            for page in reader.pages:
                writer.add_page(page)
        merged = UPLOAD_FOLDER / f"{uid}_merged.pdf"
        with merged.open("wb") as fh:
            writer.write(fh)
        os.replace(merged, pdf_path)
        explain_path.unlink(missing_ok=True)
    except Exception:
        pass          # keep the original report if merge is unavailable


def make_previews(pdf_path, uid):
    """Render each PDF page to a PNG so the browser can show it before download."""
    images = []
    try:
        import pypdfium2 as pdfium
        doc = pdfium.PdfDocument(str(pdf_path))
        try:
            for i in range(len(doc)):
                bitmap = doc[i].render(scale=2.5)   # sharper when browser zoom is used
                img_name = f"{uid}_page{i + 1}.png"
                bitmap.to_pil().save(UPLOAD_FOLDER / img_name, "PNG")
                images.append(img_name)
        finally:
            doc.close()
    except Exception:
        return []          # preview is optional; download still works
    return images


HTML_PAGE = """
<!DOCTYPE html>
<html>
<head>
    <meta charset="utf-8">
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>Drone Health Report</title>
    <meta name="theme-color" content="#12263F">
    <meta name="apple-mobile-web-app-capable" content="yes">
    <meta name="apple-mobile-web-app-title" content="Drone Health">
    <link rel="manifest" href="{{ url_for('static', filename='manifest.webmanifest') }}">
    <link rel="icon" href="{{ url_for('static', filename='favicon.svg') }}" type="image/svg+xml">
    <link rel="alternate icon" href="{{ url_for('static', filename='favicon.ico') }}">
    <link rel="apple-touch-icon" href="{{ url_for('static', filename='apple-touch-icon.png') }}">
    <style>
        * { box-sizing: border-box; }
        body { font-family: 'Segoe UI', Tahoma, Geneva, Verdana, sans-serif; padding: 20px; background: #f0f2f5; margin: 0; }
        .container { max-width: 600px; margin: 40px auto; background: white; padding: 30px; border-radius: 12px; box-shadow: 0 4px 20px rgba(0,0,0,0.1); }
        h1 { color: #12263F; text-align: center; margin-bottom: 30px; font-size: 24px; }
        .upload-area { border: 2px dashed #0E7C86; border-radius: 8px; padding: 30px; text-align: center; margin-bottom: 25px; background: #fafbfc; }
        .upload-area p { margin: 0 0 10px 0; font-weight: 600; color: #12263F; }
        .field { text-align: left; margin: 10px 0; }
        .field label { display: block; font-size: 13px; font-weight: 600; color: #12263F; margin-bottom: 5px; }
        .field input[type="text"], .upload-area input[type="file"] { width: 100%; padding: 10px; border: 1px solid #cfd8dc; border-radius: 6px; font-size: 14px; }
        .upload-area input[type="file"] { padding: 8px; background: white; }
        button { background: #12263F; color: white; border: none; padding: 14px 28px; border-radius: 6px; font-size: 16px; cursor: pointer; width: 100%; margin-top: 10px; }
        button:hover { background: #0E7C86; }
        button:disabled { background: #ccc; cursor: not-allowed; }
        .msg { margin-top: 20px; padding: 15px; border-radius: 6px; font-size: 14px; }
        .success { background: #e7f4ea; color: #1b7a3c; border: 1px solid #1b7a3c; }
        .error { background: #fdecea; color: #d32f2f; border: 1px solid #d32f2f; }
        .result-card { background: #f8f9fa; border: 1px solid #dee2e6; border-radius: 6px; padding: 20px; margin-top: 20px; }
        a.download { display: inline-block; margin-top: 15px; background: #0E7C86; color: white; padding: 12px 24px; text-decoration: none; border-radius: 6px; font-weight: bold; }
        a.download:hover { background: #0b637a; }
        .footer { text-align: center; margin-top: 25px; font-size: 13px; color: #666; }
        .small { font-size: 12px; color: #666; margin-top: 10px; }
        .preview-title { font-weight: 600; color: #12263F; margin: 18px 0 10px; }
        .preview img { display: block; width: 100%; max-width: 900px; border: 1px solid #dee2e6; border-radius: 6px; margin-bottom: 15px; background: white; }
        .preview a { display: block; cursor: zoom-in; }
    </style>
</head>
<body>
    <div class="container">
        <h1>🚁 Drone Health Report</h1>
        
        <div class="upload-area">
            <form method="post" enctype="multipart/form-data">
                <p>Generate a drone health report</p>
                <div class="field">
                    <label for="pilot">Pilot Name</label>
                    <input type="text" id="pilot" name="pilot" value="{{ pilot or '' }}" placeholder="Enter pilot name">
                </div>
                <div class="field">
                    <label for="serial">S.No.</label>
                    <input type="text" id="serial" name="serial" value="{{ serial or '' }}" placeholder="Enter serial number">
                </div>
                <div class="field">
                    <label for="logfile">Flight Log (.bin or .ulg)</label>
                    <input type="file" id="logfile" name="logfile" accept=".bin,.BIN,.ulg,.ULG" required>
                </div>
                <button type="submit">Generate Report</button>
            </form>
        </div>

        {% with messages = get_flashed_messages(with_categories=true) %}
            {% if messages %}
                {% for category, message in messages %}
                <div class="msg {{ category }}">{{ message }}</div>
                {% endfor %}
            {% endif %}
        {% endwith %}

        {% if show_result %}
        <div class="result-card">
            <p><strong>✅ Your report is ready.</strong></p>
            {% if previews %}
            <div class="preview-title">Report preview</div>
            <div class="preview">
                {% for img in previews %}
                <a href="{{ url_for('preview_image', filename=img) }}" target="_blank" rel="noopener">
                    <img src="{{ url_for('preview_image', filename=img) }}" alt="Report page {{ loop.index }}">
                </a>
                {% endfor %}
            </div>
            <div class="small">Click a page to open it full size. Download the PDF for the sharpest text.</div>
            {% endif %}
            <a href="{{ url_for('download_file', filename=filename) }}" class="download">📄 Download PDF Report</a>
        </div>
        {% endif %}

        <div class="footer">
            <div class="small">Supports ArduPilot .bin and PX4 .ulg logs</div>
            <div class="small">Normal flight: 1-page PDF | Crash flight: 2-page PDF</div>
        </div>
    </div>
    <script>
        if ('serviceWorker' in navigator) {
            navigator.serviceWorker.register('/service-worker.js').catch(function () {});
        }
    </script>
</body>
</html>
"""

@app.route("/", methods=["GET", "POST"])
def index():
    if request.method == "POST":
        pilot = (request.form.get("pilot") or "").strip()
        serial = (request.form.get("serial") or "").strip()
        f = request.files.get("logfile")
        if not f or f.filename == "":
            flash("Please select a file first.", "error")
            return render_template_string(HTML_PAGE, show_result=False, previews=[], pilot=pilot, serial=serial)

        ext = Path(f.filename).suffix.lower()
        if ext not in (".bin", ".ulg"):
            flash("Only .bin and .ulg files supported.", "error")
            return render_template_string(HTML_PAGE, show_result=False, previews=[], pilot=pilot, serial=serial)

        uid = str(uuid.uuid4())[:8]
        in_name = f"{uid}_{Path(f.filename).name}"
        in_path = UPLOAD_FOLDER / in_name
        f.save(str(in_path))

        out_name = f"{uid}_report.pdf"
        out_path = UPLOAD_FOLDER / out_name

        try:
            cmd = [sys.executable, str(HR_SCRIPT), str(in_path), "-o", str(out_path)]
            if pilot:
                cmd.extend(["--pilot", pilot])
            if serial:
                cmd.extend(["--serial", serial])
            result = subprocess.run(cmd, capture_output=True, text=True, timeout=180)

            if result.returncode != 0 or not out_path.exists():
                err = result.stderr or result.stdout or "Unknown error"
                flash(f"Report generation failed: {err[:500]}", "error")
                return render_template_string(HTML_PAGE, show_result=False, previews=[],
                                              pilot=pilot, serial=serial)

            merge_explain(out_path, uid)
            previews = make_previews(out_path, uid)
            flash("Report generated successfully!", "success")
            return render_template_string(HTML_PAGE, show_result=True,
                                          filename=out_name, previews=previews,
                                          pilot=pilot, serial=serial)

        except Exception as e:
            flash(f"Error: {str(e)}", "error")
            return render_template_string(HTML_PAGE, show_result=False, previews=[],
                                          pilot=pilot, serial=serial)

    return render_template_string(HTML_PAGE, show_result=False, previews=[], pilot="", serial="")


@app.route("/service-worker.js")
def service_worker():
    return send_file(BASE_DIR / "static" / "service-worker.js", mimetype="application/javascript")


@app.route("/preview/<filename>")
def preview_image(filename):
    name = Path(filename).name
    path = UPLOAD_FOLDER / name
    if not path.exists():
        return "File not found", 404
    return send_file(str(path), mimetype="image/png")


@app.route("/download/<filename>")
def download_file(filename):
    name = Path(filename).name
    path = UPLOAD_FOLDER / name
    if not path.exists():
        return "File not found", 404
    return send_file(str(path), as_attachment=True, download_name=filename)

if __name__ == "__main__":
    app.run(host="0.0.0.0", port=int(os.environ.get("PORT", 5000)), debug=False)