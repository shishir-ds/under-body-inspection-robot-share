"""Minimal Gemini-on-Vertex client (REST, needs only `requests` and a logged-in gcloud). Never prints tokens.
Project / location come from the environment: GOOGLE_CLOUD_PROJECT, GOOGLE_CLOUD_LOCATION (default global)."""
import base64, io, json, os, subprocess, threading, time
import requests
from PIL import Image

PROJECT = os.environ.get("GOOGLE_CLOUD_PROJECT", "<your-gcp-project>"); LOCATION = os.environ.get("GOOGLE_CLOUD_LOCATION", "global")
_tok = {"v": None, "t": 0.0}; _lock = threading.Lock()

def _token():
    with _lock:
        if _tok["v"] is None or time.time() - _tok["t"] > 1500:
            _tok["v"] = subprocess.check_output(["gcloud", "auth", "print-access-token"], text=True).strip(); _tok["t"] = time.time()
        return _tok["v"]

def jpeg_b64(path, max_side=1280):
    im = Image.open(path).convert("RGB"); s = max_side / max(im.size)
    if s < 1: im = im.resize((int(im.width * s), int(im.height * s)))
    b = io.BytesIO(); im.save(b, "JPEG", quality=92); return base64.b64encode(b.getvalue()).decode()

def ask(model, prompt, image_path, retries=3):
    host = "aiplatform.googleapis.com" if LOCATION == "global" else f"{LOCATION}-aiplatform.googleapis.com"
    url = f"https://{host}/v1/projects/{PROJECT}/locations/{LOCATION}/publishers/google/models/{model}:generateContent"
    body = {"contents": [{"role": "user", "parts": [{"inline_data": {"mime_type": "image/jpeg", "data": jpeg_b64(image_path)}}, {"text": prompt}]}],
            "generationConfig": {"temperature": 0.0, "responseMimeType": "application/json"}}
    for k in range(retries):
        r = requests.post(url, headers={"Authorization": f"Bearer {_token()}"}, json=body, timeout=180)
        if r.status_code == 200:
            d = r.json()
            try: txt = "".join(p.get("text", "") for p in d["candidates"][0]["content"]["parts"]); u = d.get("usageMetadata", {})
            except (KeyError, IndexError): return dict(error="no candidates", raw=json.dumps(d)[:400])
            return dict(text=txt, tokens_in=u.get("promptTokenCount"), tokens_out=u.get("candidatesTokenCount"))
        if r.status_code in (429, 500, 503): time.sleep(5 * (k + 1)); continue
        return dict(error=f"HTTP {r.status_code}", raw=r.text[:400])
    return dict(error="retries exhausted")
