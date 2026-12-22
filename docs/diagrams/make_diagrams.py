"""Draw the two pipeline diagrams as SVG (no dependencies): runtime_pipeline.svg (what runs on the robot) and training_pipeline.svg (data, labelling, fine-tuning, export).
Status colours: green = done and measured, amber = in progress / partly tested, grey = planned, blue = cloud, dark = robot hardware.
Run: python make_diagrams.py   (then render a PNG with: qlmanage -t -s 2400 -o . runtime_pipeline.svg)"""
from pathlib import Path
from xml.sax.saxutils import escape

OUT = Path(__file__).parent
FILL = {"done": ("#e8f5e9", "#2e7d32"), "wip": ("#fff8e1", "#f9a825"), "plan": ("#f1f3f4", "#78909c"), "cloud": ("#e3f2fd", "#1565c0"),
        "hw": ("#eceff1", "#37474f"), "safe": ("#ffebee", "#c62828"), "data": ("#f3e5f5", "#6a1b9a")}

class Svg:
    def __init__(s, w, h): s.w, s.h, s.o = w, h, []
    def a(s, x): s.o.append(x)
    def text(s, x, y, t, size=14, c="#222", anchor="start", bold=False):
        s.a(f'<text x="{x}" y="{y}" font-size="{size}" fill="{c}" text-anchor="{anchor}" font-weight="{"700" if bold else "400"}">{escape(t)}</text>')
    def box(s, x, y, w, h, title, lines=(), kind="plan", tsize=15, lsize=12.5, tag=None):
        f, st = FILL[kind]; s.a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="9" fill="{f}" stroke="{st}" stroke-width="2"/>')
        s.text(x + 11, y + 22, title, tsize, "#111", bold=True)
        for i, l in enumerate(lines): s.text(x + 11, y + 42 + i * 17, l, lsize, "#37474f")
        if tag: s.a(f'<rect x="{x + w - 8 - 7 * len(tag)}" y="{y + 6}" width="{7 * len(tag) + 4}" height="17" rx="8" fill="{st}"/>'); s.text(x + w - 6 - 7 * len(tag) + 2, y + 18.5, tag, 11, "#fff", bold=True)
    def group(s, x, y, w, h, title, c="#90a4ae"):
        s.a(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="14" fill="none" stroke="{c}" stroke-width="2" stroke-dasharray="7 5"/>'); s.text(x + 14, y - 8, title, 15, c, bold=True)
    def arrow(s, x1, y1, x2, y2, label=None, c="#455a64", dash=False):
        d = ' stroke-dasharray="6 4"' if dash else ""
        s.a(f'<line x1="{x1}" y1="{y1}" x2="{x2}" y2="{y2}" stroke="{c}" stroke-width="2.2"{d} marker-end="url(#ah)"/>')
        if label: s.text((x1 + x2) / 2 + 6, (y1 + y2) / 2 - 6, label, 11.5, c)
    def legend(s, x, y, items):
        for i, (k, lab) in enumerate(items):
            f, st = FILL[k]; s.a(f'<rect x="{x + i * 230}" y="{y}" width="18" height="18" rx="4" fill="{f}" stroke="{st}" stroke-width="2"/>'); s.text(x + 26 + i * 230, y + 14, lab, 13, "#333")
    def save(s, name):
        head = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {s.w} {s.h}" font-family="Arial, Helvetica, sans-serif"><defs><marker id="ah" markerWidth="10" markerHeight="8" refX="9" refY="4" orient="auto">'
                f'<path d="M0,0 L10,4 L0,8 z" fill="#455a64"/></marker></defs><rect width="{s.w}" height="{s.h}" fill="#ffffff"/>')
        (OUT / name).write_text(head + "\n".join(s.o) + "</svg>"); print("wrote", name)

# =========================================================== 1. RUNTIME (working) PIPELINE
def runtime():
    s = Svg(2300, 1360)
    s.text(30, 40, "Under-vehicle inspection robot: working pipeline (what runs on the robot)", 26, "#111", bold=True)
    s.text(30, 64, "Engine is OFF during inspection, so thermal camera and ultrasound mic are not fitted (deferred). Safety and motion are always on the robot; the VLM runs on the robot, with the cloud only as an optional helper.", 13, "#555")
    s.legend(30, 82, [("done", "built / measured"), ("wip", "partly tested"), ("plan", "planned"), ("cloud", "cloud (optional)"), ("safe", "safety, always on")])

    # sensors
    s.group(30, 150, 2240, 150, "1. Sensors on the robot", "#37474f")
    sens = [("Head RGB camera", ["+ LED ring light", "main defect sensor"]), ("Multi-zone ToF 8x8", ["stand-off distance,", "local depth"]), ("Thickness probe", ["ultrasonic, contact,", "on a gimbal"]),
            ("Front camera", ["driving, obstacles,", "car wheels"]), ("2 upward cameras", ["stereo pair: depth,", "visual odometry"]), ("IMU", ["tilt, bumps,", "100+ Hz"]),
            ("Encoders", ["wheels (odometry)", "and every joint"]), ("6 proximity ToF", ["on boom and elbow:", "live collision backstop"])]
    for i, (t, l) in enumerate(sens): s.box(46 + i * 277, 168, 262, 118, t, l, "hw", tag="v5" if i in (1, 7) else None)

    # always-on
    s.group(30, 345, 2240, 150, "2. Always on, for the whole inspection", "#c62828")
    ao = [("Safety monitor", ["hard stop: too close, stall, tilt, bump", "overrides every stage"], "safe", "STM32 MCU (real time)"),
          ("Self-collision check", ["blocks arm poses that hit the robot", "joint encoders + geometry"], "done", "our code"),
          ("Localisation", ["robot pose in the car frame", "wheel odometry + IMU + visual odometry"], "plan", "EKF"),
          ("Mapping", ["3D map of the underbody, free space", "stereo + head views + ToF"], "plan", "nvblox (needs a Qualcomm alternative)"),
          ("Recorder + health", ["every sensor with pose, time-stamped", "battery, temperature, link"], "plan", "ROS 2 bag")]
    for i, (t, l, k, p) in enumerate(ao): s.box(46 + i * 446, 363, 430, 118, t, l + [p], k)
    s.arrow(1150, 300, 1150, 345, "sensor data feeds all five", "#78909c")

    # mission controller
    s.box(30, 530, 2240, 56, "Mission controller (state machine, our code): stage 0 -> 9, loops back from 8 to 4 at most twice per candidate", [], "wip", tsize=16)

    # stages row 1
    s.group(30, 625, 2240, 270, "3. Inspection stages, part 1: get under the car and understand it", "#2e7d32")
    r1 = [("0. Start-up + self-test", ["joint sweep, sensor checks, probe on", "test block; car make / model"], "wip", "our code"),
          ("1. Drive under, set car frame", ["clearance check (>= 95 mm), drive in,", "find wheels, set car frame"], "plan", "Nav2 + wheel finder"),
          ("2. Overview sweep", ["fixed pattern, photo every 30-40 cm,", "60 % overlap, builds the 3D map"], "wip", "scripted poses (sim tour)"),
          ("3. Understand the car", ["fine-tuned VLM: which defects per photo (boxes planned);", "geometry checks; merge duplicates; part map"], "done", "Cosmos-Reason2-2B, local"),
          ("4. Plan close-ups", ["medium-confidence candidates, must-check", "parts, unseen surfaces; distance / angle"], "plan", "coverage planner + cuMotion")]
    for i, (t, l, k, p) in enumerate(r1): s.box(46 + i * 446, 645, 430, 128, t, l + [p], k)
    for i in range(4): s.arrow(46 + i * 446 + 430, 709, 46 + (i + 1) * 446, 709)
    s.text(46, 806, "Stage 3 (proven on photos): fine-tuned model recall 0.78, 0 of 20 healthy false alarms; about 0.6-1.7 s per photo. Gemini Flash scores 0.81.", 13, "#2e7d32", bold=True)
    s.text(46, 828, "Low-confidence photos can be sent to Gemini in the cloud, if the link is up and the customer allows images to leave the site; otherwise they go to 'needs a person'.", 12.5, "#1565c0")

    # stages row 2
    s.group(30, 925, 2240, 170, "4. Inspection stages, part 2: look closer, judge, decide", "#2e7d32")
    r2 = [("5. Move + capture (guarded)", ["base moves, arm path avoids the map;", "last cm: slow move that stops on the ToF"], "plan", "Nav2 + cuMotion"),
          ("6. Judge each close-up", ["VLM on RGB + sensor facts as text", "(ToF distance / angle); left-right pairs"], "done", "fine-tuned VLM + rules"),
          ("7. Contact measurement", ["only on confirmed rust: probe on rust AND", "on a clean spot (local reference)"], "wip", "probe routine"),
          ("8. Decide", ["high confidence: accept; medium: look again", "(max 2); unclear: needs a person"], "plan", "rules (our code)"),
          ("9. Leave + report", ["fold arm, drive out; findings on 3D map,", "photos, thickness, coverage, per-finding text"], "wip", "report builder")]
    for i, (t, l, k, p) in enumerate(r2): s.box(46 + i * 446, 945, 430, 128, t, l + [p], k)
    for i in range(4): s.arrow(46 + i * 446 + 430, 1009, 46 + (i + 1) * 446, 1009)
    s.arrow(1760, 945, 2000, 775, "retry from a new angle / distance (max 2)", "#c62828", True)
    s.arrow(2045, 1073, 2045, 1130, None, "#455a64")

    # outputs + compute
    s.box(1500, 1130, 770, 98, "Output: inspection report", ["findings with severity + evidence, on a 3D map and top-down drawing; overview and close-up photos;", "thickness numbers; coverage % per part; list of items that need a person"], "done", tsize=16)
    s.group(30, 1142, 1420, 190, "5. Where it runs (Arduino Ventuno Q: Qualcomm IQ8, 16 GB shared RAM, 40 TOPS NPU + STM32H5 MCU)", "#6a1b9a")
    s.box(46, 1160, 450, 150, "STM32H5 microcontroller", ["real time, under 1 ms:", "safety monitor, motor control,", "proximity ToF, IMU, CAN-FD to drives"], "safe")
    s.box(512, 1160, 450, 150, "Qualcomm IQ8 application processor", ["localisation, mapping, mission controller,", "cameras (3 MIPI CSI + USB), ToF, recorder;", "VLM served with llama.cpp (GGUF + mmproj)"], "wip")
    s.box(978, 1160, 458, 150, "Fine-tuned VLM (local)", ["Cosmos-Reason2-2B, LoRA, 16-bit or 4-bit GGUF", "speed on the board: NOT MEASURED yet", "(M4 Mac: 1.7 s a photo, L4 GPU: 0.6 s)"], "done")
    s.box(1500, 1248, 770, 84, "Cloud helper (optional)", ["Gemini for hard or low-confidence photos, only if the link is up and images may leave the site;", "the robot never depends on it. Otherwise: 'needs a person'."], "cloud")
    s.save("runtime_pipeline.svg")

# =========================================================== 2. TRAINING / DATA PIPELINE
def training():
    s = Svg(2300, 1200)
    s.text(30, 40, "Defect model: data, labelling, fine-tuning and export pipeline (done offline, not on the robot)", 26, "#111", bold=True)
    s.text(30, 64, "Task today: photo -> list of which of 11 defect classes are visible (JSON). Next: add boxes. Held-out benchmark = 120 photos never used for training.", 13, "#555")
    s.legend(30, 82, [("done", "done and measured"), ("wip", "in progress / testing"), ("plan", "planned"), ("cloud", "cloud service / GPU"), ("data", "data store")])

    # column headers
    for x, t in [(30, "A. Data sources"), (520, "B. Clean + label"), (1010, "C. Dataset"), (1420, "D. Fine-tune"), (1840, "E. Export + test")]: s.text(x, 140, t, 18, "#37474f", bold=True)

    # A sources
    src = [("Your bucket photos", ["318 underbody photos, 10 defect folders", "(gs://training_data_ml/...)"], "done"),
           ("Kaggle datasets", ["tyres, rust, oil leaks, mech parts", "licence checked per set"], "done"),
           ("Web scrape (Commons, Openverse)", ["1,049 candidates, licence + author recorded", "keyword search is noisy"], "done"),
           ("Isaac Sim renders", ["9,020 images + part masks (v2, v4)", "not realistic, box labels unreliable"], "done"),
           ("Real workshop / scrapyard photos", ["springs, shocks, arms, healthy underbody", "biggest data gap"], "plan"),
           ("Robot recordings", ["every inspection is logged with pose", "feeds the next training round"], "plan")]
    for i, (t, l, k) in enumerate(src): s.box(30, 160 + i * 118, 450, 100, t, l, k, tag="more data" if i >= 4 else None)

    # B clean + label
    s.box(520, 160, 450, 100, "Gemini Flash filter", ["keeps photos that really show the defect on", "a vehicle part: about 1 in 10 of scraped photos"], "cloud")
    s.box(520, 278, 450, 100, "Cosmos Transfer 2.5 (A100)", ["makes Isaac renders look real (depth + seg", "control). Defects vanish or move: label AFTER"], "wip")
    s.box(520, 396, 450, 120, "Gemini Pro labelling", ["presence labels: done (545 photos, 89 % confirm", "the folder). Boxes: testing on 176 Cosmos images"], "wip")
    s.box(520, 534, 450, 100, "Human spot-check", ["10-30 % of boxes and labels; the folder names", "are noisy, Gemini is not perfect"], "plan")
    s.box(520, 652, 450, 100, "Healthy underbody photos", ["only 13 so far; Cosmos 'neutral' scenes could", "supply many; fixes false alarms"], "plan")
    for i in range(6): s.a(f'<line x1="480" y1="{210 + i * 118}" x2="500" y2="{210 + i * 118}" stroke="#455a64" stroke-width="2.2"/>')
    s.a('<line x1="500" y1="210" x2="500" y2="800" stroke="#455a64" stroke-width="2.2"/>'); s.arrow(500, 210, 520, 210); s.arrow(500, 328, 520, 328); s.arrow(500, 446, 520, 446)
    s.text(30, 872, "Isaac renders go through Cosmos first; real photos go through the filter and Gemini labelling.", 12.5, "#6a1b9a")
    s.arrow(745, 260, 745, 278); s.arrow(745, 378, 745, 396); s.arrow(745, 516, 745, 534); s.arrow(745, 634, 745, 652, None, "#b0bec5", True)

    # C dataset
    s.box(1010, 160, 370, 130, "Training set + validation", ["353 train / 39 val photos (after Gemini", "'usable' filter), rare classes repeated", "classes: rust and tyre_cut dominate (73 %)"], "data")
    s.box(1010, 308, 370, 130, "Held-out benchmark (never trained)", ["120 photos: 10 per defect (bucket) +", "20 healthy mechanical parts (Kaggle)", "the only honest score"], "done")
    s.box(1010, 456, 370, 100, "Bundle for the GPU machine", ["images + train.jsonl + val.jsonl, 120 MB", "(pack_bundle.py)"], "done")
    s.arrow(970, 450, 1010, 225); s.arrow(1195, 290, 1195, 308, None, "#b0bec5", True); s.arrow(1195, 438, 1195, 456, None, "#b0bec5", True)

    # D fine-tune
    s.box(1420, 160, 380, 150, "LoRA fine-tune on a GPU VM", ["base: nvidia/Cosmos-Reason2-2B (Qwen3-VL)", "vision tower frozen; 17.4 M trainable params", "L4 24 GB, bf16, 3 epochs, 15 min, about $1"], "cloud")
    s.box(1420, 328, 380, 112, "Weights & Biases", ["loss, learning rate, grad norm every step;", "validation scores per epoch (project", "underbody-vlm)"], "cloud")
    s.box(1420, 458, 380, 120, "Speed fix (found by profiling)", ["Conv3d patch embed fell back to a slow path:", "10 s per photo; swapped for an equivalent", "matrix multiply: 60x faster, same output"], "done")
    s.arrow(1380, 225, 1420, 225); s.arrow(1610, 310, 1610, 328, None, "#1565c0", True)

    # E export + test
    s.box(1840, 160, 430, 112, "Merge LoRA -> GGUF", ["llama.cpp converter: language model (F16 or", "Q4) + vision file (mmproj). Restore the", "standard patch-embed shape first"], "done")
    s.box(1840, 290, 430, 120, "Benchmark (bench.py) + HF eval", ["same 120 photos, same prompt (image FIRST),", "scored for recall, wrong classes, healthy false", "alarms, seconds per photo"], "done")
    s.box(1840, 428, 430, 150, "Results so far", ["Fine-tuned Cosmos 2B: recall 0.78, 0/20 false alarms", "Untuned Cosmos 2B: 0.55    Gemini Flash: 0.81", "Same 0.78 in llama.cpp (M4 Mac, 1.7 s a photo)", "Earlier 0.49 was a bug: image placed after text"], "done")
    s.arrow(1800, 235, 1840, 216); s.arrow(2055, 272, 2055, 290); s.arrow(2055, 410, 2055, 428, None, "#b0bec5", True)
    s.box(1840, 600, 430, 100, "Deploy to the robot", ["Ventuno Q (llama.cpp): speed to be measured", "Q4 build: accuracy cost to be checked"], "plan")
    s.arrow(2055, 578, 2055, 600)

    # feedback loop and pilot
    s.box(30, 880, 1350, 118, "Next: more realistic data with Cosmos, then boxes", ["1. Gemini boxes the 176 existing Cosmos images, to measure how many show a believable defect (running now).", "2. If good: generate about 1,000 images on the A100 (about 2.5 h, about $12-15): neutral prompts -> healthy photos; named-defect prompts -> defect photos.",
        "3. Gemini boxes + spot-check -> retrain with boxes -> score mAP50 on real photos (needs the 41 hand-labelled test photos from the Linux machine)."], "wip", tsize=16)
    s.text(30, 1175, "Feedback loop: robot recordings -> new photos -> Gemini relabel + spot-check -> retrain -> redeploy.", 14, "#6a1b9a", bold=True)
    s.box(30, 1040, 1350, 100, "Known weak spots", ["Rare classes have only 3-30 training photos (springs, grease, bent arms, shock leaks). Healthy training photos: 13.", "Benchmark: 10 photos per class (1-2 photos is noise), folder labels noisy, healthy set is generic parts, not real underbody photos."], "plan", tsize=16)
    s.group(1420, 740, 850, 400, "Where each step runs", "#6a1b9a")
    for i, (t, l, k) in enumerate([("Your Mac (M4, 16 GB)", ["scraping, filters, dataset build, llama.cpp benchmark", "GGUF conversion"], "data"), ("Google Cloud", ["Vertex AI: Gemini filter and labels", "L4 VM (Singapore): fine-tune; A100 (us-central1): Cosmos"], "cloud"), ("Hugging Face / Kaggle / W&B", ["model weights (gated), datasets, run tracking", "tokens kept in git-ignored .env files"], "plan")]):
        s.box(1440, 765 + i * 122, 810, 106, t, l, k)
    s.save("training_pipeline.svg")

if __name__ == "__main__":
    runtime(); training()
