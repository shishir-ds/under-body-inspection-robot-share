"""Class list and prompt for asking a VLM to find defects in an under-body photo. Class names match perception/common.py DEFECTS."""
CLASSES = {
    "rust": "orange / brown corrosion on metal (flaking, pitting, scale)",
    "oil_leak": "wet dark oil film, drips or streaks leaking from a part",
    "grease": "thick dark grease smears or build-up on a part",
    "tyre_worn": "tyre with worn tread or worn sidewall (box the worn tyre area)",
    "tyre_cut": "cuts, cracks or splits in the tyre rubber (box the damaged area)",
    "tyre_bulge": "bulge or bubble in the tyre sidewall",
    "strut_leak": "shock absorber / strut with oil leaking down its body",
    "strut_bent": "shock absorber / strut that is bent or kinked",
    "spring_broken": "coil spring with a fractured, broken or collapsed turn (box the break)",
    "arm_bent": "control arm / suspension arm that is bent, bowed, cracked or deformed",
    "rotor_worn": "brake disc (rotor) that is deeply scored, grooved, lipped or heavily corroded",
}

def build_prompt():
    lines = "\n".join(f'- "{k}": {v}' for k, v in CLASSES.items())
    return ("You are inspecting a photo of a car's underbody, suspension, tyres or brakes for defects.\n"
            "Find every visible defect of these types, and only these:\n" + lines + "\n\n"
            "Rules: only report a defect you can actually see. If a part looks healthy, report nothing for it. If the photo shows no defect, return an empty list.\n"
            "Ordinary dirt, mud, dust, road grime and light surface staining are normal on a real underbody and are NOT defects: do not label them as rust, grease or oil_leak. "
            "Report rust only for real corrosion (flaking, pitting, scale on bare metal), grease or oil only when wet or thick and dark.\n"
            "Return JSON only: a list of objects with keys \"label\" (one of the names above), \"box_2d\" ([ymin, xmin, ymax, xmax], integers 0-1000 relative to the image), "
            "\"confidence\" (0.0-1.0) and \"why\" (max 12 words).")
