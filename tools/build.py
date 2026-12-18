"""Bake data/content.json into the site's static files.

Run after every edit to data/content.json:

    python tools/build.py

It rewrites, in place:
  * index.html  - the status pill, highlights, Featured Work, Additional Experience and the
                  JSON-LD structured data, each between <!-- build:NAME --> markers. The page then
                  has its full text without JavaScript, which is what search engines, AI agents and
                  resume tools that follow your link actually read. The page's JavaScript only adds
                  behaviour (carousels, Read more) on top of this HTML.
  * llms.txt    - a plain-text summary of the site for AI agents (https://llmstxt.org).

Pass --check to fail (exit 1) without writing if any of those files is out of date.
Standard library only.
"""
import html
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SITE = "https://avipunjabi.com/"
IMG_WIDTHS = [640, 960, 1440, 1920]
SIZES = "(max-width: 1008px) calc(100vw - 50px), 910px"

# Who the site is about. Edit here; it feeds the structured data and llms.txt.
PERSON = {
    "name": "Avi Punjabi",
    "headline": "Mechanical Engineer, EIT | Robotics, Controls, Mechatronics & Mechanical Design",
    "jobTitle": "Mechanical Engineer",
    "email": "avipunjabi10@gmail.com",
    "linkedin": "https://www.linkedin.com/in/avi-punjabi/",
    "location": ("Berkeley", "CA", "US"),
    "summary": (
        "Mechanical engineer (EIT) and UC Berkeley MEng student in Control of Robotic and Autonomous "
        "Systems, working across robotics, controls, mechatronics, and mechanical design: robot kinematics, "
        "model predictive control, perception, sensor fusion, embedded data acquisition, and hardware validation."
    ),
    "facts": [
        "U.S. citizen, with ITAR-controlled engineering work at Acutronic Actuation and Space Kinetic",
        "Engineer in Training (EIT); passed the Fundamentals of Engineering (FE) Mechanical exam",
        "M.Eng. Mechanical Engineering, UC Berkeley, Control of Robotic and Autonomous Systems (08/2026 - 05/2027)",
        "B.S. Mechanical Engineering, Minor in Computer Science, Texas A&M University (08/2022 - 05/2026)",
        "UC Berkeley relevant coursework: Introduction to Robotics, Advanced Control Systems I, "
        "Experiential Advanced Control Design I; planned for Spring 2027: Experiential Advanced Control Design II, "
        "Advanced Product Development",
        "Texas A&M relevant coursework: Dynamic Systems & Controls, Advanced System Dynamics & Controls, "
        "Dynamics & Vibrations, Engineering Analysis (Numerical Methods), Machine Learning for Mechanical Engineers, "
        "Data Structures & Algorithms, Computer Organization, Principles of Electrical Engineering, "
        "Mechanical Measurements, Solid Mechanics, Solid Mechanics in Mechanical Design, "
        "Geometric Modeling for Mechanical Design, Materials & Manufacturing Selection in Design",
    ],
    # Mirrors the Skills section of the resume, plus PID tuning (Aggie Robotics).
    "knowsAbout": [
        "Control system design", "Model predictive control", "PID control", "Robot kinematics", "Robot dynamics",
        "Reinforcement learning", "Kalman filtering", "Sensor fusion", "Signal conditioning", "Computer vision",
        "Camera calibration", "Motion planning", "C++", "Python", "ROS 2", "MATLAB", "MuJoCo", "Docker", "OpenCV",
        "Git", "Linux", "Universal Robots arms", "Embedded systems programming", "ESP32", "STM32", "CAN bus", "I2C",
        "SPI", "UART", "Circuit design", "Rapid prototyping", "3D printing", "Data acquisition",
        "Testing and validation", "SolidWorks", "Siemens NX", "ANSYS", "Finite element analysis",
        "Computational fluid dynamics", "Thermal analysis", "Mechanical design", "GD&T", "FMEA",
        "Design for manufacturing", "Pneumatics",
    ],
}


def esc(s):
    return html.escape(str(s), quote=True)


def new_tab_link(url, label):
    return (f'<a href="{esc(url)}" target="_blank" rel="noopener">{esc(label)} '
            f'<span aria-hidden="true">↗</span><span class="sr-only">(opens in a new tab)</span></a>')


# ---------------------------------------------------------------- HTML pieces

def render_media(im):
    if im.get("video"):
        poster = f' poster="images/{esc(im["poster"])}-1440.webp"' if im.get("poster") else ""
        label = im.get("alt") or im.get("caption") or "Video"
        # Never autoplays; preload="none" means the file only downloads once someone presses play.
        return (f'<video src="{esc(im["video"])}"{poster} preload="none" controls playsinline muted '
                f'width="1920" height="960" aria-label="{esc(label)}"></video>')
    srcset = ", ".join(f'images/{im["file"]}-{w}.webp {w}w' for w in IMG_WIDTHS)
    return (f'<img src="images/{esc(im["file"])}-960.webp" srcset="{esc(srcset)}" sizes="{SIZES}" '
            f'width="1920" height="960" alt="{esc(im.get("alt") or im.get("caption") or "")}" '
            f'loading="lazy" decoding="async" draggable="false">')


def render_carousel(p):
    imgs = p["images"]
    slides = "".join(
        f'<div class="carousel-slide" data-caption="{esc(im.get("caption", ""))}"'
        f'{" data-video" if im.get("video") else ""}>{render_media(im)}</div>'
        for im in imgs)
    count = f"1 / {len(imgs)}" if len(imgs) > 1 else ""
    return (f'<div class="carousel"><div class="carousel-track">{slides}</div></div>'
            f'<p class="carousel-caption"><span class="carousel-cap">{esc(imgs[0].get("caption", ""))}</span>'
            f'<span class="carousel-count" aria-hidden="true">{count}</span></p>')


NOTE_ICON = ('<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" aria-hidden="true">'
             '<circle cx="12" cy="12" r="9"/><path d="M12 8v5"/><path d="M12 16.5v.5"/></svg>')


def render_project(p):
    pid = esc(p["id"])
    out = [f'<article class="spec" id="{pid}" aria-labelledby="{pid}-title">']
    if p.get("images"):
        out.append(render_carousel(p))
    elif p.get("imageNote"):
        out.append(f'<div class="carousel-note">{NOTE_ICON}<span>{esc(p["imageNote"])}</span></div>')
    out.append('<div class="spec-body"><div class="spec-head"><div>'
               f'<span class="spec-code">{esc(p["code"])}</span>'
               f'<h3 class="spec-title" id="{pid}-title">{esc(p["title"])}</h3>'
               f'<p class="spec-org"><strong>{esc(p["role"])}</strong> — {esc(p["org"])}</p>'
               f'</div><div class="spec-meta">{esc(p["dates"])}</div></div>')
    rows = []
    if p.get("problem"):
        rows.append(f'<div class="case-row"><dt>Challenge</dt><dd><p>{esc(p["problem"])}</p></dd></div>')
    if p.get("approach"):
        items = "".join(f"<li>{esc(a)}</li>" for a in p["approach"])
        # data-more: collapsed behind "Read more" once the page's JavaScript runs.
        rows.append(f'<div class="case-row" id="{pid}-approach" data-more><dt>Approach</dt><dd><ul>{items}</ul></dd></div>')
    if p.get("outcome"):
        rows.append(f'<div class="case-row"><dt>Outcome</dt><dd><p>{esc(p["outcome"])}</p></dd></div>')
    out.append(f'<dl class="case">{"".join(rows)}</dl>')
    chips = "".join(f'<li class="chip">{esc(t)}</li>' for t in p.get("tags", []))
    out.append(f'<ul class="chip-row" aria-label="Tools and skills">{chips}</ul>')
    links = [l for l in p.get("links", []) if l and l.get("url")]
    if links:
        out.append('<p class="spec-links">' + "".join(new_tab_link(l["url"], l.get("label") or "Link") for l in links) + "</p>")
    out.append("</div></article>")
    return "".join(out)


def render_experience(x):
    parts = [f'<h3 class="exp-title">{esc(x["title"])}</h3>', f'<div class="exp-org">{esc(x["org"])}</div>']
    if x.get("context"):
        parts.append(f'<p class="exp-context">{esc(x["context"])}</p>')
    if x.get("points"):
        parts.append('<ul class="exp-points">' + "".join(f"<li>{esc(t)}</li>" for t in x["points"]) + "</ul>")
    if x.get("link") and x["link"].get("url"):
        parts.append(f'<p class="exp-link">{new_tab_link(x["link"]["url"], x["link"].get("label") or "Link")}</p>')
    return (f'<article class="exp-card"><div class="exp-body"><div class="exp-when">{esc(x["dates"])}</div>'
            f'<div>{"".join(parts)}</div></div></article>')


def render_highlights(hls):
    return "".join(
        f'<li><a href="#{esc(x.get("project") or "projects")}"><span class="hl-value">{esc(x["value"])}</span>'
        f'<span class="hl-label">{esc(x["label"])}</span></a></li>' for x in hls)


# ---------------------------------------------------------------- structured data

def json_ld(data):
    person_id = SITE + "#person"
    city, region, country = PERSON["location"]
    person = {
        "@type": "Person", "@id": person_id, "name": PERSON["name"], "url": SITE,
        "image": SITE + "images/headshot-800.webp", "email": "mailto:" + PERSON["email"],
        "jobTitle": PERSON["jobTitle"], "description": PERSON["summary"],
        "address": {"@type": "PostalAddress", "addressLocality": city, "addressRegion": region, "addressCountry": country},
        "nationality": {"@type": "Country", "name": "United States"},
        "alumniOf": {"@type": "CollegeOrUniversity", "name": "Texas A&M University"},
        "affiliation": {"@type": "CollegeOrUniversity", "name": "University of California, Berkeley"},
        "hasCredential": [
            {"@type": "EducationalOccupationalCredential", "name": "Engineer in Training (EIT)",
             "credentialCategory": "certification"},
            {"@type": "EducationalOccupationalCredential", "name": "Fundamentals of Engineering (FE) exam, Mechanical (passed)",
             "credentialCategory": "certification"},
            {"@type": "EducationalOccupationalCredential", "name": "B.S. Mechanical Engineering, Minor in Computer Science",
             "credentialCategory": "degree", "recognizedBy": {"@type": "CollegeOrUniversity", "name": "Texas A&M University"}},
        ],
        "knowsAbout": PERSON["knowsAbout"],
        "seeks": {"@type": "Demand", "description": data.get("status", "")},
        "sameAs": [PERSON["linkedin"]],
    }
    works = []
    for p in data.get("projects", []):
        w = {"@type": "CreativeWork", "@id": SITE + "#" + p["id"], "name": p["title"], "url": SITE + "#" + p["id"],
             "creator": {"@id": person_id}, "description": p.get("outcome") or p.get("problem", ""),
             "keywords": ", ".join(p.get("tags", []))}
        for l in p.get("links", []):
            if "github.com" in l.get("url", ""):
                w["@type"] = ["CreativeWork", "SoftwareSourceCode"]
                w["codeRepository"] = l["url"]
            else:
                w.setdefault("subjectOf", []).append({"@type": "WebPage", "name": l.get("label"), "url": l["url"]})
        works.append(w)
    person["workExample"] = [{"@id": w["@id"]} for w in works]
    page = {"@type": "ProfilePage", "@id": SITE, "url": SITE, "name": f'{PERSON["name"]} — {PERSON["headline"]}',
            "mainEntity": {"@id": person_id}}
    graph = {"@context": "https://schema.org", "@graph": [page, person] + works}
    body = json.dumps(graph, ensure_ascii=False, indent=2).replace("</", "<\\/")
    return f'<script type="application/ld+json">\n{body}\n</script>'


# ---------------------------------------------------------------- llms.txt

def llms_txt(data):
    L = [f'# {PERSON["name"]}', "", f'> {PERSON["summary"]}', ""]
    L += [f"- Status: {data.get('status', '')}"] + [f"- {f}" for f in PERSON["facts"]]
    L += [f'- Location: {", ".join(PERSON["location"][:2])}', "",
          "## Resume", "",
          f"- [Resume (Markdown)]({SITE}resume.md): the full one-page resume as plain text",
          f"- [Resume (PDF)]({SITE}Avi_Punjabi_Resume.pdf)",
          f"- [Portfolio (PDF)]({SITE}Avi_Punjabi_Portfolio.pdf): project case studies with photos", "",
          "## Featured work", ""]
    for p in data.get("projects", []):
        line = f'- [{p["title"]}]({SITE}#{p["id"]}): {p["role"]}, {p["org"]}, {p["dates"]}. {p.get("outcome", "")}'
        links = [l for l in p.get("links", []) if l.get("url")]
        if links:
            line += " Links: " + ", ".join(f'[{l["label"]}]({l["url"]})' for l in links) + "."
        L.append(line)
    L += ["", "## Additional experience", ""]
    for x in data.get("experience", []):
        L.append(f'- {x["title"]}, {x["org"]}, {x["dates"]}. {x.get("context", "")}')
    L += ["", "## Contact", "",
          f'- Email: {PERSON["email"]}', f'- [LinkedIn]({PERSON["linkedin"]})', ""]
    return "\n".join(L)


# ---------------------------------------------------------------- main

def replace_region(doc, name, content, nl):
    pat = re.compile(r"(<!-- build:%s -->)(.*?)(<!-- /build:%s -->)" % (name, name), re.S)
    if len(pat.findall(doc)) != 1:
        sys.exit(f"index.html needs exactly one <!-- build:{name} --> ... <!-- /build:{name} --> pair")
    return pat.sub(lambda m: m.group(1) + nl + content + nl + m.group(3), doc)


def render_status(status):
    # Each " · "-separated part of the status gets its own line in the pill.
    return "".join(f'<span class="status-part">{esc(part)}</span>' for part in status.split(" · "))


def main():
    check = "--check" in sys.argv
    data = json.loads((ROOT / "data/content.json").read_text(encoding="utf-8"))
    index = ROOT / "index.html"
    raw = index.read_bytes().decode("utf-8")
    nl = "\r\n" if "\r\n" in raw else "\n"
    doc = raw
    doc = replace_region(doc, "status", render_status(data.get("status", "")), "")
    doc = replace_region(doc, "highlights", render_highlights(data.get("highlights", [])), nl)
    doc = replace_region(doc, "projects", nl.join(render_project(p) for p in data.get("projects", [])), nl)
    doc = replace_region(doc, "experience", nl.join(render_experience(x) for x in data.get("experience", [])), nl)
    doc = replace_region(doc, "jsonld", json_ld(data).replace("\n", nl), nl)
    llms = ROOT / "llms.txt"
    # Keep llms.txt's existing line endings (Git on Windows may have checked it out with CRLF).
    llms_nl = "\r\n" if llms.exists() and b"\r\n" in llms.read_bytes() else "\n"
    outputs = {index: doc, llms: llms_txt(data).replace("\n", llms_nl)}
    # Line-ending-only differences don't count as stale.
    same = lambda p, text: p.exists() and p.read_bytes().decode("utf-8").replace("\r\n", "\n") == text.replace("\r\n", "\n")
    stale = [p.name for p, text in outputs.items() if not same(p, text)]
    if check:
        if stale:
            sys.exit("Out of date: " + ", ".join(stale) + ". Run: python tools/build.py")
        print("Up to date.")
        return
    for p, text in outputs.items():
        p.write_bytes(text.encode("utf-8"))
    print("Wrote " + (", ".join(stale) if stale else "nothing (already up to date)"))


if __name__ == "__main__":
    main()
