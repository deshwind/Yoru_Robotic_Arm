#!/usr/bin/env python3
"""
Build the static website (the browser demo + the lessons) into _site/,
for GitHub Pages. Pure file copying: no ROS needed.

    python3 scripts/build_site.py && python3 -m http.server -d _site 8091
"""
import glob
import os
import shutil

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WEB = os.path.join(ROOT, "src", "arm_control", "web")
OUT = os.path.join(ROOT, "_site")


def copy(src, dst):
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    shutil.copy2(src, dst)


def main():
    shutil.rmtree(OUT, ignore_errors=True)
    copy(os.path.join(WEB, "demo.html"), os.path.join(OUT, "index.html"))
    for name in ("common.js", "kin.js", "demo.js", "learn.html", "learn.js", "hand.js"):
        if os.path.exists(os.path.join(WEB, name)):
            copy(os.path.join(WEB, name), os.path.join(OUT, name))
    for f in glob.glob(os.path.join(ROOT, "site", "data", "*.json")):
        copy(f, os.path.join(OUT, "data", os.path.basename(f)))
    for f in glob.glob(os.path.join(ROOT, "src", "arm_description", "meshes", "web", "*.json")):
        copy(f, os.path.join(OUT, "meshes", os.path.basename(f)))
    for f in glob.glob(os.path.join(ROOT, "docs", "learn", "*.md")):
        copy(f, os.path.join(OUT, "lessons", os.path.basename(f)))
    for f in glob.glob(os.path.join(ROOT, "docs", "images", "*")):
        copy(f, os.path.join(OUT, "images", os.path.basename(f)))
    open(os.path.join(OUT, ".nojekyll"), "w").close()  # serve files as they are
    n = sum(len(fs) for _, _, fs in os.walk(OUT))
    print(f"built _site/ ({n} files)")


if __name__ == "__main__":
    main()
