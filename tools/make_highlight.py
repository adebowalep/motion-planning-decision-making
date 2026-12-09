#!/usr/bin/env python3
"""Cut labelled highlights from one real simulator recording.

    make_highlight.py INPUT.webm OUTPUT_DIR "start-end|caption" ["start-end|caption" ...]

start and end are seconds into INPUT. Segments are played in the order given
and are cut from this single recording, never mixed with other runs. Each
segment is cropped to the simulator view, gets a caption bar and a small "t=" stamp showing its time in the
original recording, so the cuts can be checked against the full video.

Writes OUTPUT_DIR/highlight.mp4 (H.264 where the platform encoder exists),
highlight_preview.gif (first 5 s of every segment, 400 px wide) and thumbnail.png. Needs OpenCV
and Pillow. No AI-generated or synthetic frames are used: every frame is a
decoded frame of INPUT, resized, with text drawn on top.
"""
import sys
from pathlib import Path

import cv2
from PIL import Image, ImageDraw, ImageFont

W, H = 800, 450
# Region of the recorded frame that holds the simulator view (x0, y0, x1, y1).
# The recording was taken from the whole VM desktop, so the dock and window
# title bar are cropped away. This only removes pixels; nothing is added.
CROP = (200, 93, 1232, 673)


def font(size):
    for p in ("/System/Library/Fonts/Helvetica.ttc", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(p, size)
        except OSError:
            continue
    return ImageFont.load_default()


def caption(frame_bgr, text, stamp):
    img = Image.fromarray(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)).convert("RGBA")
    over = Image.new("RGBA", img.size, (0, 0, 0, 0))
    d = ImageDraw.Draw(over)
    d.rectangle((0, H - 46, W, H), fill=(0, 0, 0, 170))
    d.text((14, H - 38), text, font=font(22), fill=(255, 255, 255, 255))
    d.rectangle((W - 150, 8, W - 8, 36), fill=(0, 0, 0, 150))
    d.text((W - 142, 11), stamp, font=font(18), fill=(255, 255, 255, 255))
    out = Image.alpha_composite(img, over).convert("RGB")
    return out


def main():
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    src, outdir = sys.argv[1], Path(sys.argv[2])
    segs = []
    for s in sys.argv[3:]:
        span, text = s.split("|", 1)
        a, b = span.split("-")
        segs.append((float(a), float(b), text))
    outdir.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(src)
    fps = cap.get(cv2.CAP_PROP_FPS) or 15.0
    vw = cv2.VideoWriter(str(outdir / "highlight.mp4"), cv2.VideoWriter_fourcc(*"avc1"), fps, (W, H))
    if not vw.isOpened():
        vw = cv2.VideoWriter(str(outdir / "highlight.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), fps, (W, H))
    gif, thumb_pool = [], []
    for a, b, text in segs:
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(a * fps))
        n = int((b - a) * fps)
        for i in range(n):
            ok, f = cap.read()
            if not ok:
                break
            x0, y0, x1, y1 = CROP
            f = cv2.resize(f[y0:y1, x0:x1], (W, H), interpolation=cv2.INTER_AREA)
            img = caption(f, text, "t=%5.1fs" % (a + i / fps))
            vw.write(cv2.cvtColor(__import__("numpy").array(img), cv2.COLOR_RGB2BGR))
            if i < 5 * fps and i % 3 == 0:      # GIF: first 5 s of each segment, 5 fps
                gif.append(img.resize((400, 225), Image.LANCZOS))
            if i == n // 2:
                thumb_pool.append(img)
    vw.release()
    gif[0].save(outdir / "highlight_preview.gif", save_all=True, append_images=gif[1:],
                duration=200, loop=0, optimize=True)
    print("segments:", len(segs), "gif frames:", len(gif))
    thumb_pool[min(2, len(thumb_pool) - 1)].save(outdir / "thumbnail.png")


if __name__ == "__main__":
    main()
