"""Small image helpers for the documentation media (plain Python + Pillow).

    python3 tools/docs_media.py still <in.png|jpg> <out.jpg> [--width 1280]
    python3 tools/docs_media.py gif <frames_dir> <prefix> <out.gif> [--width 480] [--fps 8]
    python3 tools/docs_media.py shrink <in.gif> [--width 480] [--max-frames 40]     (re-encode in place)
"""
import argparse
import glob
import os

from PIL import Image

ap = argparse.ArgumentParser()
sub = ap.add_subparsers(dest="cmd", required=True)
a = sub.add_parser("still")
a.add_argument("src")
a.add_argument("dst")
a.add_argument("--width", type=int, default=1280)
g = sub.add_parser("gif")
g.add_argument("frames")
g.add_argument("prefix")
g.add_argument("dst")
g.add_argument("--width", type=int, default=480)
g.add_argument("--fps", type=float, default=8.0)
g.add_argument("--max-frames", type=int, default=40)
k = sub.add_parser("shrink")
k.add_argument("src")
k.add_argument("--width", type=int, default=480)
k.add_argument("--max-frames", type=int, default=40)
k.add_argument("--fps", type=float, default=8.0)
k.add_argument("--gamma", type=float, default=1.0, help="< 1 brightens dark scenes (display only)")
args = ap.parse_args()


def fit(im, w):
    if im.width > w:
        im = im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)
    return im


if args.cmd == "still":
    im = fit(Image.open(args.src).convert("RGB"), args.width)
    os.makedirs(os.path.dirname(os.path.abspath(args.dst)), exist_ok=True)
    im.save(args.dst, quality=84, optimize=True, progressive=True)
else:
    if args.cmd == "gif":
        files = sorted(glob.glob(os.path.join(args.frames, f"{args.prefix}_*.jpg")))
        src = [Image.open(f).convert("RGB") for f in files]
    else:
        im, src = Image.open(args.src), []
        for i in range(im.n_frames):
            im.seek(i)
            src.append(im.convert("RGB"))
        args.dst = args.src
    if len(src) > args.max_frames:
        step = len(src) / args.max_frames
        src = [src[int(i * step)] for i in range(args.max_frames)]
    frames = [fit(f, args.width) for f in src]
    if getattr(args, "gamma", 1.0) != 1.0:
        lut = [round(255 * (i / 255) ** args.gamma) for i in range(256)] * 3
        frames = [f.point(lut) for f in frames]
    # one shared palette, no dithering: foliage dithering is what makes GIFs of these worlds huge
    pal = frames[len(frames) // 2].quantize(colors=128, method=Image.MEDIANCUT)
    q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
    os.makedirs(os.path.dirname(os.path.abspath(args.dst)), exist_ok=True)
    q[0].save(args.dst, save_all=True, append_images=q[1:], duration=int(1000 / args.fps), loop=0, optimize=True)
    print(f"[media] {args.dst}: {len(q)} frames, {os.path.getsize(args.dst) / 1e6:.1f} MB")
