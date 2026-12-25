"""Render every board with one look: python3 docs/render.py [name ...]     Needs KiCad 10 and Pillow.
Works on temporary copies with a green mask and gold finish set, so the design files are not touched."""
import glob, os, subprocess, sys, tempfile
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
IMG = os.path.join(ROOT, "docs", "img")
# name: board file, size in mm, camera angle, zoom of the 3D view
BOARDS = {
    "mini": ("PID_Board_Mini/PID_Board_Mini.kicad_pcb", (50, 50), "-50,0,30", "0.7"),
    "tht_rev_b": ("revisions/04_tht_rev_b/PID_Board.kicad_pcb", (90, 210), "-50,0,115", "1.05"),
    "tht_rev_a": ("revisions/03_tht_rev_a/PID_Board_revA.kicad_pcb", (250, 100), "-50,0,25", "1.05"),
    "smt_digipot": ("revisions/02_smt_digipot/PID_Board_SMT.kicad_pcb", (100, 100), "-50,0,30", "0.7"),
    "tht_v1": ("revisions/01_tht_v1/PID_Board_v1.kicad_pcb", (250, 100), "-50,0,25", "1.05"),
}
MASK = '(type "%s Solder Mask") (color "#0A4A2EE6") (thickness 0.01)'
STACK = ('(setup (stackup (layer "F.SilkS" (type "Top Silk Screen") (color "White")) (layer "F.Mask" ' + MASK % "Top" + ')'
         ' (layer "F.Cu" (type "copper") (thickness 0.035)) (layer "dielectric 1" (type "core") (thickness 1.51) (material "FR4") (color "#C9B98AFF"))'
         ' (layer "B.Cu" (type "copper") (thickness 0.035)) (layer "B.Mask" ' + MASK % "Bottom" + ') (layer "B.SilkS" (type "Bottom Silk Screen") (color "White"))'
         ' (copper_finish "ENIG") (dielectric_constraints no))')

def render(name):
    path, _, angle, zoom = BOARDS[name]
    with tempfile.TemporaryDirectory() as t:
        board = os.path.join(t, "b.kicad_pcb")
        s = open(os.path.join(ROOT, path)).read()
        assert "(stackup" not in s
        open(board, "w").write(s.replace("(setup", STACK, 1))
        for view, args in {"3d": ["--perspective", "--rotate", angle, "--zoom", zoom], "top": ["--side", "top", "--zoom", "0.9"], "bottom": ["--side", "bottom", "--zoom", "0.9"]}.items():
            out = os.path.join(IMG, f"{name}_{view}.png")
            subprocess.run(["kicad-cli", "pcb", "render", *args, "-w", "1600", "--height", "1200", "--quality", "high", "--background", "transparent", "--use-board-stackup-colors",
                            "--light-top", "0.35", "--light-side", "0.35", "--light-camera", "0.25", "-o", out, board], check=True, stdout=subprocess.DEVNULL)
            im = Image.open(out)
            im.putalpha(im.getchannel("A").point(lambda a: max(0, a - 215) * 255 // 40 if a < 255 else 255))  # drops the floor shadow, which is never opaque
            edge = im.getbbox()
            print(name, view, im.size, edge, flush=True)
            if edge[0] == 0 or edge[1] == 0 or edge[2] == im.width or edge[3] == im.height: sys.exit(f"{name} {view} is cut off: lower the zoom")
            im.crop(edge).quantize(255, method=Image.Quantize.FASTOCTREE).save(out, optimize=True)

def to_scale():
    """All boards side by side, same scale."""
    k, gap, x = 2.6, 40, 20
    order = [("tht_v1", "THT v1"), ("smt_digipot", "SMT digipot"), ("tht_rev_a", "THT rev A"), ("tht_rev_b", "THT rev B"), ("mini", "Mini")]
    font = ImageFont.truetype(glob.glob("/usr/share/fonts/**/DejaVuSans.ttf", recursive=True)[0], 24)
    W = int(sum(BOARDS[n][1][0] * k + gap for n, _ in order)); H = int(210 * k) + 76
    im = Image.new("RGBA", (W, H)); d = ImageDraw.Draw(im)
    for n, label in order:
        w, h = BOARDS[n][1]; b = Image.open(os.path.join(IMG, n + "_top.png")).convert("RGBA").resize((round(w * k), round(h * k)), Image.LANCZOS)
        im.paste(b, (int(x), int(210 * k - b.height)), b)
        for i, line in enumerate((label, f"{w} x {h} mm")):
            d.text((x + w * k / 2, 210 * k + 22 + 30 * i), line, font=font, fill=(125, 133, 144, 255), anchor="mm")
        x += w * k + gap
    im.save(os.path.join(IMG, "to_scale.png"), optimize=True)

if __name__ == "__main__":
    names = sys.argv[1:] or [*BOARDS, "to_scale"]
    for n in names: to_scale() if n == "to_scale" else render(n)
