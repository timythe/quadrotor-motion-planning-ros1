"""Render planner data as a top-down animation. Requires Pillow 9.2 or newer."""
import json
import math
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from check_trace import validate

W, H, S = 1080, 592, 2
BG, PANEL, FREE, GRID = "#0b1424", "#111f34", "#1b3748", "#254357"
TEXT, MUTED, LINE = "#f2f6fc", "#adc2d7", "#2b4059"
CYAN, AMBER, GREEN, RED = "#50d9fc", "#ffca70", "#75ebae", "#fc856e"
FONTS = {}


def font(size, bold=False):
    """Use the standard DejaVu fonts available in most Linux distributions."""
    key = (size, bold)
    if key not in FONTS:
        name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
        FONTS[key] = ImageFont.truetype(name, size*S)
    return FONTS[key]


def xy(p):
    return (round((52+38*(p[0]+14))*S), round((275-38*p[1])*S))


def render(record, output):
    """Animate only the map cells and commanded states in the JSON export."""
    validate(record)
    frames = record["frames"]
    max_t = frames[-1]["t"]
    maplayer = Image.new("RGB", (W*S,H*S), PANEL)
    layer = ImageDraw.Draw(maplayer)

    def tile(k, color):
        i, j = divmod(k, 150)
        a = xy((i*.2-15, j*.2-14.8))
        b = xy((i*.2-14.8, j*.2-15))
        layer.rectangle((*a, b[0]-1, b[1]-1), fill=color)

    for k in record["walls"]:
        tile(k, "#52647c")
    trail, speeds, images = [], [], []
    for n, f in enumerate(frames):
        for k in f["free"]:
            tile(k, FREE)
        for k in f["hits"]:
            tile(k, RED)
        pt = xy(f["p"])
        trail.append(pt)
        speeds.append((round((208+826*f["t"]/max_t)*S), round((559-26*f["v"])*S)))
        if n%2 and n != len(frames)-1:
            continue
        im = maplayer.copy()
        d = ImageDraw.Draw(im)

        def text(x, y, label, size, color=TEXT, bold=False, anchor="lm"):
            d.text((x*S,y*S), label, fill=color, font=font(size,bold), anchor=anchor)

        def line(points, color, w=1):
            if len(points)>1:
                d.line(points, fill=color, width=int(w*S), joint="curve")

        def circle(p, r, color, edge=None, w=1):
            x,y = p
            d.ellipse((x-r*S,y-r*S,x+r*S,y+r*S), fill=color, outline=edge, width=w*S)

        for x in range(-14,14,2):
            line([xy((x,-6)),xy((x,6))],GRID,.5)
        for y in range(-4,5,2):
            line([xy((-16,y)),xy((16,y))],GRID,.5)
        for lo, hi in f["boxes"]:
            a,b = xy(lo),xy(hi)
            d.rectangle((a[0],b[1],b[0],a[1]),fill="#1b4d4e",outline=GREEN,width=2*S)
        guide = [xy(p) for p in f["guide"]]
        for i in range(1,len(guide),2):
            line(guide[i-1:i+1],AMBER,2)
        line(trail, CYAN, 3.5)
        line([xy(p) for p in f["plan"]], TEXT, 3)
        for pos, title, col in [((-14,0),"START",CYAN),(record["goal"],"GOAL",AMBER)]:
            a=xy(pos)
            circle(a,8,BG,col,2)
            circle(a,3,col)
            text(a[0]/S,a[1]/S-25,title,12,col,True,"mm")
        # A quadrotor glyph marks the position. Its orientation is schematic.
        for sx,sy in [(-1,1),(1,1),(-1,-1),(1,-1)]:
            end=(pt[0]+sx*10*S,pt[1]+sy*10*S)
            line([pt,end],TEXT,3)
            circle(end,5,BG,TEXT,2)
        circle(pt,7,CYAN,BG,2)
        d.rectangle((0,0,W*S,104*S),fill=BG)
        d.rectangle((0,446*S,W*S,H*S),fill=BG)
        title="Kinodynamic A*" if record["mode"]=="kino" else "Geometric A*"
        text(28,32,title+"   /   Minimum snap",25,TEXT,True)
        status=f["state"]
        color=RED if status in ("BACKUP","HOLD","FAULT","BRAKING") else GREEN
        text(1050,32,status,20,color,True,"rm")
        s=record["scene"]
        scene="Seed "+s if s.isdigit() else s.capitalize()
        text(30,76,scene+"    /    Ideal tracking    /    XY map at 1.5 m",16,MUTED)
        text(1050,76,"%.1f s     /     %d plans     /     %d stops"%(f["t"],f["calls"],f["stops"]),16,TEXT,False,"rm")
        for x,col,label in [(30,CYAN,"Flown"),(165,TEXT,"Plan"),(280,GREEN,"Corridor"),(435,AMBER,"Guide"),
                            (574,RED,"Observed wall"),(796,"#6b7f99","Hidden wall")]:
            d.rectangle((x*S,467*S,(x+20)*S,473*S),fill=col)
            text(x+30,470,label,15,MUTED)
        text(30,520,"SPEED",13,MUTED,True)
        text(30,552,"%.2f m/s"%f["v"],23,TEXT,True)
        line([(208*S,559*S),(1034*S,559*S)],LINE)
        line([(208*S,507*S),(1034*S,507*S)],LINE)
        text(196,507,"2",12,MUTED,False,"rm")
        text(196,559,"0",12,MUTED,False,"rm")
        line(speeds,CYAN,2.5)
        circle(speeds[-1],4,CYAN)
        text(208,577,"0 s",12,MUTED)
        text(1034,577,"%.1f s"%max_t,12,MUTED,False,"rm")
        im=im.resize((W,H),Image.Resampling.LANCZOS)
        if n==len(frames)//2 or n==len(frames)//2+1:
            im.save(output.with_suffix(".png"))
        if not images:
            palette=im.quantize(128)
            colors=palette.getpalette()[:128*3]
            for c in [RED,AMBER,GREEN,CYAN,"#1b4d4e",BG,FREE,PANEL,TEXT]:
                colors.extend(bytes.fromhex(c[1:]))
            palette.putpalette(colors+[0]*(768-len(colors)))
        images.append(im.quantize(palette=palette,dither=Image.Dither.NONE))
    images[0].save(output,save_all=True,append_images=images[1:],loop=0,
                   duration=[80]*(len(images)-1)+[1200],optimize=True,disposal=1)


if __name__ == "__main__":
    with open(sys.argv[1]) as stream:
        render(json.load(stream), Path(sys.argv[2]))
