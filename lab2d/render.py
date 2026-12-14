"""Recreate the dashboard and MP4 from benchmark traces."""
import csv
import subprocess
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from sim import layout, DEV, TEST

OUT = Path('results')
BG, CARD, INK, DIM = '#0b1526','#14243a','#f0f6ff','#a7bdd6'
MINT, GOLD, SALMON = '#4fe1c0','#ffce72','#ff947e'
fonts = {n:ImageFont.truetype('DejaVuSans.ttf',n) for n in (15,17,19,21,24,32)}
summary = list(csv.DictReader(open(OUT/'summary.csv')))
records = {}


def text(x,y,label,size=17,color=INK,anchor='lt'):
    d.text((x,y),label,fill=color,font=fonts[size],anchor=anchor)


def record(n,s):
    if (n,s) not in records:
        rows = list(csv.DictReader(open(OUT/f'{n}-{s}.csv')))
        records[n,s] = np.array([[float(r[k]) for k in
            ('x','y','gx','gy','clearance_lower','vx','vy')] for r in rows])
    return records[n,s]


def panel(x,y,n,i=None):
    video = i is not None
    runs = [r for r in summary if r['layout']==n]
    if video:
        runs = runs[:1]
    d.rounded_rectangle((x,y,x+598,y+347),14,CARD)
    text(x+18,y+17,n.capitalize(),21)
    scale = 96
    def pt(a,b):
        return (int(x+90+a*scale),int(y+194-b*scale))
    for j,r in enumerate(runs):
        seed = int(r['seed'])
        boxes,goal = layout(n,seed)
        if j==0:
            for a,b,c,e in boxes:
                d.rectangle((*pt(a,e),*pt(c,b)),fill='#576f8b')
            gx,gy = pt(*goal)
            d.ellipse((gx-9,gy-9,gx+9,gy+9),outline=GOLD,width=3)
        arr = record(n,seed)
        k = min(i,len(arr)-1) if video else len(arr)-1
        done = k==len(arr)-1
        u,v,a,b,_,vx,vy = arr[k]
        color = SALMON if done and r['status']!='goal' else MINT
        track = [pt(*p) for p in arr[:k+1,:2]]
        if len(track)>1:
            d.line(track,fill=color,width=3 if video else 2)
        px,py = pt(u,v)
        if video:
            if not done:
                tx,ty = pt(a,b)
                d.line((px,py,tx,ty),fill='#8fb2f4',width=2)
                d.ellipse((tx-4,ty-4,tx+4,ty+4),fill='#8fb2f4')
            d.ellipse((px-15,py-15,px+15,py+15),outline=INK,width=2)
            d.rectangle((px-10,py-8,px+10,py+8),fill=MINT)
            d.line((px,py,px+10,py),fill=BG,width=3)
            text(x+578,y+18,r['status'].upper() if done else 'TRACKING',17,color,'rt')
            for h,(label,value) in enumerate([
                ('Speed',f'{100*np.hypot(vx,vy):.1f} cm/s'),
                ('Min. gap',f'{100*arr[:k+1,4].min():.1f} cm'),
                ('To goal',f'{np.linalg.norm(goal-[u,v]):.2f} m')]):
                text(x+448,y+76+81*h,label,15,DIM)
                text(x+448,y+101+81*h,value,21)
        else:
            d.ellipse((px-3,py-3,px+3,py+3),fill=color)
            text(x+447,y+77+j*46,f"{seed:3}   {r['status']}",15,color)
    if not video:
        text(x+577,y+19,'Min. gap  %.1f cm'%(100*min(float(r['min_m']) for r in runs)),17,DIM,'rt')


if __name__=='__main__':
    for group,title in [(DEV,'Development'),(TEST,'Held out')]:
        if not any(r['layout'] in group for r in summary):
            continue
        im = Image.new('RGB',(1260,1240),BG)
        d = ImageDraw.Draw(im)
        text(24,22,'MentorPi   /   '+title+' layouts',32)
        text(24,73,'Five seeds per layout   •   Obstacles shown for the first seed   •   Green reaches the goal   •   Coral stops short',19,DIM)
        for j,n in enumerate(group):
            panel(22+618*(j%2),115+369*(j//2),n)
        im.save(OUT/(group[0]+'.png'))
    names = ['box','stagger','passage','detour']
    count = max(len(record(n,7)) for n in names)
    proc = subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo',
        '-pix_fmt','rgb24','-s','1280x900','-r','20','-i','-','-c:v','libx264',
        '-threads','2','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',
        str(OUT/'demo.mp4')],stdin=subprocess.PIPE)
    for i in range(0,count+80,2):
        im = Image.new('RGB',(1280,900),BG)
        d = ImageDraw.Draw(im)
        text(32,23,'MentorPi   /   Mapless navigation',32)
        text(1245,32,f'SIMULATION     •     SEED 7     •     4×     •     {min(i,count-1)/10:04.1f} s',19,MINT,'rt')
        text(34,76,'MS200-style 2D scans   +   odometry      /      Adaptive sparse GP   •   KL novelty   •   Mecanum NMPC',19,DIM)
        for j,n in enumerate(names):
            panel(32+618*(j%2),119+365*(j//2),n,i)
        text(32,858,'Path',19,MINT)
        text(110,858,'Local target',19,'#8fb2f4')
        text(268,858,'Final goal',19,GOLD)
        text(1246,858,'Gap measured from the 16 cm planning disk   /   Required minimum 5 cm',17,DIM,'rt')
        proc.stdin.write(im.tobytes())
    proc.stdin.close()
    assert proc.wait()==0
