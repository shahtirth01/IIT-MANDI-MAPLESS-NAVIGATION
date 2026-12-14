"""Render actual CSV traces, with the planning disk to scale."""
from PIL import Image,ImageDraw,ImageFont
import subprocess
from long_run import OUT,scene,np

bg,ink,teal,gold,muted = '#0b1729','#f3f7ff','#57e4c2','#ffc762','#aabed4'
font = {i:ImageFont.truetype('DejaVuSans.ttf',i) for i in [17,20,24,33]}
runs = []
for name,length,seed,title in [('pair',7,37,'Two boxes'),('weave',10,419,'Alternating barriers')]:
    walls,goal = scene(name,length,seed)
    trace = np.loadtxt(OUT/f'{name}-{length}-{seed}-rear.csv',delimiter=',',skiprows=1,usecols=(1,2,7))
    runs.append((title,length,seed,walls,trace))


def frame(k):
    im = Image.new('RGB',(1280,920),bg)
    d = ImageDraw.Draw(im)
    def label(x,y,s,n=20,c=ink):
        d.text((x,y),s,fill=c,font=font[n],anchor='lt')
    label(44,28,'MentorPi   /   Mapless obstacle avoidance',33)
    label(45,80,'SIMULATION     •     2D LiDAR     /     Adaptive sparse GP + Mecanum NMPC     /     16° rear dropout',20,muted)
    for j,(title,length,seed,walls,trace) in enumerate(runs):
        i = min(k,len(trace)-1)
        y = 124+374*j
        d.rounded_rectangle((35,y,1245,y+360),16,'#152840')
        label(56,y+15,f'{length} m     {title}',24)
        label(545,y+17,f'Seed {seed}     /     {i/10:.1f} s     /     Min. disk gap {100*min(trace[:i+1,2]):.1f} cm',20,muted)
        label(1100,y+17,'GOAL' if i==len(trace)-1 else 'MOVING',20,teal)
        scale = min(1150/(length+2),294/(walls[1,3]*2))
        def pt(a,b):
            return round(640+(a-length/2)*scale),round(y+202-b*scale)
        for a,b,c,e in walls:
            d.rectangle((*pt(a,e),*pt(c,b)),fill='#647c98')
        d.line([pt(0,0),pt(length,0)],fill='#3f506a',width=1)
        d.line([pt(a,b) for a,b,_ in trace[:i+1]],fill=teal,width=4)
        for x0,y0,r,col in [(0,0,6,ink),(length,0,10,gold),(*trace[i,:2],round(.16*scale),teal)]:
            a,b = pt(x0,y0)
            d.ellipse((a-r,b-r,a+r,b+r),outline=col,width=3)
        a,b = pt(*trace[i,:2])
        d.rectangle((a-.106*scale,b-.0855*scale,a+.106*scale,b+.0855*scale),fill=ink)
    label(44,883,'Path and planning disk',17,teal)
    label(301,883,'Target',17,gold)
    label(497,883,'Required disk gap 5 cm    /    Each panel scaled independently',17,muted)
    return im


if __name__=='__main__':
    last = max(len(r[-1]) for r in runs)
    frame(last).save(OUT/'paths.png')
    p = subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24',
        '-s','1280x920','-r','20','-i','-','-c:v','libx264','-threads','2','-crf','20',
        '-pix_fmt','yuv420p','-movflags','+faststart',str(OUT/'routes.mp4')],stdin=subprocess.PIPE)
    for k in range(0,last+120,5):
        p.stdin.write(frame(k).tobytes())
    p.stdin.close()
    assert p.wait()==0
