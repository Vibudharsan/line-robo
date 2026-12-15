"""Render the orthographic drawing from the same triangle coordinates as the CAD files."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter, ImageFont

from export_parts import DEFAULT_CACHE, OUT, read_stl


def normalize(v):
    return v/np.linalg.norm(v)


def meshes(cache):
    data=[]
    for item in json.loads((cache/"manifest.json").read_text()):
        f=np.asarray(read_stl(Path(item["stl"])),dtype=float)
        data.append((item,f[:,3:12].reshape(-1,3,3)))
    return data


def render(data,width,height,camera=(-1.0,1.2,1.14),fill=.9):
    camera=normalize(np.array(camera))
    right=normalize(np.cross([0,0,1.0],camera))
    up=np.cross(camera,right)
    basis=np.array([right,-up,camera]).T
    pp=np.concatenate([a.reshape(-1,3)@basis for _,a in data])
    low,high=pp.min(axis=0),pp.max(axis=0)
    s=min(width/(high[0]-low[0]),height/(high[1]-low[1]))*fill
    offset=np.array([width/2,height/2])-s*(high[:2]+low[:2])/2
    paper=(247,248,249)
    shade=Image.new("L",(width,height),0)
    sd=ImageDraw.Draw(shade)
    for _,tri in data:
        floor=tri.copy()
        floor[:,:,0]+=floor[:,:,2]*.24
        floor[:,:,1]-=floor[:,:,2]*.17
        floor[:,:,2]=0
        shadow=(floor@basis)[:,:,:2]*s+offset
        for t in shadow:
            sd.polygon(t.flatten().tolist(),fill=100)
    shade=shade.filter(ImageFilter.GaussianBlur(width*.009))
    background=Image.new("RGB",(width,height),paper)
    background.paste((153,163,178),(0,0,width,height),shade)
    rgb=np.asarray(background).copy()
    depth=np.full((height,width),-1e9,dtype=np.float32)
    light=normalize(np.array([-.45,-.25,1.0]))
    for item,tri in data:
        screen=tri@basis
        screen[:,:,:2]=screen[:,:,:2]*s+offset
        norm=np.cross(tri[:,1]-tri[:,0],tri[:,2]-tri[:,0])
        lengths=np.linalg.norm(norm,axis=1)
        norm/=np.maximum(lengths[:,None],1e-16)
        diffuse=np.maximum(norm@light,0)
        incidence=np.maximum(norm@camera,0)
        strength=.66+.34*diffuse+.045*incidence
        base=np.array(item["color"])
        col=np.clip(base[None,:]*strength[:,None]+.035*255*diffuse[:,None],0,255).astype(np.uint8)
        for index in np.where((lengths>1e-7)&(norm@camera>0.00001))[0]:
            a,b,c=screen[index]
            left=max(0,int(np.floor(min(a[0],b[0],c[0]))))
            top=max(0,int(np.floor(min(a[1],b[1],c[1]))))
            endx=min(width,int(np.ceil(max(a[0],b[0],c[0])))+1)
            endy=min(height,int(np.ceil(max(a[1],b[1],c[1])))+1)
            if left>=endx or top>=endy: continue
            dx=np.arange(left,endx)[None,:]+.5-a[0]
            dy=np.arange(top,endy)[:,None]+.5-a[1]
            bx,by=b[:2]-a[:2]; cx,cy=c[:2]-a[:2]
            det=bx*cy-by*cx
            if abs(det)<1e-9: continue
            u=(dx*cy-dy*cx)/det
            v=(dy*bx-dx*by)/det
            distance=a[2]+u*(b[2]-a[2])+v*(c[2]-a[2])
            portion=depth[top:endy,left:endx]
            mask=(u>=-1e-6)&(v>=-1e-6)&(u+v<=1.000001)&(distance>=portion)
            portion[mask]=distance[mask]
            rgb[top:endy,left:endx][mask]=col[index]
    return Image.fromarray(rgb)


def font(size,bold=False):
    for path in [Path("C:/Windows/Fonts")/("segoeuib.ttf" if bold else "segoeui.ttf"),
                 Path("/usr/share/fonts/truetype/dejavu")/("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")]:
        if path.exists(): return ImageFont.truetype(str(path),size)
    return ImageFont.load_default(size=size)


def card(data):
    W,H=1720,1000; bg=(247,248,249); ink=(27,41,59); muted=(72,90,111)
    img=Image.new("RGB",(W,H),bg); d=ImageDraw.Draw(img)
    def text(x,y,v,sz,bold=False,color=ink):
        d.text((x,y),v,font=font(sz,bold),fill=color)
    text(66,39,"TECHFEST  /  MESHMERIZE",21,True,muted)
    text(63,71,"Pitlane chassis",67,True)
    text(68,163,"Two-wheel maze solver with a removable sensor arm and a Nano breadboard carrier",23,False,muted)
    d.line((68,219,W-68,219),fill=(200,209,217),width=2)
    for i,(name,caption,visible) in enumerate([
        ("Chassis","Deck, drivetrain and optical array",[(m,t) for m,t in data if m["bare"]]),
        ("Fitted assembly","Breadboard, Nano and both power carriers",data)]):
        x=60+i*850
        hero=render(visible,1480,936,fill=.88).resize((795,502),Image.Resampling.LANCZOS)
        img.paste(hero,(x,291))
        text(x+10,243,name,32,True)
        text(x+11,288,caption,19,False,muted)
    d.line((68,810,W-68,810),fill=(200,209,217),width=2)
    for x,v,unit in [(68,"112 mm","Wheel-centre track"),(465,"66 mm","Axle to centre optics"),
                     (858,"75 × 40 × 20 mm","Battery bay clearance"),(1310,"43.5 × 18.5 mm","Drive tyres")]:
        text(x,842,v,36,True);text(x,907,unit,21,False,muted)
    img.save(OUT/"Pitlane_preview.png",optimize=True)


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--cache",type=Path,default=DEFAULT_CACHE)
    card(meshes(p.parse_args().cache))
