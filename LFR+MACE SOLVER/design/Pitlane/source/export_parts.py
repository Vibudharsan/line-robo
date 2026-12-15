"""Write the OpenSCAD assembly, component meshes and slicer-oriented STLs."""
import argparse
import hashlib
import json
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import shutil
import struct
import subprocess

from chassis import build
from geometry import vec

OUT=Path(__file__).resolve().parents[1]
PRINT=OUT/"print"
DEFAULT_CACHE=OUT/".cache"


def read_stl(path):
    data=path.read_bytes()
    count=struct.unpack_from("<I",data,80)[0]
    if count==0 or len(data)!=84+50*count:
        raise ValueError(f"Empty or malformed binary STL: {path.name}")
    return [struct.unpack_from("<12fH",data,84+50*i) for i in range(count)]


def bed_stl(source,destination,mode="flat"):
    triangles=read_stl(source)
    # Map part coordinates onto the print bed: invert skid flange-down, or stand
    # the rear wing on its flat Y=-64.5 trailing plane (+90 deg about X).
    def orient(x,y,z):
        if mode=="invert": return (x,-y,-z)
        if mode=="rear_wing": return (x,-z,y)
        return (x,y,z)
    xs=[]; ys=[]; zs=[]
    for f in triangles:
        for i in (3,6,9):
            ox,oy,oz=orient(f[i],f[i+1],f[i+2])
            xs.append(ox); ys.append(oy); zs.append(oz)
    cx=(min(xs)+max(xs))/2; cy=(min(ys)+max(ys))/2; low=min(zs)
    result=bytearray(80)+bytearray(struct.pack("<I",len(triangles)))
    for f in triangles:
        coords=list(orient(f[0],f[1],f[2]))
        for i in (3,6,9):
            ox,oy,oz=orient(f[i],f[i+1],f[i+2])
            coords.extend((ox-cx,oy-cy,oz-low))
        result.extend(struct.pack("<12fH",*coords,0))
    destination.write_bytes(result)


def export(openscad,cache,workers):
    items,print_shapes=build()
    cache.mkdir(parents=True,exist_ok=True)
    PRINT.mkdir(exist_ok=True)
    shapes={i.name:i.shape for i in items}
    print_sources={}
    for name,shape in print_shapes.items():
        name_in_scene=next((k for k,v in shapes.items() if v==shape),name)
        shapes[name_in_scene]=shape
        print_sources[name]=name_in_scene
    # A local part-only source keeps render time independent of other objects.
    def render(pair):
        name,body=pair
        text="$fn=48;\n"+body+"\n"
        digest=hashlib.sha256(text.encode()).hexdigest()[:12]
        path=cache/f"{name}_{digest}.stl"
        if not path.exists():
            scad=path.with_suffix(".scad"); scad.write_text(text,encoding="utf8")
            run=subprocess.run([openscad,"--export-format","binstl","-o",str(path),str(scad)],
                               capture_output=True, text=True)
            if run.returncode or not path.exists() or "not closed" in run.stderr:
                raise RuntimeError(f"{name}: {run.stderr}")
        read_stl(path)
        return name,str(path)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        paths=dict(pool.map(render,shapes.items()))
    manifest=[{"name":i.name,"layer":i.layer,"color":i.color,"bare":i.bare,"stl":paths[i.name]} for i in items]
    (cache/"manifest.json").write_text(json.dumps(manifest,indent=2),encoding="utf8")
    for name,source in print_sources.items():
        mode="invert" if name=="Rear_skid" else "rear_wing" if name=="Rear_wing" else "flat"
        bed_stl(Path(paths[source]),PRINT/(name+".stl"),mode)
    src=["// Meshmerize Pitlane assembly in millimetres. +Y points forward.",
         "// Select a component in the Customizer or choose chassis / full.",
         "// Measured dimensions can be edited in source/chassis.py and regenerated.",
         'part = "full"; // [full,chassis,'+",".join(shapes)+"]","$fn = 48;",""]
    for name,body in shapes.items():
        src.extend([f"module p_{name}() {{",body,"}",""])
    for i in items:
        test='part == "full" || '+('part == "chassis" || ' if i.bare else '')+f'part == "{i.name}"'
        src.append(f"if ({test}) color({vec([v/255 for v in i.color])}) p_{i.name}();")
    src.append('if (part == "Bracket_coupon") p_Bracket_coupon();')
    (OUT/"Pitlane.scad").write_text("\n".join(src)+"\n",encoding="utf8")
    print(f"{len(items)} model components; {len(print_sources)} printable files; {cache/'manifest.json'}")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    local = Path(os.getenv("LOCALAPPDATA", str(Path.home()/"AppData"/"Local")))/"Temp"/"Meshmerize_OpenSCAD"/"openscad-2021.01"/"openscad.exe"
    p.add_argument("--openscad",default=shutil.which("openscad") or (str(local) if local.is_file() else "openscad"))
    p.add_argument("--cache",type=Path,default=DEFAULT_CACHE)
    p.add_argument("--workers",type=int,default=4)
    a=p.parse_args()
    export(a.openscad,a.cache,a.workers)
