"""Export named ACIS solids for print parts and layered polyfaces for hardware."""
import argparse
from collections import Counter
import json
from pathlib import Path

import ezdxf
from ezdxf.acis import api
from ezdxf.colors import rgb2int
from ezdxf.math import Vec3
from ezdxf.render import MeshVertexMerger

from export_parts import DEFAULT_CACHE, OUT, read_stl


def cad_mesh(path):
    mesh=MeshVertexMerger(precision=5)
    for tri in read_stl(path):
        mesh.add_face([Vec3(tri[i:i+3]) for i in (3,6,9)])
    return mesh


def export(cache):
    data=json.loads((cache/"manifest.json").read_text())
    docs=[ezdxf.new("R2010") for _ in range(2)]
    layers={item["layer"]:item["color"] for item in reversed(data)}
    for doc in docs:
        doc.units=4
        doc.header["$DIMSTYLE"]="Standard"
        doc.header["$MEASUREMENT"]=1
        doc.header["$LUPREC"]=2
        doc.header["$INSBASE"]=(0,0,0)
        doc.header["$PDMODE"]=0
        doc.appids.new("PITLANE")
        for name,col in sorted(layers.items()):
            layer=doc.layers.new(name,dxfattribs={"color":7})
            layer.rgb=tuple(col)
        doc.set_modelspace_vport(height=171,center=(0,0),
            dxfattribs={"direction":(-1.,1.2,1.14),"target":(0,8,20),
                        "aspect_ratio":1.6,"render_mode":4})
    for item in data:
        mesh=cad_mesh(Path(item["stl"]))
        solid=item["layer"] in ("01_PRINT","02_SPACERS")
        body=api.body_from_mesh(mesh,precision=5) if solid else None
        for doc in (docs if item["bare"] else [docs[1]]):
            msp=doc.modelspace()
            attribs={"layer":item["layer"],"true_color":rgb2int(tuple(item["color"]))}
            if solid:
                entity=msp.add_3dsolid(dxfattribs=attribs)
                api.export_dxf(entity,[body])
            else:
                mesh.render_polyface(msp,dxfattribs=attribs)
                entity=msp[-1]
            entity.set_xdata("PITLANE",[(1000,item["name"])])
    for doc,name in zip(docs,["Pitlane_chassis","Pitlane_assembly"]):
        issues=doc.audit()
        if issues.errors: raise ValueError(issues.errors)
        where=cache/(name+".dxf")
        doc.saveas(where)
        print(name,Counter(e.dxftype() for e in doc.modelspace()),where.stat().st_size,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--cache",type=Path,default=DEFAULT_CACHE)
    export(p.parse_args().cache)
