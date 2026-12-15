"""OpenSCAD construction primitives. All geometry is dimensioned in millimetres."""
from math import acos, atan2, ceil, cos, degrees, hypot, pi, sin, sqrt, tan


def n(value):
    return f"{value:.6f}".rstrip("0").rstrip(".") if abs(value)>1e-9 else "0"


def vec(values):
    return "[" + ",".join(n(v) for v in values) + "]"


def scope(instruction, *shapes):
    return instruction + " {\n" + "\n".join(shapes) + "\n}"


def outline(points, radii=0):
    """Round each convex or re-entrant corner tangentially before extrusion."""
    points = list(points)
    radii = [radii] * len(points) if isinstance(radii,(int,float)) else list(radii)
    boundary=[]
    for i,(p,r) in enumerate(zip(points,radii)):
        if not r:
            boundary.append(p)
            continue
        a,b=points[i-1],points[(i+1)%len(points)]
        ua,ub=(a[0]-p[0],a[1]-p[1]),(b[0]-p[0],b[1]-p[1])
        la,lb=hypot(*ua),hypot(*ub)
        u,v=(ua[0]/la,ua[1]/la),(ub[0]/lb,ub[1]/lb)
        half=acos(max(-1,min(1,u[0]*v[0]+u[1]*v[1])))/2
        reach=r/tan(half)
        diagonal=(u[0]+v[0],u[1]+v[1])
        length=hypot(*diagonal)
        if length<1e-6:
            boundary.append(p)
            continue
        ux,uy=diagonal[0]/length,diagonal[1]/length
        center=(p[0]+r*ux/sin(half),p[1]+r*uy/sin(half))
        start=(p[0]+reach*u[0],p[1]+reach*u[1])
        end=(p[0]+reach*v[0],p[1]+reach*v[1])
        angle=atan2(start[1]-center[1], start[0]-center[0])
        finish=atan2(end[1]-center[1], end[0]-center[0])
        sweep=(finish-angle+pi)%(2*pi)-pi
        count=max(2,ceil(abs(sweep)/(pi/20)))
        for j in range(count+1):
            t=angle+sweep*j/count
            boundary.append((center[0]+r*cos(t),center[1]+r*sin(t)))
    return "polygon(["+",".join(vec(p) for p in boundary)+"]);"


def rect(x,y,w,d,radius=0):
    return outline([(x-w/2,y-d/2),(x+w/2,y-d/2),(x+w/2,y+d/2),(x-w/2,y+d/2)],radius)


def circle(x,y,radius):
    return f"translate({vec([x,y])}) circle(r={n(radius)});"


def slot(x,y,travel,width,direction="y"):
    """Travel is the distance between end-circle centres."""
    dx,dy=(travel/2,0) if direction=="x" else (0,travel/2)
    return scope("hull()",circle(x-dx,y-dy,width/2),circle(x+dx,y+dy,width/2))


def move(shape,x=0,y=0,z=0):
    return scope("translate("+vec([x,y,z])+")",shape)


def rotate(shape,axis,degrees):
    return scope(f"rotate(a={n(degrees)},v={vec(axis)})",shape)


def plate(border,holes,z,thickness):
    footprint=scope("difference()",border,*holes) if holes else border
    return move(scope(f"linear_extrude(height={n(thickness)},convexity=14)",footprint),z=z)


def box(x,y,z,w,d,h):
    return move("cube("+vec([w,d,h])+");",x-w/2,y-d/2,z)


def cylinder(x,y,z,r,h):
    return move(f"cylinder(r={n(r)},h={n(h)});",x,y,z)


def sphere(x,y,z,r):
    return move(f"sphere(r={n(r)});",x,y,z)


def cone(x,y,z,r0,r1,h):
    return move(f"cylinder(r1={n(r0)},r2={n(r1)},h={n(h)});",x,y,z)


def group(*shapes):
    return scope("union()",*shapes)


unite=group


def cut(base,tool):
    return scope("difference()",base,tool)


def common(base,tool):
    return scope("intersection()",base,tool)


def tube(x,y,z,outer,inner,height):
    return plate(circle(x,y,outer),[circle(x,y,inner)],z,height)


def rod(a,b,r):
    v=tuple(j-i for i,j in zip(a,b))
    length=sqrt(sum(i*i for i in v))
    c=cylinder(0,0,0,r,length)
    if hypot(v[0],v[1])>1e-9:
        c=rotate(c,(-v[1],v[0],0),degrees(acos(v[2]/length)))
    elif v[2]<0:
        c=rotate(c,(1,0,0),180)
    return move(c,*a)

