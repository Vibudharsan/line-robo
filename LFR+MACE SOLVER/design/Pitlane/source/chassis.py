"""Parametric Pitlane chassis and assembly. +Y forward, origin at the axle on the floor."""
from dataclasses import dataclass
from math import cos, pi, sin
from geometry import (box, circle, common, cone, cut, cylinder, group, move, outline,
                      plate, rect, rod, rotate, slot, sphere, tube, unite)

# Updated from user's physical ruler measurements (Dec 2026):
# - 43.5 mm N20 treaded wheels (up to 18.5 mm width)
# - 75 x 40 x 20 mm battery pack
# - Robojunkies 94 x 14 x 3 mm curved 8-sensor array (~54 mm mounting pitch)
TRACK, TYRE_D, TYRE_W = 112.0, 43.5, 18.5
LEAD = 66.0
DECK_Z, DECK_T = 29.0, 3.2
BREADBOARD = (45.0, 35.0, 8.5)
POCKET = (47.2, 37.2)
BOARD_Y, POWER_Y = -3.0, -40.7
ARM_Z, ARM_T = 12.0, 3.6
SKID_Y = -59.5
SLED_Z, SLED_T = 4.8, 2.0
PACK = (75.0, 40.0, 20.0)
PACK_Y = -34.0
BRACKET_X, BRACKET_PITCH = 30.5, 18.0
SENSOR_PITCH = 54.0
PCB_TOP = 6.0

RED=(216,44,58); COBALT=(39,79,191); RUBBER=(49,54,63); CHARCOAL=(40,53,68)
IVORY=(237,236,224); SILVER=(181,193,201); STEEL=(115,130,145); GOLD=(194,145,59)
GRAPHITE=(39,57,71); GREEN=(39,103,86); NAVY=(44,96,150); PERF=(162,111,60)

@dataclass
class Item:
    name: str
    layer: str
    color: tuple
    shape: object
    bare: bool = True


def deck():
    # F1 monocoque silhouette: narrow front bulkhead, 83 mm waist clearing the
    # 43.5 x 18.5 mm tyres by >5 mm/side, and a widened rear pod above the
    # 75 x 40 x 20 mm battery pack tapering to the rear wing tail.
    p = [(-20.0,-67.0),(20.0,-67.0),(22.0,-58.0),(45.5,-54.0),(45.5,-23.5),
         (41.5,-21.5),(41.5,11.0),(37.5,14.5),(20.5,17.5),
         (27.5,22.0),(27.5,29.5),(18.0,35.0),(-18.0,35.0),(-27.5,29.5),
         (-27.5,22.0),(-20.5,17.5),(-37.5,14.5),(-41.5,11.0),(-41.5,-21.5),
         (-45.5,-23.5),(-45.5,-54.0),(-22.0,-58.0)]
    holes = [slot(s*BRACKET_X,t*BRACKET_PITCH/2,3.6,4.4)
             for s in (-1,1) for t in (-1,1)]
    holes += [circle(x,23,1.7) for x in (-14,14)]
    holes += [circle(x,y,1.7) for x in (-41.5,41.5) for y in (-51.0,-24.0)]
    holes += [circle(x,y,1.4) for x,y in [(-37.5,POWER_Y),(37.5,POWER_Y),(-23.5,25.7),(23.5,25.7)]]
    holes += [circle(0,SKID_Y,1.65),slot(0,23,5.5,3.2,"x")]
    holes += [circle(x,-62.5,1.65) for x in (-12,12)]
    holes += [slot(x,-54.0,2.8,2.0) for x in (14,30)]
    holes += [slot(-17,-54.0,4.0,3.2,"x")]
    radii = [2.2,2.2,3.0,3.5,3.0,2.5,3.5,2.5,2.5,2.5,2.5,2.5,
             2.5,2.5,2.5,2.5,2.5,3.5,2.5,3.0,3.5,3.0]
    body = plate(outline(p,radii),holes,DECK_Z,DECK_T)
    # Four low L-shaped stops leave the connector sides open and allow removal.
    stops = []
    for sx in (-1,1):
        for sy in (-1,1):
            a, b = POCKET[0]/2, POCKET[1]/2
            corner = [(a-6,b),(a,b),(a,b-5.2),(a+1.6,b-5.2),
                      (a+1.6,b+1.6),(a-6,b+1.6)]
            stops.append(plate(outline([(sx*x,BOARD_Y+sy*y) for x,y in corner],0.3),
                               [],DECK_Z+DECK_T-0.05,2.05))
    # Sculpted F1 sidepod intake cowls outside the bracket screw heads & USB plug.
    sidepods = []
    for sx in (-1,1):
        cowl = [(sx*36.0,-21.0),(sx*41.2,-21.0),(sx*41.2,10.8),
                (sx*37.2,14.2),(sx*33.0,14.5),(sx*33.0,10.5),(sx*36.5,8.2),
                (sx*36.5,-16.5)]
        if sx < 0:
            cowl = list(reversed(cowl))
        sidepods.append(plate(outline(cowl,1.0),[],DECK_Z+DECK_T-0.05,4.25))
    return unite(body,*stops,*sidepods)


def boom():
    # Swept F1 front wing (102 mm span, narrower than tyres) and tapered nosecone.
    half = [(0,15.0),(19.5,15.0),(19.5,28.0),(15.0,35.0),(16.2,57.0),
            (26.0,59.5),(46.0,56.0),(51.0,56.5),(51.0,64.0),(47.5,66.2),
            (26.0,71.5),(12.5,75.5),(0,77.5)]
    pts = half + [(-x,y) for x,y in reversed(half[1:-1])]
    pts = pts[1:]
    # T-shaped bay clears the 25.4 mm sensor header (offset ~2-3 mm behind holes at Y=66).
    bay = [(7.5,35.0),(7.5,58.5),(14.5,58.5),(14.5,68.8),
           (-14.5,68.8),(-14.5,58.5),(-7.5,58.5),(-7.5,35.0)]
    holes = [outline(bay,1.2)]
    holes += [slot(x,23,6.0,3.4) for x in (-14,14)]
    holes += [slot(s*SENSOR_PITCH/2,LEAD,6.0,3.4,"x") for s in (-1,1)]
    wing = plate(outline(pts,1.1),holes,ARM_Z,ARM_T)
    endplates = [plate(outline([(sx*49.2,55.5),(sx*51.2,55.5),(sx*51.2,64.5),
                                (sx*49.2,65.8)] if sx>0 else
                               [(sx*49.2,65.8),(sx*51.2,64.5),(sx*51.2,55.5),
                                (sx*49.2,55.5)],0.4),[],ARM_Z,10.0) for sx in (-1,1)]
    flaps = [plate(outline([(sx*32.5,58.2),(sx*48.8,56.5),(sx*48.8,61.2),
                            (sx*32.5,63.2)] if sx>0 else
                           [(sx*32.5,63.2),(sx*48.8,61.2),(sx*48.8,56.5),
                            (sx*32.5,58.2)],0.6),[],ARM_Z+ARM_T-0.05,2.25) for sx in (-1,1)]
    cheeks = [plate(outline([(sx*8.5,35.5),(sx*14.0,35.5),(sx*15.0,56.5),
                             (sx*8.5,56.5)] if sx>0 else
                            [(sx*8.5,56.5),(sx*15.0,56.5),(sx*14.0,35.5),
                             (sx*8.5,35.5)],0.7),[],ARM_Z+ARM_T-0.05,3.25) for sx in (-1,1)]
    nose_cap = plate(outline([(-11.5,69.5),(11.5,69.5),(9.5,74.8),(0,76.8),
                              (-9.5,74.8)],0.8),[],ARM_Z+ARM_T-0.05,2.45)
    return unite(wing,*endplates,*flaps,*cheeks,nose_cap)


def rear_wing():
    # Support-free F1 rear wing: all faces share a flat Y=-69.0 back plane.
    z0 = DECK_Z + DECK_T
    base = plate(outline([(-16.0,-69.0),(16.0,-69.0),(16.0,-58.5),(-16.0,-58.5)],1.2),
                 [circle(x,-62.5,1.65) for x in (-12,12)],z0,3.0)
    pylons = []
    for sx in (-1,1):
        pylon_pts = [(sx*5.0,-69.0),(sx*8.0,-69.0),(sx*8.0,-59.5),(sx*5.0,-59.5)]
        pylons.append(plate(outline(pylon_pts if sx>0 else list(reversed(pylon_pts)),0.4),
                            [],z0+2.9,16.5))
    main_pts = [(-46.0,-69.0),(46.0,-69.0),(46.0,-61.0),(16.0,-58.5),
                (-16.0,-58.5),(-46.0,-61.0)]
    mainplane = plate(outline(main_pts,0.8),[],z0+17.0,2.8)
    drs_pts = [(-46.0,-69.0),(46.0,-69.0),(46.0,-64.3),(0,-63.1),(-46.0,-64.3)]
    drs_flap = plate(outline(drs_pts,0.6),[],z0+22.2,2.4)
    ep_yz = [(-69.0,z0+9.8),(-61.0,z0+13.3),(-58.0,z0+25.3),(-69.0,z0+27.3)]
    ep_slab = rotate(rotate(plate(outline(ep_yz,0.8),[],-1.1,2.2),(1,0,0),90),(0,0,1),90)
    endplates = [move(ep_slab,x=sx*46.1) for sx in (-1,1)]
    return unite(base,*pylons,mainplane,drs_flap,*endplates)


def sled():
    # Sized for a 75 x 40 x 20 mm battery pack centered at Y=-34.0 mm,
    # keeping 76.3 mm clear between the outer spacers at x=+-41.5 mm.
    p=[(-28.0,-59.0),(28.0,-59.0),(30.5,-55.5),(45.0,-54.5),(45.0,-20.5),
       (38.0,-16.5),(37.5,-9.5),(-37.5,-9.5),(-38.0,-16.5),(-45.0,-20.5),
       (-45.0,-54.5),(-30.5,-55.5)]
    openings=[circle(x,y,1.7) for x in (-41.5,41.5) for y in (-51.0,-24.0)]
    openings += [slot(x,y,5.6,2.3,"x") for x in (-20,20) for y in (-56.5,-11.5)]
    return cut(plate(outline(p,1.2),openings,SLED_Z,SLED_T),cylinder(0,SKID_Y,4.0,6.8,5))


def skid():
    # Height spans from floor Z=0 up to DECK_Z=29.0 mm (calibrated for 43.5 mm wheels).
    # A 4 mm-radius dome (not a point) carries the pack weight so it cannot mark the
    # vinyl (marking the arena disqualifies). Polish it or add PTFE tape after printing.
    dome = common(sphere(0,SKID_Y,4,4),cylinder(0,SKID_Y,0,4,4))
    s = unite(dome,
              cylinder(0,SKID_Y,4,4,DECK_Z-6.0),cone(0,SKID_Y,DECK_Z-2.0,4,5.1,2))
    return cut(s,cylinder(0,SKID_Y,DECK_Z-9.6,1.25,10))


def axis_part(shape, right_start):
    return move(rotate(shape,(0,1,0),90),right_start,0,TYRE_D/2)


def tread():
    n=32; rad=TYRE_D/2; start=TRACK/2-TYRE_W/2
    def band(z,h):
        profile=[]
        for i in range(n):
            for fraction,r in [(0,rad-0.85),(.18,rad-0.85),(.28,rad),(.90,rad)]:
                a=(i+fraction)*2*pi/n
                profile.append((r*cos(a),r*sin(a)))
        return plate(outline(profile),[circle(0,0,14.2)],z,h)
    centre=tube(0,0,3.1,rad,14.2,TYRE_W-6.2)
    return axis_part(unite(centre,band(0,3.1),band(TYRE_W-3.1,3.1)),start)


def wheel_hub():
    spokes=[circle(8.5*cos(i*pi/3),8.5*sin(i*pi/3),2.35) for i in range(6)]
    disk=plate(circle(0,0,14.2),[circle(0,0,1.54)]+spokes,0,3.0)
    body=unite(disk,tube(0,0,3,14.2,12.6,TYRE_W-6.0),tube(0,0,3,3.5,1.54,TYRE_W-6.0))
    return axis_part(rotate(body,(1,0,0),180),TRACK/2+TYRE_W/2-0.45)


def bracket():
    p=[(-5.6,-7.6),(-3.3,-7.6),(-3.3,-10.0),(0,-12.0),(3.3,-10.0),
       (3.3,-7.6),(5.6,-7.6),(5.6,7.6),(3.3,7.6),(3.3,10),(0,12.0),
       (-3.3,10),(-3.3,7.6),(-5.6,7.6)]
    top=plate(outline([(x+BRACKET_X,y) for x,y in p],0.7),
              [circle(BRACKET_X,y,1.9) for y in (-BRACKET_PITCH/2,BRACKET_PITCH/2)],26.7,2.3)
    outer=box(BRACKET_X,0,17.0,11.2,15.2,9.7)
    return cut(unite(top,outer),box(BRACKET_X,0,18.4,12.0,12.2,11))


def sensor_outline():
    # Robojunkies 94 x 14 mm curved array.
    return outline([(-47,58.5),(-24,61.2),(0,62.7),(24,61.2),(47,58.5),
                    (47,67.2),(24,70.8),(0,72.5),(-24,70.8),(-47,67.2)],1.0)


def fastener(x,y,z,r=2.8):
    socket=outline([(x+0.43*r*cos(i*pi/3),y+0.43*r*sin(i*pi/3)) for i in range(6)])
    return cut(cylinder(x,y,z,r,1.7),plate(socket,[],z+0.85,1))


def build():
    items=[]; prints={}
    def add(name,layer,color,shape,bare=True):
        items.append(Item(name,layer,color,shape,bare))
        return shape
    def printed(name,color,shape):
        prints[name]=shape
        return add(name,"01_PRINT",color,shape)
    red=printed("Deck",RED,deck())
    printed("Sensor_boom",COBALT,boom())
    printed("Rear_wing",COBALT,rear_wing())
    printed("Battery_sled",GRAPHITE,sled())
    printed("Rear_skid",CHARCOAL,skid())
    for name,color,loc,height,z,printable in [
        ("Boom_spacer",COBALT,[(-14,23),(14,23)],DECK_Z-ARM_Z-ARM_T,ARM_Z+ARM_T,True),
        ("Sensor_spacer",GREEN,[(-SENSOR_PITCH/2,LEAD),(SENSOR_PITCH/2,LEAD)],ARM_Z-PCB_TOP,PCB_TOP,False),
        ("Sled_spacer",GRAPHITE,[(x,y) for x in (-41.5,41.5) for y in (-51.0,-24.0)],DECK_Z-SLED_Z-SLED_T,SLED_Z+SLED_T,True)]:
        for i,(x,y) in enumerate(loc,1):
            part=tube(x,y,z,3.35,1.68,height)
            add(f"{name}_{i}","02_SPACERS",color,part)
            if printable and i==1: prints[name]=part
    from geometry import common
    prints["Bracket_coupon"]=common(red,box(34,0,DECK_Z,18,28,DECK_T))
    rt, rh, rb=tread(),wheel_hub(),bracket()
    # Measured N20 from user ruler photo: ~15.5 mm can, ~9 mm gearbox, 10 mm shaft.
    case=axis_part(plate(rect(0,0,10,12,1.7),[],0,15.5),19.5)
    gears=group(*[axis_part(plate(rect(0,0,10,12,0.7),[],0,1.1),x) for x in (35.0,39.0,43.0)],
                *[rod((35,y,z),(44.0,y,z),.72) for y,z in ((-4,18.75),(4,24.75),(-4,24.75))],
                *[rod((36,y,z),(41.0,y,z),2.1) for y,z in ((-1.9,21.75),(1.9,21.75))])
    shaft=axis_part(cylinder(0,0,0,1.5,10),44.0)
    for side,angle in (("R",0),("L",180)):
        def sided(sh): return rotate(sh,(0,0,1),angle) if angle else sh
        for name,layer,col,sh in [("Tyre","03_WHEELS",RUBBER,rt),("Hub","03_WHEELS",IVORY,rh),
                ("Motor_can","04_DRIVE",SILVER,case),("Gearbox","04_DRIVE",GOLD,gears),
                ("Shaft","04_DRIVE",STEEL,shaft),("N20_bracket","04_DRIVE",IVORY,rb)]:
            add(name+"_"+side,layer,col,sided(sh))
    add("Sensor_PCB","05_SENSOR",GRAPHITE,plate(sensor_outline(),
        [circle(x,LEAD,1.6) for x in (-SENSOR_PITCH/2,SENSOR_PITCH/2)],PCB_TOP-1.6,1.6))
    optics=[]
    for i in range(8):
        x=(i-3.5)*11.8
        y=LEAD-3.15*(x*x-5.9**2)/(41.3**2-5.9**2)
        optics.append(box(x,y,PCB_TOP-3,3.6,2.8,1.4))
    add("Optical_packages_8","05_SENSOR",(73,75,82),group(*optics))
    # Header on physical PCB sits ~2.5 mm behind mounting-hole centerline.
    add("Sensor_header","05_SENSOR",(46,48,56),box(0,LEAD-2.5,PCB_TOP,25.4,2.45,2.5))
    add("Sensor_pin_contacts","05_SENSOR",GOLD,group(*[box((i-4.5)*2.54,LEAD-2.5,8.5,.6,.6,4) for i in range(10)]))
    heads=[fastener(x,y,DECK_Z+DECK_T,3.0) for x in (-BRACKET_X,BRACKET_X) for y in (-BRACKET_PITCH/2,BRACKET_PITCH/2)]
    heads += [fastener(x,y,DECK_Z+DECK_T) for x,y in
              [(0,SKID_Y),(-14,23),(14,23)]+[(x,y) for x in (-41.5,41.5) for y in (-51.0,-24.0)]]
    heads += [fastener(x,-62.5,DECK_Z+DECK_T+3.0,2.6) for x in (-12,12)]
    add("Deck_fastener_heads","06_FASTENERS",STEEL,group(*heads))
    add("Sensor_nuts","06_FASTENERS",SILVER,group(*[
        plate(outline([(x+3.16*cos(i*pi/3),LEAD+3.16*sin(i*pi/3)) for i in range(6)]),
              [circle(x,LEAD,1.5)],ARM_Z+ARM_T,2.3) for x in (-SENSOR_PITCH/2,SENSOR_PITCH/2)]))
    electronics(add,items)
    return items,prints


def electronics(add,items):
    """Existing devices and proposed parts are on distinct switchable CAD layers."""
    body_z=DECK_Z+DECK_T+0.4
    w,d,h=BREADBOARD
    top=body_z+h
    add("Breadboard_adhesive","07_BREADBOARD",(132,142,145),box(0,BOARD_Y,DECK_Z+DECK_T,34,22,.4),False)
    add("Breadboard_body","07_BREADBOARD",IVORY,cut(
        plate(rect(0,BOARD_Y,w,d,1.5),[],body_z,h),
        box(0,BOARD_Y,top-1.1,w+1,3.4,1.3)),False)
    marks=[box((i-8)*2.54,BOARD_Y+s*(3.81+j*2.54),top,.86,.86,.05)
           for i in range(17) for s in (-1,1) for j in range(5)]
    add("Breadboard_socket_pattern","07_BREADBOARD",(128,141,149),group(*marks),False)
    nano_z=top+3.2
    ny=BOARD_Y+1.27
    add("Nano_header_plastic","08_NANO",CHARCOAL,group(*[box(0,ny+s*7.62,top+.05,38.1,2.5,3.15) for s in (-1,1)]),False)
    n_holes=[circle(x,ny+y,.8) for x in (-20.7,20.7) for y in (-7.35,7.35)]
    add("Nano_PCB","08_NANO",NAVY,plate(rect(0,ny,44,18,.65),n_holes,nano_z,1.6),False)
    add("Nano_USB_MiniB","08_NANO",SILVER,cut(box(-19.9,ny,nano_z+1.6,8.7,8,3.7),
        box(-23.6,ny,nano_z+2.15,2.8,6.7,2.55)),False)
    chip=move(rotate(box(0,0,0,6.8,6.8,1.2),(0,0,1),45),1.8,ny,nano_z+1.6)
    add("Nano_MCU_reset","08_NANO",CHARCOAL,group(chip,box(11.8,ny,nano_z+1.6,4.5,3.3,1.6)),False)
    add("Nano_header_contacts","08_NANO",GOLD,group(*[box((i-7)*2.54,ny+s*7.62,nano_z+1.6,.68,.68,.35)
        for s in (-1,1) for i in range(15)]),False)
    reg_x=-11.9; reg_y=POWER_Y; dx=23.1
    reg_fix=[(reg_x-17.8,reg_y+7.5),(reg_x+17.8,reg_y-7.5)]
    driver_pins=[(dx+s*8.89,POWER_Y+(j-3.5)*2.54) for s in (-1,1) for j in range(8)]
    rear_holes=[circle(x,POWER_Y,1.4) for x in (-37.5,37.5)]
    rear_holes += [circle(x,y,1.55) for x,y in reg_fix]+[circle(x,y,.55) for x,y in driver_pins]
    perf_z=DECK_Z+DECK_T+5.0
    add("Rear_perfboard","09_CARRIERS",PERF,plate(rect(0,POWER_Y,81,24,1.5),rear_holes,perf_z,1.6),False)
    front_holes=[circle(x,25.7,1.4) for x in (-23.5,23.5)]
    front_holes += [slot(x,29.2,2.5,1.6) for x in (-3.2,20.3)]
    add("Front_perfboard","09_CARRIERS",PERF,plate(rect(0,25.7,52,18,1.3),front_holes,perf_z,1.6),False)
    loc=[(-37.5,POWER_Y),(37.5,POWER_Y),(-23.5,25.7),(23.5,25.7)]
    add("Carrier_standoffs","09_CARRIERS",IVORY,group(*[tube(x,y,DECK_Z+DECK_T,2.9,1.38,5) for x,y in loc]),False)
    add("Carrier_screws","09_CARRIERS",STEEL,group(*[fastener(x,y,perf_z+1.6,2.35) for x,y in loc]),False)
    sp_z=perf_z+1.6
    pcb_z=sp_z+2.5
    comp_z=pcb_z+1.6
    add("LM2596_insulating_spacers","10_REGULATORS",IVORY,group(*[tube(x,y,sp_z,2.7,1.55,2.5) for x,y in reg_fix]),False)
    add("LM2596_PCB","10_REGULATORS",NAVY,plate(rect(reg_x,reg_y,43.5,21,.6),
        [circle(reg_x-17.8,reg_y+7.5,1.55),circle(reg_x+17.8,reg_y-7.5,1.55)],pcb_z,1.6),False)
    add("LM2596_nylon_heads","10_REGULATORS",IVORY,group(*[fastener(x,y,comp_z,2.4) for x,y in reg_fix]),False)
    add("LM2596_components","10_REGULATORS",CHARCOAL,group(box(-18,reg_y,comp_z,10,9,2.8),
        box(-5.9,reg_y,comp_z,10,10,5.0)),False)
    add("LM2596_capacitors","10_REGULATORS",SILVER,group(cylinder(-29,reg_y-2,comp_z,4.0,10),
        cylinder(5.6,reg_y+2.5,comp_z,3.4,7.2)),False)
    add("LM2596_trimmer","10_REGULATORS",(56,122,181),box(-4,reg_y-7,comp_z,8.0,4,4.5),False)
    add("Trimmer_adjuster","10_REGULATORS",GOLD,cylinder(-2,reg_y-7,comp_z+4.5,1.45,.65),False)
    add("Driver_header_strips","11_MOTOR_DRIVER",CHARCOAL,group(*[box(dx+s*8.89,POWER_Y,sp_z,2.15,20.3,2.5) for s in (-1,1)]),False)
    add("TB6612_breakout","11_MOTOR_DRIVER",(168,43,54),plate(rect(dx,POWER_Y,20.32,20.32,.55),[],pcb_z,1.6),False)
    add("TB6612_IC","11_MOTOR_DRIVER",CHARCOAL,box(dx,POWER_Y,comp_z,5.2,7.7,1.3),False)
    add("TB6612_headers","11_MOTOR_DRIVER",GOLD,group(*[box(dx+s*8.89,POWER_Y+(j-3.5)*2.54,comp_z,.75,.75,.6)
        for s in (-1,1) for j in range(8)]),False)
    add("Proposed_6V_regulator","12_PROVISIONAL",(51,127,107),
        plate(rect(8.5,25.7,20,18,.75),[],pcb_z,1.6),False)
    add("6V_insulating_feet","12_PROVISIONAL",IVORY,
        group(*[box(8.5,y,sp_z,16,2,2.5) for y in (18.5,32.9)]),False)
    add("6V_module_height_reserve","12_PROVISIONAL",GRAPHITE,box(8.5,25.7,comp_z,12,10,7.4),False)
    add("Inline_power_switch_reserve","12_PROVISIONAL",CHARCOAL,
        box(0,1.0,18.0,18,12,10),False)
    add("Start_button_base","13_CONTROLS",CHARCOAL,box(-8.5,25.7,sp_z,6,6,3.1),False)
    add("Start_button_cap","13_CONTROLS",STEEL,cylinder(-8.5,25.7,sp_z+3.1,1.85,1.4),False)
    add("Finish_LED","13_CONTROLS",(236,47,52),unite(cylinder(-16.2,25.7,sp_z,2.1,3.5),
        cone(-16.2,25.7,sp_z+3.5,2.1,1.0,1.5)),False)
    # 75 x 40 x 20 mm battery pack centered at Y=-34.0 mm on soft pad.
    pad_z=SLED_Z+SLED_T
    add("Battery_pad","12_PROVISIONAL",(89,95,100),box(0,PACK_Y,pad_z,73,38,.8),False)
    add("Pack_envelope_75x40x20","12_PROVISIONAL",(90,103,119),
        plate(rect(0,PACK_Y,PACK[0],PACK[1],2),[],pad_z+0.8,PACK[2]),False)
    for x in (-20,20):
        pieces=[box(x,PACK_Y,pad_z+PACK[2]+0.8,5.2,45.0,.55),box(x,PACK_Y,SLED_Z-0.55,5.2,46.0,.55)]
        for y in (-56.5,-11.5):
            inner=-54.0 if y<PACK_Y else -14.0
            pieces += [box(x,y,SLED_Z-0.55,5.2,.55,2.55),box(x,inner,pad_z,5.2,.55,PACK[2]+0.8)]
            pieces += [rod((x+a,y,pad_z),(x+a,inner,pad_z+1.4),.28) for a in (-2.25,0,2.25)]
        add("Pack_strap_"+("L" if x<0 else "R"),"12_PROVISIONAL",CHARCOAL,group(*pieces),False)
