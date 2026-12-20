"""Editable architecture and landmarks in Blender metres (+Y faces the grid)."""
from math import pi, sin, cos
from mathutils import Vector


def build(section, beam, pearl, silver, ink, red, amber, glass, navy, dark_asphalt):
    def box(label, x, y, z, dx, dy, dz, mat):
        def corners(h):
            return [(x+sx*dx/2, y+sy*dy/2, h)
                    for sx, sy in ((-1,-1), (1,-1), (1,1), (-1,1))]
        section(label, corners(z), corners(z+dz), mat)

    # Sky lounges on the existing garages. Folded plates share a
    # continuous rear edge but reach different heights and overhangs.
    box("Sky lounge", 0, 65, 9.73, 211, 15, 3.92, glass)
    box("Balcony", 0, 74, 9.74, 212, 4, .31, pearl)
    box("Handrail", 0, 75.6, 11.03, 212, .09, .09, silver)
    box("Clerestory", 0, 65, 13.6, 212, 16, .37, ink)
    for i in range(-40,41):
        x = i*2.625
        box("Glazing bar", x, 72.53, 9.8, .14, .21, 3.9, silver)
        box("Baluster", x, 75.6, 10, .07, .07, 1.08, silver)

    folds = [(-109,77,15),(-80,80,19),(-62,77,15),(-28,81,21),
             (-10,77,15),(32,83,24),(49,77,15),(92,82,21),(109,77,15)]
    for i, (a,b) in enumerate(zip(folds, folds[1:])):
        p, q = Vector(a), Vector(b)
        # Two planar triangles per skin, with a red fascia facing the track.
        ra, rb = Vector((a[0],54,14)), Vector((b[0],54,14))
        for base in ([ra,rb,q], [ra,q,p]):
            section("Folded aluminium canopy", base, [v+Vector((0,0,.6)) for v in base],
                    silver if i%2 else pearl)
        beam("Leading edge", p, q, .49, red)
        beam("Underwing spar", ra, p, .46, ink)
        beam("Cantilever", (p.x,72.5,10), p, .35, pearl)
        for k in range(1, 6):
            tip = p.lerp(q,k/6)
            foot = Vector((tip.x,72.5,13.85))
            beam("Tension web", foot, tip, .15, silver)
            beam("Tension web", foot, p.lerp(q,(k-1)/6), .12, ink)
    beam("End rib", (109,54,14), folds[-1], .46, ink)
    beam("End column", (109,72,9.65), folds[-1], .35, pearl)

    # A fairground wheel beyond the first right. Open spokes preserve sky
    # between the two rims and form a recognisable landmark on pit exit.
    hub = Vector((405,43,28))
    axis = Vector((1,0,0))
    def radial(n):
        return Vector((0,cos(n*pi/24),sin(n*pi/24)))
    for sign in (-1,1):
        centre = hub+axis*(sign*1.65)
        for side in (-1,1):
            beam("Wheel trestle", centre, (405+sign*6,43+side*11,-.1), 1.18, pearl)
        for i in range(48):
            a, b = radial(i), radial(i+1)
            beam("Rim", centre+a*24, centre+b*24, .31, pearl)
            beam("Rim", centre+a*22, centre+b*22, .24, red)
            beam("Lattice", centre+a*22, centre+b*24, .13, silver)
            if i%2 == 0:
                beam("Spoke", centre, centre+a*24, .17, pearl)
                beam("Cross spoke", centre-a*1.4, centre+b*22, .08, ink)
    def flange(x, radius):
        return [hub+axis*x+radial(i)*radius for i in range(0,48,3)]
    section("Hub",flange(-3,2.3),flange(3,2.3),red)
    section("Axle",flange(-3.25,1.25),flange(3.25,1.25),pearl)
    for i in range(0,48,2):
        p = hub+radial(i)*24
        beam("Hanger", p-axis*1.9, p+axis*1.9, .21, ink)
        box("Cabin", p.x,p.y,p.z-2.45,3.12,2.1,2.35,glass)
        box("Cabin base", p.x,p.y,p.z-2.6,3.25,2.2,.84,red if i%4 else navy)
        box("Cabin roof", p.x,p.y,p.z-.25,3.25,2.2,.28,pearl)
    box("Boarding platform",405,43,-.1,17,30,1.45,navy)

    # Barrel-vault service hangars. Their long sides and door divisions
    # give distance cues along the otherwise very open back straight.
    for x,y,side in ((-508,37,-1),(-508,-42,-1),(527,-421,1),(527,-344,1)):
        def end(u):
            return [(u,y-29,-.1),(u,y+29,-.1)]+[
                (u,y+29*cos(j*pi/12),8+8*sin(j*pi/12)) for j in range(13)]
        section("Hangar", end(x-31), end(x+31), silver)
        face=x-side*31
        box("Rolling doors",face,y,0,.4,45,9,ink)
        for j in range(-3,4):
            box("Shutter",face-side*.24,y+6*j,0,.2,5.85,8.64,navy)
        box("Roof lights",face-side*.25,y,9.5,.35,41,1.45,glass)
        box("Lintel",face-side*.32,y,8.7,.54,48,.55,amber)
        for k in range(7):
            for sign in (-1,1):
                box("Buttress",x+k*9-27,y+sign*29,0,.55,.68,8.25,ink)

    for x,y in ((292,166),(-285,-346),(-135,43),(285,-260)):
        beam("Windsock mast",(x,y,-.1),(x,y,13),.23,silver)
        def hoop(k):
            r = .93-.085*k
            return [(x+.83*k,y+r*cos(i*pi/5),13-.055*k*k+r*sin(i*pi/5))
                    for i in range(10)]
        for k in range(7):
            section("Wind cone",hoop(k),hoop(k+1),red if k%2==0 else pearl)


    # Retired runway in the infield. Thin paint sits below the car contact
    # plane, clear of the circuit and of the meadow surface at -5 cm.
    box("Disused runway",211,-137,-.045,34,264,.012,dark_asphalt)
    for sign in (-1,1):
        box("Edge stripe",211+sign*16,-137,-.03,.24,261,.005,silver)
        for i in range(5):
            box("Threshold",211+sign*(2+i*2.6),-255,-.03,1.3,19,.005,silver)
    for i in range(8):
        box("Centre dash",211,-229+i*29,-.03,.36,13,.005,silver)

    # Track hospitality marquees. Alternate the roof peaks and coloured
    # valances so each cluster has a silhouette of its own.
    for cx,y,n in ((-75,-471,8),(-327,-245,5),(205,24,7)):
        for i in range(n):
            x = cx+(i-(n-1)/2)*11.8
            box("Pavilion",x,y,-.1,10.6,12,4.1,pearl)
            box("Hospitality windows",x,y,1,10.65,12.1,2.65,glass)
            box("Valance",x,y,4,11.25,12.65,.47,navy if i%3 else red)
            def eaves(r,z):
                return [(x+sx*r*5.65,y+sy*r*6.35,z)
                        for sx,sy in ((-1,-1),(1,-1),(1,1),(-1,1))]
            section("Tensile roof",eaves(1,4.46),eaves(.05,8.8+i%2),pearl)
            for dx in (-5,0,5):
                box("Window jamb",x+dx,y,.1,.24,12.25,4,pearl)
