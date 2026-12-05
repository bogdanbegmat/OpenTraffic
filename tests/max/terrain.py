"""Verify wheel contact and signal isolation on two superimposed, banked roads."""
import math
from pymxs import runtime as rt

def different_axles(lib,make_vehicle,make_spline,matrix):
    rt.resetMaxFile(rt.Name('noPrompt'))
    rt.units.SystemType=rt.Name('centimeters');rt.units.SystemScale=1;rt.frameRate=25
    road=make_spline([(0,-5000,0),(0,5000,0)])
    mod=rt.CityTraffic_Road();rt.addModifier(road,mod)
    mod.Strip_Width=360;mod.Forward_Strip=1;mod.Backward_Strip=0
    floor=rt.Plane(width=4000,length=12000)
    assert lib.ctSurface(int(floor.handle)),lib.ctStatus()
    parts=make_vehicle(180,0,6)
    sizes=[26,26,35,35,47,47]
    for wheel,radius,lift in zip(parts[1:],sizes,[0,0,8,8,-4,-4]):
        wheel.radius=radius
        wheel.pos=rt.point3(wheel.pos.x,wheel.pos.y,radius+lift)
    rt.select(rt.Array(*parts));assert lib.ctSetup(2),lib.ctStatus()
    rig=rt.selection[0];rig.Acceleration=0
    assert lib.ctTrace(0,60,2,7)==1,lib.ctStatus()
    errors=[]
    for frame in (2,18.5,50):
        body_z_axis=matrix(parts[0],frame)[2][2]
        for wheel,radius in zip(parts[1:],sizes):
            errors.append(abs(matrix(wheel,frame)[3][2]-radius*body_z_axis))
    assert max(errors)<.15,errors
    return max(errors)

def run(lib,make_vehicle,make_spline,matrix):
    rt.resetMaxFile(rt.Name('noPrompt'))
    rt.units.SystemType=rt.Name('centimeters'); rt.units.SystemScale=1; rt.frameRate=25
    def z(x,y):return .035*x+.065*y
    def retained(n):return rt.maxOps.getNodeByHandle(int(n.handle))
    vertices=[]
    for deck in (0,1200):
        for x,y in ((-1000,-10000),(1000,-10000),(1000,10000),(-1000,10000)):
            vertices.append(rt.point3(x,y,z(x,y)+deck))
    ground=rt.mesh(vertices=rt.Array(*vertices),faces=rt.Array(*(rt.point3(*f) for f in ((1,2,3),(1,3,4),(5,6,7),(5,7,8)))))
    assert lib.ctSurface(int(ground.handle)),lib.ctStatus()
    groups=[]
    for deck,count,typeid in ((0,6,1),(1200,4,0)):
        road=make_spline([(0,-9000,z(0,-9000)+deck),(0,9000,z(0,9000)+deck)])
        mod=rt.CityTraffic_Road();rt.addModifier(road,mod)
        mod.Forward_Strip=1;mod.Backward_Strip=0;mod.Strip_Width=360
        parts=make_vehicle(180,-3000,count)
        parent=rt.Dummy(pos=rt.point3(222,345,67)) if count==4 else None
        for n in parts:
            n.pos=n.pos+rt.point3(0,0,z(180,-3000)+deck)
            if parent:n.parent=parent
        rt.select(rt.Array(*parts))
        assert lib.ctSetup(typeid), lib.ctStatus()
        rig=rt.selection[0];rig.Max_Speed=18;rig.Acceleration=3
        groups.append(parts)
    lower=groups[0][0];upper=groups[1][0]
    signal=rt.TrafficLight(pos=rt.point3(180,-2300,z(180,-2300)))
    signal.Width=170;signal.Length=50;signal.Input_Type=0
    signal.Period=120*int(rt.ticksPerFrame)
    signal.Diagram=rt.Array(*([0]*24))
    assert lib.ctTrace(0,160,1,7)==2,lib.ctStatus()
    red=matrix(lower,160)[3][1];free=matrix(upper,160)[3][1]
    assert red < -2500 and free-red>800,(red,free)
    signal.Diagram=rt.Array(*([1]*24))
    assert lib.ctTrace(0,160,1,7)==2,lib.ctStatus()
    green=matrix(lower,160)[3][1]
    assert green-red>800,(green,red)
    errors=[]
    for deck,meshes in zip((0,1200),groups):
        for f in (60,80,100,150):
            bm=matrix(meshes[0],f)
            assert abs(bm[1][2]-.065)<.015 and abs(bm[0][2]-.035)<.015,(bm[1],bm[0])
            for w in meshes[1:]:
                x,y,h=matrix(w,f)[3]
                errors.append(abs(h-(z(x,y)+deck+34)))
        for wheel in meshes[1:]:
            a,b=matrix(wheel,69),matrix(wheel,74)
            assert max(abs(p-q) for r,s in zip(a[:3],b[:3]) for p,q in zip(r,s))>.1
    assert max(errors)<2.5,max(errors)
    mixed_error=different_axles(lib,make_vehicle,make_spline,matrix)
    return dict(deck_separation_m=12.,wheel_samples=len(errors),max_contact_error_cm=max(errors),mixed_radius_contact_error_cm=mixed_error,
                timed_signal_red_green_y_cm=[red,green],upper_deck_end_y_cm=free)
