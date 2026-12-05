import pymxs
from pymxs import runtime as rt

def matrix(n,f):
    with pymxs.attime(f):
        m=n.transform
        return [[float(v.x),float(v.y),float(v.z)] for v in (m.row1,m.row2,m.row3,m.row4)]
def diff(a,b):
    return max(abs(x-y) for ra,rb in zip(a,b) for x,y in zip(ra,rb))
def make_spline(points):
    n=rt.SplineShape(name='Road center')
    rt.addNewSpline(n)
    for p in points:rt.addKnot(n,1,rt.Name('corner'),rt.Name('line'),rt.point3(*p))
    rt.updateShape(n)
    return n
def make_vehicle(x,y,count):
    def p(a,b,c):return rt.point3(a+x,b+y,c)
    body=rt.Box(name=rt.uniqueName('Proof body '),width=180,length=440,height=95,pos=p(0,0,45))
    wheels=[]
    for axle in ([140,-140] if count==4 else [145,-65,-150]):
        for side in (-1,1):
            n=rt.Cylinder(name=rt.uniqueName('Proof wheel '),radius=34,height=18)
            n.objectOffsetRot=rt.quat(90,rt.point3(0,1,0))
            n.objectOffsetPos=rt.point3(-9,0,0)
            n.transform=rt.rotateZMatrix(0 if side>0 else 180)*rt.transMatrix(p(82*side,axle,34))
            wheels.append(n)
    return [body,*wheels]
