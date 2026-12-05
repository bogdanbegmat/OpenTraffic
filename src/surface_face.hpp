#pragma once

#include <geom/point3.h>
#include <cmath>

namespace ct {

// Tyre contact is recorded in scene units. Preserve the float plane and its
// dominant-axis projection so neighbouring triangles agree at their shared edge.
struct SurfaceFace {
    Point3 normal;
    float distance{}, originU{}, originV{}, bU{}, bV{}, cU{}, cV{};
    int axisU{}, axisV{};
    bool valid{};

    SurfaceFace(Point3 a, Point3 b, Point3 c) {
        normal=(b-a)^(c-a);
        const float length=normal.Length();
        if (!(length>0.f)) return;
        normal/=length;
        distance=(((a+b)+c)*(1.f/3.f))%normal;
        const float x=std::abs(normal.x), y=std::abs(normal.y), z=std::abs(normal.z);
        if (z>x && z>y) { axisU=0; axisV=1; }
        else if (x>y)   { axisU=1; axisV=2; }
        else            { axisU=2; axisV=0; }
        originU=a[axisU]; originV=a[axisV];
        bU=b[axisU]-originU; bV=b[axisV]-originV;
        cU=c[axisU]-originU; cV=c[axisV]-originV;
        const float determinant=bU*cV-cU*bV;
        if (determinant==0.f) return;
        bU/=determinant; bV/=determinant;
        cU/=determinant; cV/=determinant;
        valid=true;
    }

    float nearest(Point3 origin, Point3 segment, float best) const {
        const float denominator=segment%normal;
        if (!valid || denominator==0.f) return best;
        const float fraction=(distance-(origin%normal))/denominator;
        if (!(fraction>=0.f && fraction<=best)) return best;
        const Point3 hit=segment*fraction+origin;
        const float du=hit[axisU]-originU, dv=hit[axisV]-originV;
        const float u=cV*du-cU*dv, v=bU*dv-bV*du;
        return u>=0.f && v>=0.f && u+v<=1.f ? fraction : best;
    }
};

} // namespace ct
