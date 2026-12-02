#include <ninja.h>

#ifdef NONMATCHING
void njGetPlaneNormal(NJS_POINT3 *p, NJS_VECTOR *v)
{
    shz_vec3_t base = shz_vec3_deref(&p[0].x);
    shz_vec3_t normal =
        shz_vec3_cross(shz_vec3_sub(shz_vec3_deref(&p[1].x), base),
                       shz_vec3_sub(shz_vec3_deref(&p[2].x), base));

    v->x = normal.x;
    v->y = normal.y;
    v->z = normal.z;
}
#else
void njGetPlaneNormal(NJS_POINT3 *p, NJS_VECTOR *v)
{
    v->x = ((p[1].y - p[0].y) * (p[2].z - p[0].z)) -
           ((p[1].z - p[0].z) * (p[2].y - p[0].y));
    v->y = ((p[1].z - p[0].z) * (p[2].x - p[0].x)) -
           ((p[1].x - p[0].x) * (p[2].z - p[0].z));
    v->z = ((p[1].x - p[0].x) * (p[2].y - p[0].y)) -
           ((p[1].y - p[0].y) * (p[2].x - p[0].x));
}
#endif
