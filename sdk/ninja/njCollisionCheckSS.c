#include <ninja.h>
#include <sg_xpt.h>

#ifdef NONMATCHING
Int njCollisionCheckSS(NJS_SPHERE *sphere1, NJS_SPHERE *sphere2)
{
    Float reach = sphere1->r + sphere2->r;

    return reach > 0.0F &&
           reach * reach > shz_vec3_distance_sqr(shz_vec3_deref(&sphere1->c.x),
                                                 shz_vec3_deref(&sphere2->c.x));
}
#else
Int njCollisionCheckSS(NJS_SPHERE *sphere1, NJS_SPHERE *sphere2)
{
    /* @hack spelling: distance, a local for the centers' distance, where
     * njSqrt's call in the comparison would do */
    Float distance;

    distance =
        njSqrt(((sphere1->c.x - sphere2->c.x) * (sphere1->c.x - sphere2->c.x)) +
               ((sphere1->c.y - sphere2->c.y) * (sphere1->c.y - sphere2->c.y)) +
               ((sphere1->c.z - sphere2->c.z) * (sphere1->c.z - sphere2->c.z)));
    return sphere1->r + sphere2->r > distance;
}
#endif
