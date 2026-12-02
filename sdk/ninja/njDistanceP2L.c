#include <ninja.h>
#include <sg_xpt.h>

/* the distance squared below which p counts as on the line */
#define ON_LINE 0.025F

#ifdef NONMATCHING
Float njDistanceP2L(NJS_POINT3 *p, NJS_LINE *l, NJS_POINT3 *cp)
{
    shz_vec3_t point = shz_vec3_deref(&p->x);
    shz_vec3_t origin = shz_vec3_deref(&l->px);
    shz_vec3_t vector = shz_vec3_deref(&l->vx);
    shz_vec3_t near = shz_vec3_add(
        origin, shz_vec3_scale(
                    vector, shz_divf_fsrra(
                                shz_vec3_dot(vector, shz_vec3_sub(point, origin)),
                                shz_vec3_magnitude_sqr(vector))));
    Float d2 = shz_vec3_distance_sqr(point, near);

    if (cp != NULL) {
        shz_vec3_deref(&cp->x) = near;
    }
    return d2 < ON_LINE ? 0.0F : shz_sqrtf(d2);
}
#else
Float njDistanceP2L(NJS_POINT3 *p, NJS_LINE *l, NJS_POINT3 *cp)
{
    /* @hack redundant: register on t and d2 */
    register Float t;
    register Float d2;

    /* the point of l nearest p is l's point plus t times l's vector */
    t = ((l->vx * (p->x - l->px)) + (l->vy * (p->y - l->py)) +
         (l->vz * (p->z - l->pz))) /
        ((l->vx * l->vx) + (l->vy * l->vy) + (l->vz * l->vz));
    if (cp != NULL) {
        cp->x = l->px + (t * l->vx);
        cp->y = l->py + (t * l->vy);
        cp->z = l->pz + (t * l->vz);
        d2 = ((p->x - cp->x) * (p->x - cp->x)) +
             ((p->y - cp->y) * (p->y - cp->y)) +
             ((p->z - cp->z) * (p->z - cp->z));
    } else {
        d2 = ((p->x - (l->vx * t) - l->px) * (p->x - (l->vx * t) - l->px)) +
             ((p->y - (l->vy * t) - l->py) * (p->y - (l->vy * t) - l->py)) +
             ((p->z - (l->vz * t) - l->pz) * (p->z - (l->vz * t) - l->pz));
    }
    /* @hack spelling: an else after the arm that returns, where the call
     * after the if would do */
    if (d2 < ON_LINE) {
        return 0.0F;
    } else {
        return njSqrt(d2);
    }
}
#endif
