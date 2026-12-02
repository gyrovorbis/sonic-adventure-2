/* kernels that stand in for a window. a window pushes the unit matrix, and may
 * move it by njTranslateV or njTranslateEx. it turns the matrix by one or more
 * of njRotateX, njRotateY and njRotateZ, each with a null matrix. it then
 * transforms one vector by njCalcVector, or one point by njCalcPoint, and pops.
 * a kernel does the same by SH4ZAM's one-off rotations, and leaves XMTRX and
 * the matrix stack alone. Each caller supplies three contiguous floats per
 * vector, and out may alias any input.
 *
 * a kernel doesn't give the window's bits. SH4ZAM turns the vector one axis at
 * a time by FMUL and FADD, where the window builds the matrix by FTRV and reads
 * it by FIPR. for a finite vector, the two come within rounding of each other.
 *
 * a window of a kernel's shape, with no statement but its calls and no branch,
 * takes one guard. its #ifdef NONMATCHING side is one call of the kernel. its
 * #else side is the window, from its push to its pop. the call spells the
 * window's own arguments, in the kernel's order. it passes each vector by its
 * first float's address, and the angles in the order x, y, z.
 * tools/windows.py --check holds each guarded window to this. a source includes
 * this header as "engine/dc/turn.h", under #ifdef NONMATCHING.
 *
 * an angle is a Ninja Angle, 65536 to a turn, and FSCA reads its low 16 bits.
 * njCalcVector here doesn't scale its result to unit length, since src/main.c
 * passes njInitMatrix a flag of 0. */
#ifndef DC_TURN_H
#define DC_TURN_H

#include <stdint.h>

/* in turned about one axis by ang: njRotateX, njRotateY or njRotateZ, then
 * njCalcVector */
void zam_vec3_turn_x(int32_t ang, const float *in, float *out);
void zam_vec3_turn_y(int32_t ang, const float *in, float *out);
void zam_vec3_turn_z(int32_t ang, const float *in, float *out);

/* in turned about y by y, then about x by x, then about z by z. the window
 * turns by njRotateZ, njRotateX and njRotateY in that order */
void zam_vec3_turn_yxz(int32_t x, int32_t y, int32_t z, const float *in,
                       float *out);
/* in turned about z by z, then about x by x, then about y by y. the window
 * turns by njRotateY, njRotateX and njRotateZ in that order */
void zam_vec3_turn_zxy(int32_t x, int32_t y, int32_t z, const float *in,
                       float *out);

/* pos plus offset turned about y by ang. the window calls njTranslateEx and
 * njRotateY on the unit matrix, then njCalcPoint */
void zam_vec3_place_y(const float *pos, int32_t ang, const float *offset,
                      float *out);

/* pos plus offset turned about x by x, then about y by y, then about z by z.
 * the window moves the unit matrix by pos. it turns it by njRotateZ, njRotateY
 * and njRotateX in that order, then reads by njCalcPoint */
void zam_vec3_place_xyz(const float *pos, int32_t x, int32_t y, int32_t z,
                        const float *offset, float *out);

#endif
