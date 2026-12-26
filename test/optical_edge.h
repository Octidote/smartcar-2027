/* Host model. Trace a ray from the optical centre to a point emitter.
 * The top face is z=0, in mm. No shell or threshold assumptions here. */
#ifndef TEST_OPTICAL_EDGE_H
#define TEST_OPTICAL_EDGE_H
#include <math.h>
#include <stdbool.h>
#include "optical_shape.h"

static bool board_contains(double x, double y)
{
    bool inside = false;
    for (unsigned j = 0; j < EDGE_COUNT; ++j) {
        const double *a = pcb_vertices[j], *b = pcb_vertices[j+1];
        if ((a[1]>y) != (b[1]>y) && x < a[0]+(y-a[1])*(b[0]-a[0])/(b[1]-a[1]))
            inside = !inside;
    }
    return inside;
}

static bool board_shadow(unsigned channel, double dx, double dy, double dz)
{
    /* Only front-facing rays reach this call. In the board plane these
     * move radially outwards. Stop at the circumscribed circle. */
    const double *origin = pcb_lenses[channel];
    const double x = origin[0], y = origin[1], z = origin[2];
    if (dz >= -z) return false;
    const double enter = -z/dz;
    const double tx = x+dx*enter, ty = y+dy*enter;
    const double radial = x*dx+y*dy;
    if (radial >= 0 && tx*tx+ty*ty > PCB_RADIUS_SQ) return false;
    double leave = fmin(1.0,-(z+PCB_DEPTH)/dz);
    const double span = dx*dx+dy*dy;
    if (span > 0) {
        const double gap = PCB_RADIUS_SQ-x*x-y*y;
        leave = fmin(leave,gap/(sqrt(radial*radial+span*gap)+radial));
    }
    if (leave < enter) return false;
    const double vx = dx*leave, vy = dy*leave;
    const bool local = fabs(vx) <= 12 && fabs(vy) <= 12;
    const unsigned count = local ? edge_counts[channel] : EDGE_COUNT;
    const double xmin = fmin(x,x+vx)-1e-9, xmax = fmax(x,x+vx)+1e-9;
    const double ymin = fmin(y,y+vy)-1e-9, ymax = fmax(y,y+vy)+1e-9;
    bool before = false;
    for (unsigned k=0; k<count; ++k) {
        const unsigned j = local ? nearby_edges[channel][k] : k;
        const double *a = pcb_vertices[j], *b = pcb_vertices[j+1];
        if ((a[0] < xmin && b[0] < xmin) || (a[0] > xmax && b[0] > xmax) ||
            (a[1] < ymin && b[1] < ymin) || (a[1] > ymax && b[1] > ymax)) continue;
        const double u = b[0]-a[0], v = b[1]-a[1], ax = a[0]-x, ay = a[1]-y;
        const double det = dx*v-dy*u;
        const double cross = ax*dy-ay*dx;
        if (fabs(det) < 1e-12) {
            if (fabs(cross) < 1e-12 && fmax(fmin(tx,x+vx),fmin(a[0],b[0])) <= fmin(fmax(tx,x+vx),fmax(a[0],b[0]))
                && fmax(fmin(ty,y+vy),fmin(a[1],b[1])) <= fmin(fmax(ty,y+vy),fmax(a[1],b[1]))) return true;
            continue;
        }
        const double s = cross/det;
        if (s < -1e-10 || s > 1+1e-10) continue;
        const double t = (ax*v-ay*u)/det;
        if (t < 0 || t > leave+1e-12) continue;
        if (t >= enter-1e-12) return true;
        before = true;
    }
    /* A ray can pass completely above a notch wall before entering the slab. */
    return before && board_contains(tx,ty);
}
#endif
