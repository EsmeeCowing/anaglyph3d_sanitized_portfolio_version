#include "mesh.h"
#include "fb.h"

// Adapted from en.wikipedia.org/wiki/Bresenham%27s_line_algorithm
void draw_line(coord_t c0, coord_t c1, color_t c) {
    int x0 = c0.x;
    int y0 = c0.y;
    int x1 = c1.x;
    int y1 = c1.y;

    unsigned int width = fb_get_width();
    unsigned int height = fb_get_height();

    // line must be entirely within framebuffer
    if (x0 < 0 || x0 >= width) return;
    if (x1 < 0 || x1 >= width) return;
    if (y0 < 0 || y0 >= height) return;
    if (y1 < 0 || y1 >= height) return;

    int dx = (x0 < x1) ? (x1 - x0) : (x0 - x1); // dx = |x1 - x0|
    int sx = (x0 < x1) ? 1 : -1;

    int dy = (y0 < y1) ? -(y1 - y0) : -(y0 - y1); // dy = -|y1 - y0|
    int sy = (y0 < y1) ? 1 : -1;

    int error = dx + dy;

    unsigned int (*im)[width] = fb_get_draw_buffer();

    while (1) {
        im[y0][x0] |= c; //I changed this to |= so that both red and cyan can be written
        
        int e2 = 2 * error;
        if (e2 >= dy) {
            if (x0 == x1) break;
            error += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            if (y0 == y1) break;
            error += dx;
            y0 += sy;
        }
    }
}