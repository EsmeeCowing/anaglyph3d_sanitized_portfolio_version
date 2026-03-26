#ifndef _MESH_H
#define _MESH_H

#include "gl.h"

typedef struct {
    float x;
    float y;
    float z;
} vertex_t;

typedef struct {
    int u;
    int v;
    color_t color;
} edge_t;

typedef struct {
    vertex_t* vertices;
    edge_t* edges;
    long num_vertices;
    long num_edges;
} mesh_t;

typedef struct {
    int x;
    int y;
} coord_t;

void draw_line(coord_t c1, coord_t c2, color_t c);

#endif