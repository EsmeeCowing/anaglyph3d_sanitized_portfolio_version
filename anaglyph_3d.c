#include "anaglyph_3d.h"
/*
 * File: anaglyph_3d.c
 *
 * Description: implementation of 3d analglyph drawing for mesh_t
 *
 * Author: Esmée Cowing <ecowing@stanford.edu>
 */

/**********************************************************************
 *                        FILE-LEVEL GLOBALS                          *
 **********************************************************************/

typedef struct {
    vec_t camera_position;
    float eye_separation;
    float convergence;
    float depth_scale;

} anaglyph3d_instance_t;

static anaglyph3d_instance_t anaglyph3d_info;

/**********************************************************************
 *                        HELPER FUNCTIONS                            *
 **********************************************************************/

//I referenced this page to write this code: https://staff.fnwi.uva.nl/r.vandenboomgaard/IPCV20162017/LectureNotes/CV/PinholeCamera/PinholeCamera.html 
static coord_t project_with_depth(vec_t v){
    int center_x =  gl_get_width() / 2;
    int center_y =  gl_get_height() / 2;

    coord_t return_val;
    return_val.x = (center_x + (anaglyph3d_info.depth_scale * v.x) / v.z);
    return_val.y = (center_y - (anaglyph3d_info.depth_scale * v.y) / v.z);
    
    return return_val;
}

static float get_parallax(vec_t v){
    return anaglyph3d_info.eye_separation * (1.0 - (anaglyph3d_info.convergence / v.z));
}

/**********************************************************************
 *                        PUBLIC FUNCTIONS                            *
 **********************************************************************/


void anaglyph3d_init(vec_t camera_position, float eye_separation, float convergence, float depth_scale){ 
    anaglyph3d_info.camera_position = camera_position;
    anaglyph3d_info.eye_separation = eye_separation;
    anaglyph3d_info.depth_scale = depth_scale;
    anaglyph3d_info.convergence = convergence;

}

//Referenced the code and explanations here to write this function: https://cgvr.cs.uni-bremen.de/teaching/vr_literatur/Rendering%203D%20Anaglyph%20in%20OpenGL.pdf 
void anaglyph3d_draw_model(mesh_t model, vec_t position, quat_t orientation, int anaglyph_off){
    coord_t middle_coords[model.num_vertices];
    coord_t left_coords[model.num_vertices];
    coord_t right_coords[model.num_vertices];

    for (int i = 0; i < model.num_vertices; i++) {
        vec_t v = {model.vertices[i].x, model.vertices[i].y, model.vertices[i].z};
        v = rotate_vec(v, orientation);
        v = vec_add(v, position);
        v = vec_add (vec_scale(anaglyph3d_info.camera_position, -1), v);

        float p = get_parallax(v);
        middle_coords[i] = project_with_depth(v);
        left_coords[i].x = (int)(middle_coords[i].x - 0.5 * p);
        left_coords[i].y = middle_coords[i].y;

        right_coords[i].x = (int)(middle_coords[i].x + 0.5 * p);
        right_coords[i].y = middle_coords[i].y;
    }

    for (int i = 0; i < model.num_edges; i++) {
        edge_t edge = model.edges[i]; 
        if (anaglyph_off){
            draw_line(middle_coords[edge.u], middle_coords[edge.v], GL_WHITE);
        } 
        else{
            draw_line(left_coords[edge.u], left_coords[edge.v], GL_RED);
            draw_line(right_coords[edge.u], right_coords[edge.v], GL_CYAN); //debug step to make sure cyan is g+b
        }
    }  
}