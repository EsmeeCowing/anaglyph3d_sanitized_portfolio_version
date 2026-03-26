#ifndef ANAGLYPH_3D_H
#define ANAGLYPH_3D_H
/*
 * File: anaglyph_3d.h
 *
 * Description: Anaglyph module that, given details about the viewer position, will draw a mesh_t in anaglyph 3d
 *
 * Author: Esmée Cowing <ecowing@stanford.edu>
 */

#include "quat.h"
#include "mesh.h"
#include "gl.h"

//Purpose: initialize the anaglyph 3D renderer by storing the camera position and stereo rendering parameters that will be used for future model draws.
//Arguments: 
//  camera_position: position of the camera.
//  eye_separation: istance between the left and right eyes of the viewer.
//  convergence: Depth at which the left-eye and right-eye images have zero parallax. Objects at this depth appear at the screen plane.
//  depth_scale: This essentially controls how much depth affects the perspective projection.
void anaglyph3d_init(vec_t camera_position, float eye_separation, float convergence, float depth_scale);

//Purpose: draw a mesh in either anaglyph stereo (with option to just draw normally)
//Arguments: 
//  model: mesh to draw. 
//  position: position of the model.
//  orientation: quaternion representing the model rotation.
//  anaglyph_off: flag controlling whether stereo rendering is disabled. A nonzero value draws a single white projection, and a value of 0 draws red/cyan stereo projections.
void anaglyph3d_draw_model(mesh_t model, vec_t position, quat_t orientation, int anaglyph_off);

#endif