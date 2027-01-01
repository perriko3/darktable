/*
    This file is part of darktable,
    Copyright (C) 2026 darktable developers.

    darktable is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    darktable is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with darktable.  If not, see <http://www.gnu.org/licenses/>.
*/

#pragma once

#include <glib.h>

G_BEGIN_DECLS

/* depth and surface normals of a photo, estimated by a model. vectors are
   in the camera space of the view the model saw: x right, y up, z towards
   the viewer, in units of the median depth of the scene.

   a map is immutable once built and shared between pipes by reference */
typedef struct dt_geometry_map_t
{
  int width, height;
  float *depth;   // distance along the view axis, 0 where there is no surface
  float *normal;  // unit vectors, 3 floats per pixel
} dt_geometry_map_t;

dt_geometry_map_t *dt_geometry_map_new(const int width, const int height);
dt_geometry_map_t *dt_geometry_map_ref(dt_geometry_map_t *map);
void dt_geometry_map_unref(dt_geometry_map_t *map);

/** the focal length, relative to half the image diagonal, and the depth
    shift that turn a model's affine points (x right, y down, z forward)
    into camera space: minimizes |focal * xy / (z + shift) - uv| over the
    points whose mask is above 0.5. FALSE when no camera fits */
gboolean dt_geometry_solve_focal_shift(const float *const points,
                                       const float *const mask,
                                       const int width,
                                       const int height,
                                       float *focal,
                                       float *shift);

/** a model's raw output as a map. fx and fy are the focal lengths relative
    to the image width and height. NULL when no usable surface was found */
dt_geometry_map_t *dt_geometry_map_from_model(const float *const points,
                                              const float *const normal,
                                              const float *const mask,
                                              const int width,
                                              const int height,
                                              float *fx,
                                              float *fy);

/** the map on another grid: pixel (x, y) of the result takes the pixel
    nearest to (m[0] x + m[1] y + m[2], m[3] x + m[4] y + m[5]). nothing is
    averaged, as that would invent surfaces between near and far objects */
dt_geometry_map_t *dt_geometry_map_resample(const dt_geometry_map_t *map,
                                            const int width,
                                            const int height,
                                            const float m[6]);

/** the map as one [0,1] plane of width x 3 * height for 16-bit storage: log
    depth, then the normal's two octahedral coordinates. log_near and
    log_far are needed to decode it. free with dt_free_align() */
float *dt_geometry_map_encode(const dt_geometry_map_t *map,
                              float *log_near,
                              float *log_far);
dt_geometry_map_t *dt_geometry_map_decode(const float *const plane,
                                          const int width,
                                          const int plane_height,
                                          const float log_near,
                                          const float log_far);

/** where point is seen, relative to the size of the map. FALSE when it is not in
    front of the camera */
gboolean dt_geometry_project(const float ray[6],
                             const float point[3],
                             float *u,
                             float *v);

/** the point and normal of the surface nearest to (u, v), a position relative
    to the size of the map. ray is that of dt_ai_geometry_t. FALSE when the
    map has no surface at all */
gboolean dt_geometry_map_surface(const dt_geometry_map_t *map,
                                 const float ray[6],
                                 const float u,
                                 const float v,
                                 float point[3],
                                 float normal[3]);

typedef enum dt_geometry_light_type_t
{
  DT_GEOMETRY_LIGHT_POINT,       // from position to all sides
  DT_GEOMETRY_LIGHT_SPOT,        // from position, in a cone around target
  DT_GEOMETRY_LIGHT_DIRECTIONAL, // parallel, along position to target
  DT_GEOMETRY_LIGHT_AMBIENT,     // the same everywhere
} dt_geometry_light_type_t;

/* vectors are in the space of the map: x right, y up, z towards the viewer,
   the camera in the origin and the median depth 1 */
typedef struct dt_geometry_light_t
{
  dt_geometry_light_type_t type;
  float color[3];    // linear, times the intensity
  float position[3];
  float target[3];
  float falloff;     // of 1 / (1 + falloff * distance^2), point and spot only
  float inner;       // half angles of the cone in degrees: full light inside
  float outer;       // of inner, none outside of outer
  float wrap;        // 0 is Lambert, 1 lights up to the far side
  float softness;    // of the edges of shadows, 0 to 1
} dt_geometry_light_t;

/* what lights do to an image: pixel * gain + specular, 4 floats per pixel of
   the map each. where there is no surface the gain is 1 and specular 0.
   immutable once built and shared by reference */
typedef struct dt_geometry_shading_t
{
  int width, height;
  float *gain;
  float *specular;
} dt_geometry_shading_t;

/** how much of the light gets past what is in its way, 0 to 1 per pixel of map.
    only what the camera sees casts shadows, thickness is how far that reaches
    behind the visible surface. color, falloff, cone and wrap do not matter.
    free with dt_free_align(). NULL when out of memory */
float *dt_geometry_visibility(const dt_geometry_map_t *map,
                              const float ray[6],
                              const dt_geometry_light_t *light,
                              const float thickness);

/** light the surfaces of map. visibility has the result of
    dt_geometry_visibility() for each light, or NULL for no shadows. original is
    how much of the light in the photo stays, specular the strength of
    highlights, and exposure a factor for the result. NULL when out of memory */
dt_geometry_shading_t *dt_geometry_shade(const dt_geometry_map_t *map,
                                         const float ray[6],
                                         const dt_geometry_light_t *lights,
                                         const float *const *visibility,
                                         const int count,
                                         const float original,
                                         const float specular,
                                         const float exposure);
dt_geometry_shading_t *dt_geometry_shading_ref(dt_geometry_shading_t *shading);
void dt_geometry_shading_unref(dt_geometry_shading_t *shading);

G_END_DECLS

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
