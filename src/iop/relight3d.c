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

#ifdef HAVE_CONFIG_H
#include "config.h"
#endif

#include "bauhaus/bauhaus.h"
#include "common/colorspaces_inline_conversions.h"
#include "common/dtdata.h"
#include "common/geometry_map.h"
#include "common/imagebuf.h"
#include "common/iop_profile.h"
#include "common/math.h"
#include "common/opencl.h"
#include "control/control.h"
#include "control/jobs.h"
#include "develop/develop.h"
#include "develop/imageop.h"
#include "develop/imageop_gui.h"
#include "develop/masks.h"
#include "develop/tiling.h"
#include "gui/accelerators.h"
#include "gui/draw.h"
#include "gui/gtk.h"
#include "iop/iop_api.h"
#include "views/view.h"
#ifdef HAVE_AI
#include "common/ai/geometry.h"
#endif

#include <gtk/gtk.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

DT_MODULE_INTROSPECTION(1, dt_iop_relight3d_params_t)

#define RELIGHT3D_LIGHTS 8

typedef enum dt_iop_relight3d_type_t
{
  DT_RELIGHT3D_NONE = 0,        // $DESCRIPTION: "none"
  DT_RELIGHT3D_POINT = 1,       // $DESCRIPTION: "point"
  DT_RELIGHT3D_SPOT = 2,        // $DESCRIPTION: "spot"
  DT_RELIGHT3D_DIRECTIONAL = 3, // $DESCRIPTION: "directional"
  DT_RELIGHT3D_AMBIENT = 4,     // $DESCRIPTION: "ambient"
} dt_iop_relight3d_type_t;

typedef struct dt_iop_relight3d_params_t
{
  // the geometry: an entry of the image's .dtdata sidecar, and what
  // dt_ai_geometry_t says about it. no entry until the image is analyzed
  char entry[DT_DTDATA_ENTRY_LEN];
  char entry_producer[DT_DTDATA_PRODUCER_LEN];
  int entry_width;
  int entry_height;
  float log_near;                      // $DEFAULT: 0.0
  float log_far;                       // $DEFAULT: 0.0
  float ray[6];                        // $DEFAULT: 0.0

  float original;                      // $MIN: 0.0 $MAX: 1.0 $DEFAULT: 1.0 $DESCRIPTION: "original light"
  float specular;                      // $MIN: 0.0 $MAX: 1.0 $DEFAULT: 0.15 $DESCRIPTION: "specular"
  float exposure;                      // $MIN: -3.0 $MAX: 3.0 $DEFAULT: 0.0 $DESCRIPTION: "exposure"
  float thickness;                     // $MIN: 0.1 $MAX: 3.0 $DEFAULT: 0.6 $DESCRIPTION: "shadow thickness"

  // the lights, one array of 4-byte elements per property: _copy_light()
  // relies on that and on nothing else following. the slots in use come
  // first. vectors are in the space of dt_geometry_map_t, anchors relative
  // to the size of the pipe input
  dt_iop_relight3d_type_t type[RELIGHT3D_LIGHTS]; // $DEFAULT: DT_RELIGHT3D_NONE $DESCRIPTION: "type"
  gboolean enabled[RELIGHT3D_LIGHTS];  // $DEFAULT: TRUE $DESCRIPTION: "enabled"
  // linear, with Rec709 primaries
  float red[RELIGHT3D_LIGHTS];         // $MIN: 0.0 $MAX: 1.0 $DEFAULT: 1.0 $DESCRIPTION: "red"
  float green[RELIGHT3D_LIGHTS];       // $MIN: 0.0 $MAX: 1.0 $DEFAULT: 1.0 $DESCRIPTION: "green"
  float blue[RELIGHT3D_LIGHTS];        // $MIN: 0.0 $MAX: 1.0 $DEFAULT: 1.0 $DESCRIPTION: "blue"
  float intensity[RELIGHT3D_LIGHTS];   // $MIN: 0.0 $MAX: 20.0 $DEFAULT: 3.0 $DESCRIPTION: "intensity"
  float falloff[RELIGHT3D_LIGHTS];     // $MIN: 0.0 $MAX: 10.0 $DEFAULT: 0.5 $DESCRIPTION: "falloff"
  float inner[RELIGHT3D_LIGHTS];       // $MIN: 0.0 $MAX: 80.0 $DEFAULT: 15.0 $DESCRIPTION: "inner cone"
  float outer[RELIGHT3D_LIGHTS];       // $MIN: 1.0 $MAX: 85.0 $DEFAULT: 30.0 $DESCRIPTION: "outer cone"
  float wrap[RELIGHT3D_LIGHTS];        // $MIN: 0.0 $MAX: 1.0 $DEFAULT: 0.0 $DESCRIPTION: "wrap"
  gboolean shadows[RELIGHT3D_LIGHTS];  // $DEFAULT: TRUE $DESCRIPTION: "shadows"
  float softness[RELIGHT3D_LIGHTS];    // $MIN: 0.0 $MAX: 1.0 $DEFAULT: 0.15 $DESCRIPTION: "shadow softness"
  float offset[RELIGHT3D_LIGHTS];      // $MIN: 0.0 $MAX: 3.0 $DEFAULT: 0.3 $DESCRIPTION: "distance from surface"
  float anchor_x[RELIGHT3D_LIGHTS];    // $DEFAULT: 0.5
  float anchor_y[RELIGHT3D_LIGHTS];    // $DEFAULT: 0.5
  float aim_x[RELIGHT3D_LIGHTS];       // $DEFAULT: 0.5
  float aim_y[RELIGHT3D_LIGHTS];       // $DEFAULT: 0.5
  float position_x[RELIGHT3D_LIGHTS];  // $MIN: -100.0 $MAX: 100.0 $DEFAULT: 0.0 $DESCRIPTION: "horizontal position"
  float position_y[RELIGHT3D_LIGHTS];  // $MIN: -100.0 $MAX: 100.0 $DEFAULT: 0.0 $DESCRIPTION: "vertical position"
  float position_z[RELIGHT3D_LIGHTS];  // $MIN: -100.0 $MAX: 100.0 $DEFAULT: 0.0 $DESCRIPTION: "position in depth"
  float target_x[RELIGHT3D_LIGHTS];    // $DEFAULT: 0.0
  float target_y[RELIGHT3D_LIGHTS];    // $DEFAULT: 0.0
  float target_z[RELIGHT3D_LIGHTS];    // $DEFAULT: -1.0
} dt_iop_relight3d_params_t;

typedef dt_iop_relight3d_params_t dt_iop_relight3d_data_t;

typedef enum _view_t
{
  VIEW_NONE = 0,
  VIEW_NORMALS,
  VIEW_DEPTH,
  VIEW_VALID,
} _view_t;

// what of a light can be dragged on the image
typedef enum _handle_t
{
  HANDLE_NONE,
  HANDLE_LIGHT, // the surface the light was placed at
  HANDLE_AIM,   // the surface a spot or directional light points at
} _handle_t;

typedef struct dt_iop_relight3d_gui_data_t
{
  GtkWidget *info;
  GtkWidget *analyze;
  GtkWidget *view_mode;
  _view_t view;   // also read by the pipes, under the gui lock

  int current;    // the selected light
  // the selected light is copied to slot 0 of this for its controls, as a
  // bauhaus widget cannot change the field it edits
  dt_iop_relight3d_params_t light;
  GtkWidget *add, *remove, *list;
  GtkWidget *controls;
  GtkWidget *place, *aim;
  GtkWidget *type, *color, *falloff, *inner, *outer, *wrap, *offset;
  GtkWidget *shadows, *softness;
  GtkWidget *position[3];

  gboolean present;    // there is geometry to place lights on
  _handle_t handle;    // under the pointer, or being dragged
  int handle_light;
  gboolean dragging;
  float grab_x, grab_y; // from the pointer to the center of the handle
} dt_iop_relight3d_gui_data_t;

typedef struct dt_iop_relight3d_global_data_t
{
  int kernel_apply;
} dt_iop_relight3d_global_data_t;

// the decoded geometry and how it is lit, shared by all pipes of this instance
typedef struct _shadow_t
{
  dt_hash_t hash;
  float *visibility; // of dt_geometry_visibility(), NULL when unused
} _shadow_t;

typedef struct _cache_t
{
  dt_pthread_mutex_t lock; // of the map, never held for long: the gui takes it too
  dt_hash_t hash;
  dt_geometry_map_t *map; // NULL with a valid hash: reading it failed
  guint generation;       // of the sidecars when it failed
  dt_pthread_mutex_t shading_lock; // of what follows, held while the pipes compute
  dt_hash_t shading_hash;
  dt_geometry_shading_t *shading;
  // the slowest part, kept per light so that a change to one of them, or to a
  // color, does not cast the shadows of all of them again
  _shadow_t shadows[RELIGHT3D_LIGHTS];
} _cache_t;

const char *name()
{
  return _("relight");
}

const char *aliases()
{
  return _("light|lamp|depth|normals|3d");
}

const char **description(dt_iop_module_t *self)
{
  return dt_iop_set_description(self,
      _("light the scene again, using its estimated depth and surfaces"),
      _("creative"),
      _("linear, RGB, scene-referred"),
      _("linear, RGB"),
      _("linear, RGB, scene-referred"));
}

int default_group()
{
  return IOP_GROUP_EFFECT | IOP_GROUP_EFFECTS;
}

int flags()
{
  // the geometry is that of one photo, so copying it to another is useless
  return IOP_FLAGS_ONE_INSTANCE | IOP_FLAGS_UNSAFE_COPY | IOP_FLAGS_ALLOW_TILING
         | IOP_FLAGS_SUPPORTS_BLENDING;
}

dt_iop_colorspace_type_t default_colorspace(dt_iop_module_t *self,
                                            dt_dev_pixelpipe_t *pipe,
                                            dt_dev_pixelpipe_iop_t *piece)
{
  return IOP_CS_RGB;
}

static dt_hash_t _map_hash(const dt_iop_relight3d_params_t *p, const dt_imgid_t imgid)
{
  dt_hash_t hash = dt_hash(DT_INITHASH, p->entry, sizeof(p->entry));
  hash = dt_hash(hash, &p->log_near, sizeof(p->log_near));
  hash = dt_hash(hash, &p->log_far, sizeof(p->log_far));
  return dt_hash(hash, &imgid, sizeof(imgid));
}

// the geometry p refers to for an image, NULL if it is missing. the caller
// owns a reference
static dt_geometry_map_t *_get_map(dt_iop_module_t *self,
                                   const dt_iop_relight3d_params_t *p,
                                   const dt_imgid_t imgid)
{
  if(!p->entry[0]) return NULL;

  const dt_hash_t hash = _map_hash(p, imgid);
  _cache_t *cache = self->data;
  dt_pthread_mutex_lock(&cache->lock);
  const guint generation = dt_dtdata_generation();
  if(cache->hash != hash || (!cache->map && cache->generation != generation))
  {
    dt_geometry_map_unref(cache->map);
    dt_dtdata_ref_t ref = { .kind = DT_DTDATA_KIND_DEPTH, .bpc = 16,
                            .width = p->entry_width, .height = p->entry_height };
    memcpy(ref.entry, p->entry, sizeof(ref.entry));
    int width = 0, height = 0;
    float *plane = dt_dtdata_read_gray(imgid, &ref, &width, &height);
    cache->map = dt_geometry_map_decode(plane, width, height, p->log_near, p->log_far);
    dt_free_align(plane);
    cache->hash = hash;
    cache->generation = generation;
  }
  dt_geometry_map_t *map = dt_geometry_map_ref(cache->map);
  dt_pthread_mutex_unlock(&cache->lock);
  return map;
}

// the lights that are on, in the color space of the pipe
static int _get_lights(dt_iop_module_t *self,
                       const dt_dev_pixelpipe_iop_t *piece,
                       dt_geometry_light_t lights[RELIGHT3D_LIGHTS],
                       gboolean shadows[RELIGHT3D_LIGHTS])
{
  const dt_iop_relight3d_data_t *d = piece->data;
  const dt_iop_order_iccprofile_info_t *const profile =
    dt_ioppr_get_pipe_current_profile_info(self, piece->pipe);

  int count = 0;
  for(int i = 0; i < RELIGHT3D_LIGHTS; i++)
  {
    if(d->type[i] == DT_RELIGHT3D_NONE || !d->enabled[i] || d->intensity[i] <= 0.0f)
      continue;
    dt_aligned_pixel_t color = { d->red[i], d->green[i], d->blue[i], 0.0f };
    if(profile)
    {
      dt_aligned_pixel_t XYZ;
      dt_Rec709_to_XYZ_D50(color, XYZ);
      dt_apply_transposed_color_matrix(XYZ, profile->matrix_out_transposed, color);
    }
    // a light cannot take light away, whatever the gamut
    dt_geometry_light_t *light = &lights[count++];
    light->type = d->type[i] == DT_RELIGHT3D_SPOT        ? DT_GEOMETRY_LIGHT_SPOT
                : d->type[i] == DT_RELIGHT3D_DIRECTIONAL ? DT_GEOMETRY_LIGHT_DIRECTIONAL
                : d->type[i] == DT_RELIGHT3D_AMBIENT     ? DT_GEOMETRY_LIGHT_AMBIENT
                                                         : DT_GEOMETRY_LIGHT_POINT;
    for(int c = 0; c < 3; c++)
      light->color[c] = d->intensity[i] * MAX(color[c], 0.0f);
    light->position[0] = d->position_x[i];
    light->position[1] = d->position_y[i];
    light->position[2] = d->position_z[i];
    light->target[0] = d->target_x[i];
    light->target[1] = d->target_y[i];
    light->target[2] = d->target_z[i];
    light->falloff = d->falloff[i];
    light->inner = d->inner[i];
    light->outer = d->outer[i];
    light->wrap = d->wrap[i];
    shadows[count - 1] = d->shadows[i] && light->type != DT_GEOMETRY_LIGHT_AMBIENT;
    light->softness = d->softness[i];
  }
  return count;
}

// what the lights do to the photo, NULL when that is nothing. the caller owns
// a reference
// the visibility of each light with shadows, from the cache where nothing
// that matters to it changed. call with the lock held
static gboolean _cast_shadows(_cache_t *cache,
                              const dt_geometry_map_t *map,
                              const dt_iop_relight3d_data_t *d,
                              const dt_geometry_light_t *lights,
                              const gboolean *shadows,
                              const int count,
                              const dt_hash_t scene,
                              const float *visibility[RELIGHT3D_LIGHTS])
{
  _shadow_t old[RELIGHT3D_LIGHTS];
  memcpy(old, cache->shadows, sizeof(old));
  memset(cache->shadows, 0, sizeof(cache->shadows));

  // first take over what is still right, as the lights may have moved up
  dt_hash_t hash[RELIGHT3D_LIGHTS];
  for(int i = 0; i < count; i++)
  {
    if(!shadows[i]) continue;
    const dt_geometry_light_t *light = &lights[i];
    hash[i] = dt_hash(scene, &light->type, sizeof(light->type));
    hash[i] = dt_hash(hash[i], light->position, sizeof(light->position));
    hash[i] = dt_hash(hash[i], light->target, sizeof(light->target));
    hash[i] = dt_hash(hash[i], &light->softness, sizeof(light->softness));
    for(int n = 0; n < RELIGHT3D_LIGHTS && !cache->shadows[i].visibility; n++)
      if(old[n].visibility && old[n].hash == hash[i])
      {
        cache->shadows[i] = old[n];
        old[n].visibility = NULL;
      }
  }
  for(int n = 0; n < RELIGHT3D_LIGHTS; n++) dt_free_align(old[n].visibility);

  for(int i = 0; i < count; i++)
  {
    if(!shadows[i]) continue;
    if(!cache->shadows[i].visibility)
    {
      cache->shadows[i].hash = hash[i];
      cache->shadows[i].visibility =
        dt_geometry_visibility(map, d->ray, &lights[i], d->thickness);
      if(!cache->shadows[i].visibility) return FALSE;
    }
    visibility[i] = cache->shadows[i].visibility;
  }
  return TRUE;
}

static dt_geometry_shading_t *_get_shading(dt_iop_module_t *self,
                                           const dt_dev_pixelpipe_iop_t *piece)
{
  const dt_iop_relight3d_data_t *d = piece->data;
  dt_geometry_light_t lights[RELIGHT3D_LIGHTS];
  gboolean shadows[RELIGHT3D_LIGHTS];
  const int count = _get_lights(self, piece, lights, shadows);
  if(count == 0 && d->original == 1.0f && d->exposure == 0.0f) return NULL;

  const dt_imgid_t imgid = piece->pipe->image.id;
  dt_geometry_map_t *map = _get_map(self, d, imgid);
  if(!map) return NULL;

  dt_hash_t hash = _map_hash(d, imgid);
  hash = dt_hash(hash, d->ray, sizeof(d->ray));
  const dt_hash_t shadows_hash = dt_hash(hash, &d->thickness, sizeof(d->thickness));
  hash = dt_hash(shadows_hash, shadows, count * sizeof(shadows[0]));
  hash = dt_hash(hash, &d->original, sizeof(d->original));
  hash = dt_hash(hash, &d->specular, sizeof(d->specular));
  hash = dt_hash(hash, &d->exposure, sizeof(d->exposure));
  hash = dt_hash(hash, lights, count * sizeof(lights[0]));

  _cache_t *cache = self->data;
  dt_pthread_mutex_lock(&cache->shading_lock);
  if(!cache->shading || cache->shading_hash != hash)
  {
    dt_geometry_shading_unref(cache->shading);
    cache->shading = NULL;
    const float *visibility[RELIGHT3D_LIGHTS] = { NULL };
    if(_cast_shadows(cache, map, d, lights, shadows, count, shadows_hash, visibility))
      cache->shading = dt_geometry_shade(map, d->ray, lights, visibility, count,
                                         d->original, d->specular, exp2f(d->exposure));
    cache->shading_hash = hash;
  }
  dt_geometry_shading_t *shading = dt_geometry_shading_ref(cache->shading);
  dt_pthread_mutex_unlock(&cache->shading_lock);
  dt_geometry_map_unref(map);
  return shading;
}

// where the pixels of roi sit in a map of the pipe input, in its pixels: two
// floats per point of a grid with cells of *step pixels, *gw points wide.
// map pixel x lies at x / width, as pixels do all over the pipe
static float *_input_grid(dt_iop_module_t *self,
                          const dt_dev_pixelpipe_iop_t *piece,
                          const dt_iop_roi_t *roi,
                          const int map_width,
                          const int map_height,
                          int *step,
                          int *gw,
                          int *gh)
{
  const float iscale = 1.0f / roi->scale;
  const int grid = CLAMP((10.0f * roi->scale + 2.0f) / 3.0f, 1, 4);
  const int w = (roi->width + grid - 1) / grid + 1;
  const int h = (roi->height + grid - 1) / grid + 1;
  float *points = dt_alloc_align_float((size_t)2 * w * h);
  if(!points) return NULL;

  DT_OMP_FOR(collapse(2))
  for(int j = 0; j < h; j++)
    for(int i = 0; i < w; i++)
    {
      const size_t k = 2 * ((size_t)j * w + i);
      points[k] = (grid * i + roi->x) * iscale;
      points[k + 1] = (grid * j + roi->y) * iscale;
    }

  if(!dt_dev_distort_backtransform_plus(self->dev, piece->pipe, self->iop_order,
                                        DT_DEV_TRANSFORM_DIR_BACK_INCL,
                                        points, (size_t)w * h))
  {
    dt_free_align(points);
    return NULL;
  }

  const float iw = (float)map_width / piece->pipe->iwidth;
  const float ih = (float)map_height / piece->pipe->iheight;
  DT_OMP_FOR()
  for(size_t k = 0; k < (size_t)w * h; k++)
  {
    points[2 * k] *= iw;
    points[2 * k + 1] *= ih;
  }
  *step = grid;
  *gw = w;
  *gh = h;
  return points;
}

// the four map pixels around pixel (i, j) of the roi and their weights. FALSE
// when it lies outside of the map
static inline gboolean _map_pixels(const float *const points,
                                   const int step,
                                   const int gw,
                                   const int i,
                                   const int j,
                                   const int mw,
                                   const int mh,
                                   size_t index[4],
                                   dt_aligned_pixel_t weight)
{
  const float *const cell = points + 2 * ((size_t)(j / step) * gw + i / step);
  const float fx = (float)(i % step) / step, fy = (float)(j % step) / step;
  float at[2];
  for(int c = 0; c < 2; c++)
    at[c] = (1.0f - fy) * ((1.0f - fx) * cell[c] + fx * cell[2 + c])
            + fy * ((1.0f - fx) * cell[2 * gw + c] + fx * cell[2 * gw + 2 + c]);
  if(!(at[0] > -1.0f && at[1] > -1.0f && at[0] < mw && at[1] < mh)) return FALSE;

  const int x0 = floorf(at[0]), y0 = floorf(at[1]);
  const float wx = at[0] - x0, wy = at[1] - y0;
  for(int n = 0; n < 4; n++)
  {
    index[n] = (size_t)CLAMP(y0 + (n >> 1), 0, mh - 1) * mw
               + CLAMP(x0 + (n & 1), 0, mw - 1);
    weight[n] = ((n & 1) ? wx : 1.0f - wx) * ((n >> 1) ? wy : 1.0f - wy);
  }
  return TRUE;
}

// one pixel of the map as a color, alpha is 1 where there is a surface
static inline void _view_color(const dt_geometry_map_t *map,
                               const size_t k,
                               const _view_t view,
                               const float log_near,
                               const float log_far,
                               dt_aligned_pixel_t color)
{
  const float z = map->depth[k];
  const float valid = z > 0.0f ? 1.0f : 0.0f;
  for_each_channel(c) color[c] = valid;
  if(z <= 0.0f || view == VIEW_VALID) return;

  if(view == VIEW_NORMALS)
    for(int c = 0; c < 3; c++) color[c] = 0.5f * map->normal[3 * k + c] + 0.5f;
  else
  {
    // near is bright. the last bit of darkness is kept for no surface
    const float t = (logf(z) - log_near) / MAX(log_far - log_near, 1e-6f);
    for_three_channels(c) color[c] = 1.0f - 0.95f * CLIP(t);
  }
  // the result is linear and gets encoded for the display later on
  for_three_channels(c) color[c] = powf(color[c], 2.2f);
}

static void _draw_view(dt_iop_module_t *self,
                       dt_dev_pixelpipe_iop_t *piece,
                       const _view_t view,
                       float *const restrict out,
                       const dt_iop_roi_t *const roi)
{
  const dt_iop_relight3d_data_t *d = piece->data;
  dt_iop_image_fill(out, 0.0f, roi->width, roi->height, 4);

  int step = 1, gw = 0, gh = 0;
  dt_geometry_map_t *map = _get_map(self, d, piece->pipe->image.id);
  float *points = map
    ? _input_grid(self, piece, roi, map->width, map->height, &step, &gw, &gh)
    : NULL;
  if(points)
  {
    DT_OMP_FOR()
    for(int j = 0; j < roi->height; j++)
      for(int i = 0; i < roi->width; i++)
      {
        size_t index[4];
        dt_aligned_pixel_t weight;
        if(!_map_pixels(points, step, gw, i, j, map->width, map->height, index, weight))
          continue;
        float *const pixel = out + 4 * ((size_t)j * roi->width + i);
        for(int n = 0; n < 4; n++)
        {
          dt_aligned_pixel_t color;
          _view_color(map, index[n], view, d->log_near, d->log_far, color);
          for_each_channel(c) pixel[c] += weight[n] * color[c];
        }
      }
  }
  dt_free_align(points);
  dt_geometry_map_unref(map);
}

// the same as relight3d_apply() in data/kernels/relight3d.cl
static gboolean _apply_shading(dt_iop_module_t *self,
                               const dt_dev_pixelpipe_iop_t *piece,
                               const dt_geometry_shading_t *shading,
                               const float *const restrict in,
                               float *const restrict out,
                               const dt_iop_roi_t *const roi)
{
  int step = 1, gw = 0, gh = 0;
  float *points = _input_grid(self, piece, roi, shading->width, shading->height,
                              &step, &gw, &gh);
  if(!points) return FALSE;

  DT_OMP_FOR()
  for(int j = 0; j < roi->height; j++)
    for(int i = 0; i < roi->width; i++)
    {
      const size_t k = 4 * ((size_t)j * roi->width + i);
      dt_aligned_pixel_t gain = { 1.0f, 1.0f, 1.0f, 1.0f };
      dt_aligned_pixel_t specular = { 0.0f };
      size_t index[4];
      dt_aligned_pixel_t weight;
      if(_map_pixels(points, step, gw, i, j, shading->width, shading->height,
                     index, weight))
        for_each_channel(c)
        {
          gain[c] = 0.0f;
          for(int n = 0; n < 4; n++)
          {
            gain[c] += weight[n] * shading->gain[4 * index[n] + c];
            specular[c] += weight[n] * shading->specular[4 * index[n] + c];
          }
        }
      for_three_channels(c) out[k + c] = in[k + c] * gain[c] + specular[c];
      out[k + 3] = in[k + 3];
    }
  dt_free_align(points);
  return TRUE;
}

static _view_t _active_view(dt_iop_module_t *self, const dt_dev_pixelpipe_iop_t *piece)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(!g || !self->dev->gui_attached
     || !dt_pipe_is_full(piece->pipe) || !dt_iop_has_focus(self))
    return VIEW_NONE;
  dt_iop_gui_enter_critical_section(self);
  const _view_t view = g->view;
  dt_iop_gui_leave_critical_section(self);
  return view;
}

void process(dt_iop_module_t *self,
             dt_dev_pixelpipe_iop_t *piece,
             const void *const ivoid,
             void *const ovoid,
             const dt_iop_roi_t *const roi_in,
             const dt_iop_roi_t *const roi_out)
{
  const _view_t view = _active_view(self, piece);
  if(view == VIEW_NONE)
  {
    dt_geometry_shading_t *shading = _get_shading(self, piece);
    if(!shading || !_apply_shading(self, piece, shading, ivoid, ovoid, roi_out))
      dt_iop_image_copy_by_size(ovoid, ivoid, roi_out->width, roi_out->height, 4);
    dt_geometry_shading_unref(shading);
    return;
  }
  piece->pipe->mask_display = DT_DEV_PIXELPIPE_DISPLAY_PASSTHRU;
  _draw_view(self, piece, view, ovoid, roi_out);
}

#ifdef HAVE_OPENCL
int process_cl(dt_iop_module_t *self,
               dt_dev_pixelpipe_iop_t *piece,
               cl_mem dev_in,
               cl_mem dev_out,
               const dt_iop_roi_t *const roi_in,
               const dt_iop_roi_t *const roi_out)
{
  // the views are drawn by process()
  if(_active_view(self, piece) != VIEW_NONE) return DT_OPENCL_PROCESS_CL;

  const int devid = piece->pipe->devid;
  const int width = roi_out->width;
  const int height = roi_out->height;
  dt_geometry_shading_t *shading = _get_shading(self, piece);
  if(!shading)
  {
    const size_t region[2] = { width, height };
    return dt_opencl_enqueue_copy_image(devid, dev_in, dev_out,
                                        CLIMG_ORIGIN, CLIMG_ORIGIN, region);
  }

  const dt_iop_relight3d_global_data_t *gd = self->global_data;
  int step = 1, gw = 0, gh = 0;
  float *points = _input_grid(self, piece, roi_out, shading->width, shading->height,
                              &step, &gw, &gh);
  const size_t map_size = sizeof(float) * 4 * shading->width * shading->height;
  const size_t grid_size = sizeof(float) * 2 * gw * gh;

  cl_int err = CL_MEM_OBJECT_ALLOCATION_FAILURE;
  cl_mem grid = points ? dt_opencl_alloc_device_buffer(devid, grid_size) : NULL;
  cl_mem gain = points ? dt_opencl_alloc_device_buffer(devid, map_size) : NULL;
  cl_mem specular = points ? dt_opencl_alloc_device_buffer(devid, map_size) : NULL;
  if(!grid || !gain || !specular) goto cleanup;

  err = dt_opencl_write_buffer_to_device(devid, points, grid, 0, grid_size, CL_TRUE);
  if(err != CL_SUCCESS) goto cleanup;
  err = dt_opencl_write_buffer_to_device(devid, shading->gain, gain, 0, map_size, CL_TRUE);
  if(err != CL_SUCCESS) goto cleanup;
  err = dt_opencl_write_buffer_to_device(devid, shading->specular, specular, 0, map_size,
                                         CL_TRUE);
  if(err != CL_SUCCESS) goto cleanup;

  err = dt_opencl_enqueue_kernel_2d_args(devid, gd->kernel_apply, width, height,
                                         CLARG(dev_in), CLARG(dev_out),
                                         CLARG(width), CLARG(height),
                                         CLARG(grid), CLARG(step), CLARG(gw),
                                         CLARG(gain), CLARG(specular),
                                         CLARG(shading->width), CLARG(shading->height));

cleanup:
  dt_opencl_release_mem_object(grid);
  dt_opencl_release_mem_object(gain);
  dt_opencl_release_mem_object(specular);
  dt_free_align(points);
  dt_geometry_shading_unref(shading);
  return err;
}
#endif

void tiling_callback(dt_iop_module_t *self,
                     dt_dev_pixelpipe_iop_t *piece,
                     const dt_iop_roi_t *roi_in,
                     const dt_iop_roi_t *roi_out,
                     dt_develop_tiling_t *tiling)
{
  default_tiling_callback(self, piece, roi_in, roi_out, tiling);
  // the maps of dt_geometry_shading_t cover the whole photo, with up to a float
  // per light for its shadows and two more while they are cast. the grid has up to two
  // floats per pixel
  const dt_iop_relight3d_data_t *d = piece->data;
  tiling->overhead += sizeof(float) * (8 + RELIGHT3D_LIGHTS + 2) * d->entry_width
                      * (d->entry_height / 3);
  tiling->factor += 0.5f;
  tiling->factor_cl += 0.5f;
  // cells of _input_grid() are up to 4 pixels wide: keep them in place
  tiling->align = 4;
}

// lets the sidecar sweep see which entry a stored params blob references
static int _scan_params(const void *params,
                        const size_t size,
                        const int version,
                        char *entry,
                        const size_t len)
{
  if(version != 1 || size != sizeof(dt_iop_relight3d_params_t)) return -1;
  const dt_iop_relight3d_params_t *p = params;
  if(!p->entry[0]) return 0;
  g_strlcpy(entry, p->entry, MIN(len, sizeof(p->entry)));
  return 1;
}

void init_global(dt_iop_module_so_t *self)
{
  dt_dtdata_register_scanner(self->op, 1u << DT_DTDATA_KIND_DEPTH, _scan_params);

  const int program = 54; // relight3d.cl in programs.conf
  dt_iop_relight3d_global_data_t *gd = malloc(sizeof(dt_iop_relight3d_global_data_t));
  self->data = gd;
  gd->kernel_apply = dt_opencl_create_kernel(program, "relight3d_apply");
}

void cleanup_global(dt_iop_module_so_t *self)
{
  const dt_iop_relight3d_global_data_t *gd = self->data;
  dt_opencl_free_kernel(gd->kernel_apply);
  free(self->data);
  self->data = NULL;
}

void init(dt_iop_module_t *self)
{
  dt_iop_default_init(self);
  _cache_t *cache = calloc(1, sizeof(_cache_t));
  dt_pthread_mutex_init(&cache->lock);
  dt_pthread_mutex_init(&cache->shading_lock);
  cache->hash = DT_INVALID_HASH;
  cache->shading_hash = DT_INVALID_HASH;
  self->data = cache;
}

void cleanup(dt_iop_module_t *self)
{
  dt_iop_default_cleanup(self);
  _cache_t *cache = self->data;
  dt_geometry_map_unref(cache->map);
  dt_geometry_shading_unref(cache->shading);
  for(int i = 0; i < RELIGHT3D_LIGHTS; i++) dt_free_align(cache->shadows[i].visibility);
  dt_pthread_mutex_destroy(&cache->lock);
  dt_pthread_mutex_destroy(&cache->shading_lock);
  free(cache);
  self->data = NULL;
}

#ifdef HAVE_AI
// one analysis at a time: each takes gigabytes
static gint _analyzing = 0;
#endif

static int _count_lights(const dt_iop_relight3d_params_t *p)
{
  int count = 0;
  while(count < RELIGHT3D_LIGHTS && p->type[count] != DT_RELIGHT3D_NONE) count++;
  return count;
}

// copy all properties of light src to light dst
static void _copy_light(dt_iop_relight3d_params_t *to,
                        const int dst,
                        const dt_iop_relight3d_params_t *from,
                        const int src)
{
  const size_t start = offsetof(dt_iop_relight3d_params_t, type);
  const size_t array = RELIGHT3D_LIGHTS * sizeof(float);
  for(size_t at = start; at < sizeof(dt_iop_relight3d_params_t); at += array)
    memcpy((char *)to + at + dst * sizeof(float),
           (const char *)from + at + src * sizeof(float), sizeof(float));
}

static void _update_info(dt_iop_module_t *self)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  const dt_iop_relight3d_params_t *p = self->params;

  gboolean present = FALSE;
  if(p->entry[0])
  {
    GList *entries = dt_dtdata_list_entries(self->dev->image_storage.id);
    present = g_list_find_custom(entries, p->entry, (GCompareFunc)g_strcmp0) != NULL;
    g_list_free_full(entries, g_free);
  }

  gchar *text = NULL;
#ifdef HAVE_AI
  const gboolean busy = g_atomic_int_get(&_analyzing);
  gtk_widget_set_sensitive(g->analyze, !busy && dt_dtdata_enabled());
  if(busy) text = g_strdup(_("analyzing..."));
#endif
  if(!text)
    text = present ? g_strdup_printf(_("geometry: %d x %d"),
                                     p->entry_width, p->entry_height / 3)
         : p->entry[0] ? g_strdup(_("geometry: missing from sidecar"))
                       : g_strdup(_("geometry: not analyzed"));
  gtk_label_set_text(GTK_LABEL(g->info), text);
  g_free(text);

  g->present = present;
  gtk_widget_set_sensitive(g->add, present && _count_lights(p) < RELIGHT3D_LIGHTS);
  gtk_widget_set_sensitive(g->place, present);
  gtk_widget_set_sensitive(g->aim, present);
}

static const char *_type_name(const dt_iop_relight3d_type_t type)
{
  switch(type)
  {
    case DT_RELIGHT3D_SPOT: return _("spot");
    case DT_RELIGHT3D_DIRECTIONAL: return _("directional");
    case DT_RELIGHT3D_AMBIENT: return _("ambient");
    default: return _("point");
  }
}

// the color of light i, encoded as widgets and cairo want it
static GdkRGBA _display_color(const dt_iop_relight3d_params_t *p, const int i)
{
  const dt_aligned_pixel_t linear = { p->red[i], p->green[i], p->blue[i], 0.0f };
  dt_aligned_pixel_t XYZ, sRGB;
  dt_Rec709_to_XYZ_D50(linear, XYZ);
  dt_XYZ_to_sRGB(XYZ, sRGB);
  return (GdkRGBA){ CLIP(sRGB[0]), CLIP(sRGB[1]), CLIP(sRGB[2]), 1.0 };
}

// show the list of lights and the selected one
static void _update_lights(dt_iop_module_t *self)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  const dt_iop_relight3d_params_t *p = self->params;
  const int count = _count_lights(p);
  g->current = CLAMP(g->current, 0, MAX(count - 1, 0));
  const int i = g->current;

  DT_ENTER_GUI_UPDATE();

  dt_bauhaus_combobox_clear(g->list);
  for(int n = 0; n < count; n++)
  {
    gchar *text = g_strdup_printf("%d: %s", n + 1, _type_name(p->type[n]));
    dt_bauhaus_combobox_add(g->list, text);
    g_free(text);
  }
  if(count) dt_bauhaus_combobox_set(g->list, i);

  _copy_light(&g->light, 0, p, i);
  if(!count) g->light.type[0] = DT_RELIGHT3D_POINT;
  dt_bauhaus_update_from_field(self, NULL, NULL, NULL);

  const GdkRGBA color = _display_color(p, i);
  gtk_color_chooser_set_rgba(GTK_COLOR_CHOOSER(g->color), &color);

  const dt_iop_relight3d_type_t type = g->light.type[0];
  const gboolean ambient = type == DT_RELIGHT3D_AMBIENT;
  const gboolean directional = type == DT_RELIGHT3D_DIRECTIONAL;
  const gboolean spot = type == DT_RELIGHT3D_SPOT;
  gtk_widget_set_visible(g->place, !ambient);
  gtk_widget_set_visible(g->aim, spot || directional);
  gtk_widget_set_visible(g->falloff, !ambient && !directional);
  gtk_widget_set_visible(g->inner, spot);
  gtk_widget_set_visible(g->outer, spot);
  gtk_widget_set_visible(g->wrap, !ambient);
  gtk_widget_set_visible(g->offset, !ambient);
  gtk_widget_set_visible(g->shadows, !ambient);
  gtk_widget_set_visible(g->softness, !ambient && g->light.shadows[0]);
  for(int c = 0; c < 3; c++) gtk_widget_set_visible(g->position[c], !ambient);

  gtk_widget_set_sensitive(g->list, count > 0);
  gtk_widget_set_sensitive(g->remove, count > 0);
  gtk_widget_set_sensitive(g->controls, count > 0);

  DT_LEAVE_GUI_UPDATE();
}

// the surface seen at (u, v) of the pipe input
static gboolean _get_surface(dt_iop_module_t *self,
                             const float u,
                             const float v,
                             float point[3],
                             float normal[3])
{
  const dt_iop_relight3d_params_t *p = self->params;
  dt_geometry_map_t *map = _get_map(self, p, self->dev->image_storage.id);
  const gboolean found = map && dt_geometry_map_surface(map, p->ray, u, v, point, normal);
  dt_geometry_map_unref(map);
  return found;
}

// (x, y) relative to the size of the finished image to the pipe input
static gboolean _image_to_input(dt_iop_module_t *self,
                                const float x,
                                const float y,
                                float *u,
                                float *v)
{
  float width, height, iwidth, iheight;
  dt_masks_get_image_size(&width, &height, &iwidth, &iheight);
  float point[2] = { x * width, y * height };
  if(iwidth <= 0.0f || iheight <= 0.0f
     || !dt_dev_distort_backtransform(self->dev, point, 1))
    return FALSE;
  *u = point[0] / iwidth;
  *v = point[1] / iheight;
  return TRUE;
}

// the other way round, for count pairs of (u, v) in place
static gboolean _input_to_image(dt_iop_module_t *self, float *points, const int count)
{
  float width, height, iwidth, iheight;
  dt_masks_get_image_size(&width, &height, &iwidth, &iheight);
  if(width <= 0.0f || height <= 0.0f || iwidth <= 0.0f || iheight <= 0.0f) return FALSE;
  for(int i = 0; i < count; i++)
  {
    points[2 * i] *= iwidth;
    points[2 * i + 1] *= iheight;
  }
  if(!dt_dev_distort_transform(self->dev, points, count)) return FALSE;
  for(int i = 0; i < count; i++)
  {
    points[2 * i] /= width;
    points[2 * i + 1] /= height;
    // while the pipe is set up the modules may not know their sizes yet
    if(!isfinite(points[2 * i]) || !isfinite(points[2 * i + 1])) return FALSE;
  }
  return TRUE;
}

// hang light i in front of the surface at (u, v)
static gboolean _place_light(dt_iop_module_t *self, const int i, const float u, const float v)
{
  dt_iop_relight3d_params_t *p = self->params;
  float point[3], normal[3];
  if(!_get_surface(self, u, v, point, normal)) return FALSE;
  p->anchor_x[i] = u;
  p->anchor_y[i] = v;
  p->position_x[i] = point[0] + p->offset[i] * normal[0];
  p->position_y[i] = point[1] + p->offset[i] * normal[1];
  p->position_z[i] = point[2] + p->offset[i] * normal[2];
  return TRUE;
}

// point light i to the surface at (u, v)
static gboolean _aim_light(dt_iop_module_t *self, const int i, const float u, const float v)
{
  dt_iop_relight3d_params_t *p = self->params;
  float point[3], normal[3];
  if(!_get_surface(self, u, v, point, normal)) return FALSE;
  p->aim_x[i] = u;
  p->aim_y[i] = v;
  p->target_x[i] = point[0];
  p->target_y[i] = point[1];
  p->target_z[i] = point[2];
  return TRUE;
}

static void _lights_changed(dt_iop_module_t *self)
{
  _update_info(self);
  _update_lights(self);
  dt_dev_add_history_item(self->dev, self, TRUE);
}

static void _add_clicked(GtkWidget *widget, dt_iop_module_t *self)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  dt_iop_relight3d_params_t *p = self->params;
  const int i = _count_lights(p);
  float u, v;
  if(i == RELIGHT3D_LIGHTS || !_image_to_input(self, 0.5f, 0.5f, &u, &v)) return;

  _copy_light(p, i, self->default_params, i);
  if(!_place_light(self, i, u, v) || !_aim_light(self, i, u, v)) return;
  p->type[i] = DT_RELIGHT3D_POINT;
  g->current = i;
  _lights_changed(self);
}

static void _remove_clicked(GtkWidget *widget, dt_iop_module_t *self)
{
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  dt_iop_relight3d_params_t *p = self->params;
  const int count = _count_lights(p);
  if(g->current >= count) return;

  for(int i = g->current; i < count - 1; i++) _copy_light(p, i, p, i + 1);
  _copy_light(p, count - 1, self->default_params, count - 1);
  _lights_changed(self);
}

static void _list_changed(GtkWidget *widget, dt_iop_module_t *self)
{
  DT_GUARD_GUI_UPDATE();
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  g->current = dt_bauhaus_combobox_get(widget);
  _update_lights(self);
  dt_control_queue_redraw_center();
}

static void _color_set(GtkColorButton *widget, dt_iop_module_t *self)
{
  DT_GUARD_GUI_UPDATE();
  dt_iop_relight3d_params_t *p = self->params;
  GdkRGBA c;
  gtk_color_chooser_get_rgba(GTK_COLOR_CHOOSER(widget), &c);
  const dt_aligned_pixel_t sRGB = { c.red, c.green, c.blue, 0.0f };
  dt_aligned_pixel_t linear;
  dt_sRGB_to_linear_sRGB(sRGB, linear);
  const int i = ((dt_iop_relight3d_gui_data_t *)self->gui_data)->current;
  p->red[i] = linear[0];
  p->green[i] = linear[1];
  p->blue[i] = linear[2];
  _update_lights(self);
  dt_dev_add_history_item(self->dev, self, TRUE);
}

// "place light" and "aim light": only one of them waits for a click
static void _pick_toggled(GtkToggleButton *button, dt_iop_module_t *self)
{
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(gtk_toggle_button_get_active(button))
  {
    const gboolean place = GTK_WIDGET(button) == g->place;
    gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(place ? g->aim : g->place), FALSE);
    dt_iop_request_focus(self);
    dt_control_hinter_message(place ? _("click the image to place the light there")
                                    : _("click the image to point the light there"));
  }
  else
    dt_control_hinter_message("");
}

static void _stop_picking(dt_iop_module_t *self)
{
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g->place), FALSE);
  gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g->aim), FALSE);
}

static gboolean _has_place(const dt_iop_relight3d_type_t type)
{
  return type != DT_RELIGHT3D_NONE && type != DT_RELIGHT3D_AMBIENT;
}

static gboolean _has_aim(const dt_iop_relight3d_type_t type)
{
  return type == DT_RELIGHT3D_SPOT || type == DT_RELIGHT3D_DIRECTIONAL;
}

static gboolean _shows_handles(const dt_iop_module_t *self)
{
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  // a mask that is being edited has the pointer
  return g && self->enabled && g->present && !self->dev->form_visible
         && !dt_iop_canvas_not_sensitive(self->dev);
}

static float _handle_radius(const float zoom_scale)
{
  return DT_PIXEL_APPLY_DPI(8.0f) / zoom_scale;
}

// what is at (x, y), relative to the size of the finished image
static _handle_t _find_handle(dt_iop_module_t *self,
                              const float x,
                              const float y,
                              const float zoom_scale,
                              int *light,
                              float *dx,
                              float *dy)
{
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  const dt_iop_relight3d_params_t *p = self->params;
  const int count = _count_lights(p);
  if(!_shows_handles(self) || !count) return HANDLE_NONE;

  float points[4 * RELIGHT3D_LIGHTS];
  for(int i = 0; i < count; i++)
  {
    points[4 * i] = p->anchor_x[i];
    points[4 * i + 1] = p->anchor_y[i];
    points[4 * i + 2] = p->aim_x[i];
    points[4 * i + 3] = p->aim_y[i];
  }
  if(!_input_to_image(self, points, 2 * count)) return HANDLE_NONE;

  float width, height;
  dt_dev_get_preview_size(self->dev, &width, &height);
  float best = sqf(1.5f * _handle_radius(zoom_scale));
  _handle_t found = HANDLE_NONE;
  // the selected light is drawn on top and comes first. of two handles in the
  // same place the one of the light wins
  for(int n = 0; n < count; n++)
  {
    const int i = (g->current + n) % count;
    for(_handle_t handle = HANDLE_LIGHT; handle <= HANDLE_AIM; handle++)
    {
      if(!(handle == HANDLE_LIGHT ? _has_place(p->type[i]) : _has_aim(p->type[i]))) continue;
      const float *const at = points + 4 * i + (handle == HANDLE_AIM ? 2 : 0);
      const float distance = sqf((at[0] - x) * width) + sqf((at[1] - y) * height);
      if(distance >= best) continue;
      best = distance;
      found = handle;
      *light = i;
      *dx = at[0] - x;
      *dy = at[1] - y;
    }
  }
  return found;
}

static void _draw_twice(cairo_t *cr, const float zoom_scale, const double alpha)
{
  cairo_set_line_width(cr, DT_PIXEL_APPLY_DPI(3.0) / zoom_scale);
  dt_draw_set_color_overlay(cr, FALSE, 0.8 * alpha);
  cairo_stroke_preserve(cr);
  cairo_set_line_width(cr, DT_PIXEL_APPLY_DPI(1.5) / zoom_scale);
  dt_draw_set_color_overlay(cr, TRUE, alpha);
  cairo_stroke(cr);
}

static void _draw_light(cairo_t *cr,
                        const dt_iop_relight3d_params_t *p,
                        const int i,
                        const gboolean selected,
                        const _handle_t hovered,
                        const float at[2],
                        const float aim[2],
                        const float *hangs,
                        const float zoom_scale)
{
  const float radius = _handle_radius(zoom_scale);
  const double alpha = (selected ? 1.0 : 0.6) * (p->enabled[i] ? 1.0 : 0.5);
  const double dash = DT_PIXEL_APPLY_DPI(5.0) / zoom_scale;

  if(_has_aim(p->type[i]))
  {
    cairo_set_dash(cr, &dash, 1, 0.0);
    cairo_move_to(cr, at[0], at[1]);
    cairo_line_to(cr, aim[0], aim[1]);
    _draw_twice(cr, zoom_scale, alpha);
    cairo_set_dash(cr, NULL, 0, 0.0);
    cairo_arc(cr, aim[0], aim[1], radius * (hovered == HANDLE_AIM ? 0.9 : 0.6), 0.0, 2.0 * M_PI);
    _draw_twice(cr, zoom_scale, alpha);
  }

  // from the surface to where the light really is
  if(selected && hangs)
  {
    cairo_move_to(cr, at[0], at[1]);
    cairo_line_to(cr, hangs[0], hangs[1]);
    _draw_twice(cr, zoom_scale, alpha);
    cairo_arc(cr, hangs[0], hangs[1], 0.3 * radius, 0.0, 2.0 * M_PI);
    _draw_twice(cr, zoom_scale, alpha);
  }

  const GdkRGBA color = _display_color(p, i);
  cairo_arc(cr, at[0], at[1], radius * (hovered == HANDLE_LIGHT ? 1.25 : 1.0), 0.0, 2.0 * M_PI);
  cairo_set_source_rgba(cr, color.red, color.green, color.blue, alpha);
  cairo_fill_preserve(cr);
  _draw_twice(cr, zoom_scale, alpha);
}

void gui_post_expose(dt_iop_module_t *self,
                     cairo_t *cr,
                     const float width,
                     const float height,
                     const float pointerx,
                     const float pointery,
                     const float zoom_scale)
{
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  const dt_iop_relight3d_params_t *p = self->params;
  const int count = _count_lights(p);
  if(!_shows_handles(self) || !count) return;

  // per light: placed at, aimed at, hangs at
  float points[6 * RELIGHT3D_LIGHTS];
  gboolean visible[RELIGHT3D_LIGHTS];
  for(int i = 0; i < count; i++)
  {
    float *const at = points + 6 * i;
    at[0] = p->anchor_x[i];
    at[1] = p->anchor_y[i];
    at[2] = p->aim_x[i];
    at[3] = p->aim_y[i];
    const float position[3] = { p->position_x[i], p->position_y[i], p->position_z[i] };
    // the distortions are not made for points far outside of the image
    visible[i] = dt_geometry_project(p->ray, position, &at[4], &at[5])
                 && at[4] > -0.5f && at[4] < 1.5f && at[5] > -0.5f && at[5] < 1.5f;
    if(!visible[i]) at[4] = at[5] = 0.5f;
  }
  if(!_input_to_image(self, points, 3 * count)) return;
  for(int n = 0; n < 3 * count; n++)
  {
    points[2 * n] *= width;
    points[2 * n + 1] *= height;
  }

  cairo_set_line_cap(cr, CAIRO_LINE_CAP_ROUND);
  // the selected one last, on top
  for(int n = 1; n <= count; n++)
  {
    const int i = (g->current + n) % count;
    if(!_has_place(p->type[i])) continue;
    const float *const at = points + 6 * i;
    _draw_light(cr, p, i, i == g->current, g->handle_light == i ? g->handle : HANDLE_NONE,
                at, at + 2, visible[i] ? at + 4 : NULL, zoom_scale);
  }
}

gboolean canvas_overlay_active(dt_iop_module_t *self)
{
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  return g && (g->handle != HANDLE_NONE
               || gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g->place))
               || gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g->aim)));
}

int mouse_moved(dt_iop_module_t *self,
                const float pzx,
                const float pzy,
                const double pressure,
                const int which,
                const float zoom_scale)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;

  if(g->dragging)
  {
    float u, v;
    if(_image_to_input(self, pzx + g->grab_x, pzy + g->grab_y, &u, &v)
       && isfinite(u) && isfinite(v))
    {
      u = CLIP(u);
      v = CLIP(v);
      if(g->handle == HANDLE_LIGHT ? _place_light(self, g->handle_light, u, v)
                                   : _aim_light(self, g->handle_light, u, v))
      {
        _update_lights(self);
        dt_dev_add_history_item(self->dev, self, TRUE);
      }
    }
    dt_control_queue_redraw_center();
    return 1;
  }

  // a pressed button pans the image or belongs to someone else
  if(darktable.control->button_down) return 0;

  int light = 0;
  float dx, dy;
  const _handle_t handle = _find_handle(self, pzx, pzy, zoom_scale, &light, &dx, &dy);
  if(handle != g->handle || light != g->handle_light)
  {
    if(handle != HANDLE_NONE) dt_control_change_cursor("move");
    else if(g->handle != HANDLE_NONE) dt_control_change_cursor("default");
    g->handle = handle;
    g->handle_light = light;
    dt_control_queue_redraw_center();
  }
  return 0;
}

int mouse_leave(dt_iop_module_t *self)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(!g->dragging && g->handle != HANDLE_NONE)
  {
    g->handle = HANDLE_NONE;
    dt_control_queue_redraw_center();
  }
  return 0;
}

int button_pressed(dt_iop_module_t *self,
                   const float pzx,
                   const float pzy,
                   const double pressure,
                   const int which,
                   const int type,
                   const uint32_t state,
                   const float zoom_scale)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(which != GDK_BUTTON_PRIMARY) return 0;

  const gboolean place = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g->place));
  const gboolean aim = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g->aim));
  if(place || aim)
  {
    float u, v;
    if(_image_to_input(self, pzx, pzy, &u, &v)
       && (place ? _place_light(self, g->current, u, v) : _aim_light(self, g->current, u, v)))
      _lights_changed(self);
    _stop_picking(self);
    return 1;
  }

  g->handle = _find_handle(self, pzx, pzy, zoom_scale, &g->handle_light,
                           &g->grab_x, &g->grab_y);
  if(g->handle == HANDLE_NONE) return 0;
  // the light only moves with the pointer, so a click just selects it
  g->dragging = TRUE;
  if(g->current != g->handle_light)
  {
    g->current = g->handle_light;
    _update_lights(self);
  }
  dt_control_queue_redraw_center();
  return 1;
}

int button_released(dt_iop_module_t *self,
                    const float pzx,
                    const float pzy,
                    const int which,
                    const uint32_t state,
                    const float zoom_scale)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(!g->dragging || which != GDK_BUTTON_PRIMARY) return 0;
  g->dragging = FALSE;
  return 1;
}

int scrolled(dt_iop_module_t *self,
             const float x,
             const float y,
             const int up,
             const uint32_t state)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(g->handle != HANDLE_LIGHT || g->dragging || !dt_modifier_is(state, 0)) return 0;
  if(g->current != g->handle_light)
  {
    g->current = g->handle_light;
    _update_lights(self);
  }
  dt_bauhaus_slider_set(g->offset, g->light.offset[0] + (up ? 0.05f : -0.05f));
  dt_control_queue_redraw_center();
  return 1;
}

GSList *mouse_actions(dt_iop_module_t *self)
{
  GSList *lm = NULL;
  lm = dt_mouse_action_create_format(lm, DT_MOUSE_ACTION_LEFT_DRAG, 0,
                                     _("[%s on a light] move the light"), self->name());
  lm = dt_mouse_action_create_format(lm, DT_MOUSE_ACTION_LEFT_DRAG, 0,
                                     _("[%s on a ring] aim the light"), self->name());
  lm = dt_mouse_action_create_format(lm, DT_MOUSE_ACTION_SCROLL, 0,
                                     _("[%s on a light] change distance from surface"),
                                     self->name());
  return lm;
}

static float _default_intensity(const dt_iop_relight3d_type_t type)
{
  switch(type)
  {
    case DT_RELIGHT3D_SPOT: return 4.0f;
    case DT_RELIGHT3D_DIRECTIONAL: return 1.0f;
    case DT_RELIGHT3D_AMBIENT: return 0.1f;
    default: return 3.0f;
  }
}

void gui_changed(dt_iop_module_t *self, GtkWidget *widget, void *previous)
{
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  dt_iop_relight3d_params_t *p = self->params;
  if(!widget || !gtk_widget_is_ancestor(widget, g->controls)) return;

  const int i = g->current;
  if(i >= _count_lights(p)) return;
  _copy_light(p, i, &g->light, 0);

  if(widget == g->type)
  {
    // the types differ a lot in how much light arrives
    if(p->intensity[i] == _default_intensity(*(const int *)previous))
      p->intensity[i] = _default_intensity(p->type[i]);
    _stop_picking(self);
    _update_lights(self);
  }
  else if(widget == g->shadows)
    gtk_widget_set_visible(g->softness, p->shadows[i]);
  else if(widget == g->offset)
  {
    // move along the normal, so that what the position sliders did stays
    float point[3], normal[3];
    if(_get_surface(self, p->anchor_x[i], p->anchor_y[i], point, normal))
    {
      const float by = p->offset[i] - *(const float *)previous;
      p->position_x[i] += by * normal[0];
      p->position_y[i] += by * normal[1];
      p->position_z[i] += by * normal[2];
      _update_lights(self);
    }
  }
}

#ifdef HAVE_AI
typedef struct _analysis_t
{
  dt_imgid_t imgid;
  gboolean ok;
  const char *error;
  dt_ai_geometry_t geometry;
} _analysis_t;

// back on the gui thread. the module is looked up afresh, as the one that
// started this may be gone or show another image by now
static gboolean _analysis_done(gpointer data)
{
  _analysis_t *a = data;
  g_atomic_int_set(&_analyzing, 0);

  dt_develop_t *dev = darktable.develop;
  dt_iop_module_t *self = dt_view_get_current() == DT_VIEW_DARKROOM
    ? dt_iop_get_module_from_list(dev->iop, "relight3d")
    : NULL;
  const gboolean live = self && self->gui_data;

  if(!a->ok)
    dt_control_log("%s", a->error);
  else if(!live || dev->image_storage.id != a->imgid)
    dt_control_log(_("the image was closed during its analysis, so the geometry was not kept"));
  else
  {
    dt_iop_relight3d_params_t *p = self->params;
    const dt_ai_geometry_t *geometry = &a->geometry;
    memcpy(p->entry, geometry->ref.entry, sizeof(p->entry));
    memcpy(p->entry_producer, geometry->ref.producer, sizeof(p->entry_producer));
    p->entry_width = geometry->ref.width;
    p->entry_height = geometry->ref.height;
    p->log_near = geometry->log_near;
    p->log_far = geometry->log_far;
    memcpy(p->ray, geometry->ray, sizeof(p->ray));
    dt_dev_add_history_item(dev, self, TRUE);
  }
  if(live) _update_info(self);
  return G_SOURCE_REMOVE;
}

static int32_t _analysis_run(dt_job_t *job)
{
  // the job's params go with the job, so the gui gets its own copy
  _analysis_t *a = g_new(_analysis_t, 1);
  *a = *(_analysis_t *)dt_control_job_get_params(job);
  a->ok = dt_ai_geometry_analyze(a->imgid, &a->geometry, &a->error);
  g_idle_add_full(G_PRIORITY_DEFAULT_IDLE, _analysis_done, a, g_free);
  return 0;
}

static void _analyze_clicked(GtkWidget *widget, dt_iop_module_t *self)
{
  if(!g_atomic_int_compare_and_exchange(&_analyzing, 0, 1)) return;

  // the job renders from the stored history
  dt_dev_write_history(self->dev);

  _analysis_t *a = g_new0(_analysis_t, 1);
  a->imgid = self->dev->image_storage.id;
  dt_job_t *job = dt_control_job_create(_analysis_run, "relight geometry");
  dt_control_job_set_params(job, a, g_free);
  dt_control_job_add_progress(job, _("analyzing scene geometry"), FALSE);
  dt_control_add_job(DT_JOB_QUEUE_USER_BG, job);
  _update_info(self);
}
#endif

static void _view_changed(GtkWidget *widget, dt_iop_module_t *self)
{
  if(darktable.gui->reset) return;
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  dt_iop_gui_enter_critical_section(self);
  g->view = dt_bauhaus_combobox_get(widget);
  dt_iop_gui_leave_critical_section(self);
  dt_iop_request_focus(self);
  dt_dev_reprocess_center(self->dev, self->iop_order);
}

static void _reset_view(dt_iop_module_t *self)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(!g) return;
  dt_iop_gui_enter_critical_section(self);
  g->view = VIEW_NONE;
  dt_iop_gui_leave_critical_section(self);
  DT_ENTER_GUI_UPDATE();
  dt_bauhaus_combobox_set(g->view_mode, VIEW_NONE);
  DT_LEAVE_GUI_UPDATE();
}

void gui_focus(dt_iop_module_t *self, gboolean in)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(!g) return;
  if(!in)
  {
    _stop_picking(self);
    g->dragging = FALSE;
    g->handle = HANDLE_NONE;
  }
  if(g->view != VIEW_NONE)
    dt_dev_reprocess_center(self->dev, self->iop_order);
}

void gui_reset(dt_iop_module_t *self)
{
  _reset_view(self);
}

void change_image(dt_iop_module_t *self)
{
  _reset_view(self);
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(!g) return;
  g->current = 0;
  g->dragging = FALSE;
  g->handle = HANDLE_NONE;
}

void gui_update(dt_iop_module_t *self)
{
  _update_info(self);
  _update_lights(self);
}

// a slider for a property of the selected light. as
// dt_bauhaus_slider_from_params(), which binds to self->params only
static GtkWidget *_light_slider(dt_iop_module_t *self, const char *param, const char *tooltip)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  const dt_introspection_field_t *f = self->get_f(param);
  GtkWidget *slider = dt_bauhaus_slider_new_with_range_and_feedback
    (self, f->Float.Min, f->Float.Max, 0, f->Float.Default, 2, 1);
  dt_bauhaus_widget_set_field(slider, (uint8_t *)&g->light + f->header.offset,
                              f->header.type);
  dt_bauhaus_widget_set_label(slider, NULL, f->header.description);
  gtk_widget_set_tooltip_text(slider, tooltip);
  dt_gui_box_add(self->widget, slider);
  return slider;
}

static GtkWidget *_light_toggle(dt_iop_module_t *self, const char *param, const char *tooltip)
{
  dt_iop_relight3d_gui_data_t *g = self->gui_data;
  const dt_introspection_field_t *f = self->get_f(param);
  GtkWidget *toggle = dt_bauhaus_toggle_new(self);
  dt_bauhaus_widget_set_field(toggle, (uint8_t *)&g->light + f->header.offset,
                              f->header.type);
  dt_bauhaus_widget_set_label(toggle, NULL, f->header.description);
  dt_bauhaus_toggle_set_default(toggle, f->Bool.Default);
  gtk_widget_set_tooltip_text(toggle, tooltip);
  dt_gui_box_add(self->widget, toggle);
  return toggle;
}

static GtkWidget *_pick_button(dt_iop_module_t *self, const char *label, const char *tooltip)
{
  GtkWidget *button = gtk_toggle_button_new_with_label(_(label));
  gtk_widget_set_tooltip_text(button, tooltip);
  g_signal_connect(G_OBJECT(button), "toggled", G_CALLBACK(_pick_toggled), self);
  dt_action_define_iop(self, NULL, label, button, &dt_action_def_toggle);
  // which of them is there depends on the type of the light
  gtk_widget_set_no_show_all(button, TRUE);
  return button;
}

void gui_init(dt_iop_module_t *self)
{
  dt_iop_relight3d_gui_data_t *g = IOP_GUI_ALLOC(relight3d);
  self->widget = dt_gui_vbox();

  g->info = dt_ui_label_new("");
  gtk_widget_set_tooltip_text
    (g->info,
     _("depth and surfaces of the photo, stored in its .dtdata sidecar.\n"
       "they stay valid when the photo is cropped, rotated or corrected"));
  dt_gui_box_add(self->widget, g->info);

#ifdef HAVE_AI
  g->analyze = dt_iop_button_new(self, N_("analyze"), G_CALLBACK(_analyze_clicked),
                                 FALSE, 0, 0, NULL, 0, self->widget);
  gtk_widget_set_tooltip_text
    (g->analyze,
     _("estimate depth and surfaces with an AI model.\n"
       "this runs in the background and can take a while"));
#endif

  DT_BAUHAUS_COMBOBOX_NEW_FULL(g->view_mode, self, NULL, N_("view"),
                               _("show the geometry instead of the image,\n"
                                 "while this module has the focus"),
                               VIEW_NONE, _view_changed, self,
                               N_("image"), N_("normals"), N_("depth"), N_("valid pixels"));
  dt_gui_box_add(self->widget, g->view_mode);

  dt_gui_box_add(self->widget, dt_ui_section_label_new(C_("section", "photo")));
  GtkWidget *slider = dt_bauhaus_slider_from_params(self, "original");
  dt_bauhaus_slider_set_format(slider, "%");
  dt_bauhaus_slider_set_factor(slider, 100.0f);
  gtk_widget_set_tooltip_text(slider, _("how much of the light in the photo to keep"));
  slider = dt_bauhaus_slider_from_params(self, "specular");
  dt_bauhaus_slider_set_format(slider, "%");
  dt_bauhaus_slider_set_factor(slider, 100.0f);
  gtk_widget_set_tooltip_text(slider, _("strength of the highlights on surfaces"));
  slider = dt_bauhaus_slider_from_params(self, "exposure");
  dt_bauhaus_slider_set_format(slider, _(" EV"));
  gtk_widget_set_tooltip_text(slider,
                              _("brightness of the lit scene.\n"
                                "the sky and other pixels without a surface do not change"));

  gtk_widget_set_tooltip_text
    (dt_bauhaus_slider_from_params(self, "thickness"),
     _("how far things reach behind what the camera sees of them.\n"
       "raise it when shadows have holes, lower it when thin things\n"
       "cast shadows that are too long"));

  dt_gui_box_add(self->widget, dt_ui_section_label_new(C_("section", "lights")));
  g->add = dt_iop_button_new(self, N_("add light"), G_CALLBACK(_add_clicked),
                             FALSE, 0, 0, NULL, 0, NULL);
  gtk_widget_set_tooltip_text(g->add, _("add a light in the center of the image, 8 at most"));
  g->remove = dt_iop_button_new(self, N_("remove light"), G_CALLBACK(_remove_clicked),
                                FALSE, 0, 0, NULL, 0, NULL);
  gtk_widget_set_tooltip_text(g->remove, _("remove the selected light"));
  dt_gui_box_add(self->widget, dt_gui_hbox(dt_gui_expand(g->add), dt_gui_expand(g->remove)));

  g->list = dt_bauhaus_combobox_new_full(DT_ACTION(self), NULL, N_("light"),
                                         _("the light to change with the controls below"),
                                         0, (GtkCallback)_list_changed, self, NULL);
  dt_gui_box_add(self->widget, g->list);

  GtkWidget *const main_box = self->widget;
  g->controls = self->widget = dt_gui_vbox();
  _copy_light(&g->light, 0, self->default_params, 0);
  g->light.type[0] = DT_RELIGHT3D_POINT;

  const dt_introspection_field_t *f = self->get_f("type[0]");
  g->type = dt_bauhaus_combobox_new(self);
  dt_bauhaus_widget_set_field(g->type, &g->light.type[0], f->header.type);
  dt_action_t *action = dt_bauhaus_widget_set_label(g->type, NULL, f->header.description);
  dt_bauhaus_combobox_add_introspection(g->type, action, f->Enum.values,
                                        DT_RELIGHT3D_POINT, DT_RELIGHT3D_AMBIENT);
  gtk_widget_set_tooltip_text
    (g->type,
     _("point: shines to all sides\n"
       "spot: shines in a cone\n"
       "directional: parallel light from far away, as from the sun\n"
       "ambient: the same light everywhere"));
  dt_gui_box_add(self->widget, g->type);

  _light_toggle(self, "enabled[0]", _("switch the light on or off"));

  g->place = _pick_button(self, N_("place light"),
                          _("then click the image to put the light in front of\n"
                            "the surface there"));
  g->aim = _pick_button(self, N_("aim light"),
                        _("then click the image to point the light at\n"
                          "the surface there"));
  dt_gui_box_add(self->widget, dt_gui_hbox(dt_gui_expand(g->place), dt_gui_expand(g->aim)));

  g->color = gtk_color_button_new();
  gtk_color_chooser_set_use_alpha(GTK_COLOR_CHOOSER(g->color), FALSE);
  gtk_color_button_set_title(GTK_COLOR_BUTTON(g->color), _("select light color"));
  g_signal_connect(G_OBJECT(g->color), "color-set", G_CALLBACK(_color_set), self);
  GtkWidget *label = dt_ui_label_new(_("color"));
  dt_gui_box_add(self->widget, dt_gui_hbox(dt_gui_expand(label), g->color));

  _light_slider(self, "intensity[0]", _("brightness of the light"));
  g->falloff = _light_slider(self, "falloff[0]",
                             _("how fast the light fades with distance, 0 is not at all"));
  g->inner = _light_slider(self, "inner[0]", _("half angle of the fully lit part of the cone"));
  g->outer = _light_slider(self, "outer[0]", _("half angle at which the cone ends"));
  dt_bauhaus_slider_set_format(g->inner, "\302\260");
  dt_bauhaus_slider_set_format(g->outer, "\302\260");
  g->wrap = _light_slider(self, "wrap[0]",
                          _("lets light reach around surfaces, as from a larger source"));
  g->offset = _light_slider(self, "offset[0]",
                            _("moves the light away from the surface it was placed at.\n"
                              "1 is the median distance of the scene"));
  g->position[0] = _light_slider(self, "position_x[0]", _("moves the light left or right"));
  g->position[1] = _light_slider(self, "position_y[0]", _("moves the light down or up"));
  g->position[2] = _light_slider(self, "position_z[0]",
                                 _("moves the light away or towards the viewer.\n"
                                   "the camera is at 0"));
  g->shadows = _light_toggle(self, "shadows[0]",
                             _("let what is in the photo block the light.\n"
                               "only what the camera sees can cast shadows"));
  g->softness = _light_slider(self, "softness[0]",
                              _("softness of the edges of shadows"));
  GtkWidget *const optional[] = { g->shadows, g->softness, g->falloff, g->inner, g->outer, g->wrap, g->offset,
                                  g->position[0], g->position[1], g->position[2] };
  for(size_t n = 0; n < G_N_ELEMENTS(optional); n++)
    gtk_widget_set_no_show_all(optional[n], TRUE);
  for(int c = 0; c < 3; c++)
    dt_bauhaus_slider_set_soft_range(g->position[c], -5.0f, 5.0f);

  self->widget = main_box;
  dt_gui_box_add(self->widget, g->controls);
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
