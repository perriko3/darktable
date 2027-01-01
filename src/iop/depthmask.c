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
#include "common/dtdata.h"
#include "common/geometry_map.h"
#include "common/imagebuf.h"
#include "common/math.h"
#include "common/opencl.h"
#include "control/control.h"
#include "control/jobs.h"
#include "develop/blend.h"
#include "develop/develop.h"
#include "develop/imageop.h"
#include "develop/imageop_gui.h"
#include "develop/masks.h"
#include "develop/tiling.h"
#include "gui/accelerators.h"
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

DT_MODULE_INTROSPECTION(1, dt_iop_depthmask_params_t)

typedef enum dt_iop_depthmask_sky_t
{
  DT_DEPTHMASK_SKY_EXCLUDE = 0, // $DESCRIPTION: "leave out"
  DT_DEPTHMASK_SKY_INCLUDE = 1, // $DESCRIPTION: "include"
  DT_DEPTHMASK_SKY_ONLY = 2,    // $DESCRIPTION: "only the sky"
} dt_iop_depthmask_sky_t;

typedef struct dt_iop_depthmask_params_t
{
  // the depth map: an entry of the image's .dtdata sidecar and what
  // dt_ai_geometry_t says about it. no entry until there is one
  char entry[DT_DTDATA_ENTRY_LEN];
  char entry_producer[DT_DTDATA_PRODUCER_LEN];
  int entry_width;
  int entry_height;
  float log_near;       // $DEFAULT: 0.0
  float log_far;        // $DEFAULT: 0.0

  // distances are positions between the nearest and the farthest surface of
  // the photo, on a logarithmic scale
  float nearest;        // $MIN: 0.0 $MAX: 100.0 $DEFAULT: 0.0 $DESCRIPTION: "nearest"
  float farthest;       // $MIN: 0.0 $MAX: 100.0 $DEFAULT: 50.0 $DESCRIPTION: "farthest"
  float soft_near;      // $MIN: 0.0 $MAX: 100.0 $DEFAULT: 10.0 $DESCRIPTION: "near softness"
  float soft_far;       // $MIN: 0.0 $MAX: 100.0 $DEFAULT: 10.0 $DESCRIPTION: "far softness"
  dt_iop_depthmask_sky_t sky; // $DEFAULT: DT_DEPTHMASK_SKY_EXCLUDE $DESCRIPTION: "sky"
} dt_iop_depthmask_params_t;

typedef struct dt_iop_depthmask_params_t dt_iop_depthmask_data_t;

typedef struct dt_iop_depthmask_gui_data_t
{
  GtkWidget *info;
  GtkWidget *analyze;
  GtkWidget *show;
  GtkWidget *pick_near, *pick_far;
  GtkWidget *nearest, *farthest, *soft_near, *soft_far;
  GtkWidget *distances;
  gboolean show_mask; // also read by the pipes, under the gui lock
} dt_iop_depthmask_gui_data_t;

// the decoded depth map, shared by all pipes of this instance
typedef struct _cache_t
{
  dt_pthread_mutex_t lock;
  dt_hash_t hash;
  dt_geometry_map_t *map; // NULL with a valid hash: reading it failed
  guint generation;       // of the sidecars when it failed
} _cache_t;

const char *name()
{
  return _("depth mask");
}

const char *aliases()
{
  return _("raster|mask|distance|sky");
}

const char **description(dt_iop_module_t *self)
{
  return dt_iop_set_description(self,
      _("make a raster mask for other modules from the estimated depth"),
      _("corrective or creative"),
      _("linear, RGB, scene-referred"),
      _("linear, RGB"),
      _("linear, RGB, scene-referred"));
}

int default_group()
{
  return IOP_GROUP_BASIC | IOP_GROUP_TECHNICAL;
}

int flags()
{
  // the depth map is that of one photo, so copying it to another is useless
  return IOP_FLAGS_WRITE_RASTER | IOP_FLAGS_UNSAFE_COPY;
}

dt_iop_colorspace_type_t default_colorspace(dt_iop_module_t *self,
                                            dt_dev_pixelpipe_t *pipe,
                                            dt_dev_pixelpipe_iop_t *piece)
{
  return IOP_CS_RGB;
}

// the depth map p refers to for an image, NULL if it is missing. the caller
// owns a reference
static dt_geometry_map_t *_get_map(dt_iop_module_t *self,
                                   const dt_iop_depthmask_params_t *p,
                                   const dt_imgid_t imgid)
{
  if(!p->entry[0]) return NULL;

  dt_hash_t hash = dt_hash(DT_INITHASH, p->entry, sizeof(p->entry));
  hash = dt_hash(hash, &p->log_near, sizeof(p->log_near));
  hash = dt_hash(hash, &p->log_far, sizeof(p->log_far));
  hash = dt_hash(hash, &imgid, sizeof(imgid));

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

static inline float _smoothstep(const float x)
{
  const float t = CLIP(x);
  return t * t * (3.0f - 2.0f * t);
}

// the distance of a surface at depth z, in the unit of the params
static inline float _distance(const dt_iop_depthmask_params_t *p, const float z)
{
  return 100.0f * CLIP((logf(z) - p->log_near) / MAX(p->log_far - p->log_near, 1e-6f));
}

// how much of a pixel at depth z the mask takes, 0 to 1. the softness lies
// outside of the range, and the ends of the scale have no edge
static inline float _opacity(const dt_iop_depthmask_params_t *p, const float z)
{
  if(z <= 0.0f) return p->sky == DT_DEPTHMASK_SKY_EXCLUDE ? 0.0f : 1.0f;
  if(p->sky == DT_DEPTHMASK_SKY_ONLY) return 0.0f;

  const float t = _distance(p, z);
  float opacity = 1.0f;
  if(t < p->nearest)
    opacity = p->soft_near > 0.0f
      ? _smoothstep(1.0f - (p->nearest - t) / p->soft_near) : 0.0f;
  if(t > p->farthest)
    opacity *= p->soft_far > 0.0f
      ? _smoothstep(1.0f - (t - p->farthest) / p->soft_far) : 0.0f;
  return opacity;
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

// the mask for the pixels of roi, NULL when there is no depth map
static float *_get_mask(dt_iop_module_t *self,
                        const dt_dev_pixelpipe_iop_t *piece,
                        const dt_iop_roi_t *const roi)
{
  const dt_iop_depthmask_data_t *d = piece->data;
  dt_geometry_map_t *map = _get_map(self, d, piece->pipe->image.id);
  if(!map) return NULL;

  const int width = map->width, height = map->height;
  const size_t npixels = (size_t)width * height;
  float *opacity = dt_alloc_align_float(npixels);
  float *mask = dt_iop_image_alloc(roi->width, roi->height, 1);
  int step = 1, gw = 0, gh = 0;
  float *points = _input_grid(self, piece, roi, width, height, &step, &gw, &gh);
  if(opacity && mask && points)
  {
    // opacities are interpolated rather than depths, as that would invent
    // surfaces between near and far objects
    DT_OMP_FOR()
    for(size_t k = 0; k < npixels; k++)
      opacity[k] = _opacity(d, map->depth[k]);

    DT_OMP_FOR()
    for(int j = 0; j < roi->height; j++)
      for(int i = 0; i < roi->width; i++)
      {
        size_t index[4];
        dt_aligned_pixel_t weight;
        float value = 0.0f;
        if(_map_pixels(points, step, gw, i, j, width, height, index, weight))
          for(int n = 0; n < 4; n++) value += weight[n] * opacity[index[n]];
        mask[(size_t)j * roi->width + i] = CLIP(value);
      }
  }
  else
  {
    dt_free_align(mask);
    mask = NULL;
  }
  dt_free_align(points);
  dt_free_align(opacity);
  dt_geometry_map_unref(map);
  return mask;
}

static gboolean _shows_mask(dt_iop_module_t *self, const dt_dev_pixelpipe_iop_t *piece)
{
  dt_iop_depthmask_gui_data_t *g = self->gui_data;
  const dt_iop_depthmask_data_t *d = piece->data;
  if(!g || !self->dev->gui_attached || !d->entry[0]
     || !dt_pipe_is_full(piece->pipe) || !dt_iop_has_focus(self))
    return FALSE;
  dt_iop_gui_enter_critical_section(self);
  const gboolean show = g->show_mask;
  dt_iop_gui_leave_critical_section(self);
  return show;
}

// hand the mask over to the modules that use it. takes ownership of mask
static void _publish_mask(dt_dev_pixelpipe_iop_t *piece,
                          float *mask,
                          const dt_iop_roi_t *const roi_in,
                          const dt_iop_roi_t *const roi_out)
{
  if(mask)
    dt_iop_piece_set_raster(piece, mask, roi_in, roi_out);
  else
    dt_iop_piece_clear_raster(piece, NULL);
}

void process(dt_iop_module_t *self,
             dt_dev_pixelpipe_iop_t *piece,
             const void *const ivoid,
             void *const ovoid,
             const dt_iop_roi_t *const roi_in,
             const dt_iop_roi_t *const roi_out)
{
  dt_iop_image_copy_by_size(ovoid, ivoid, roi_out->width, roi_out->height, 4);

  const gboolean show = _shows_mask(self, piece);
  const gboolean used = dt_iop_is_raster_mask_stored(piece, BLEND_RASTER_ID);
  float *mask = show || used ? _get_mask(self, piece, roi_out) : NULL;

  if(show && mask)
  {
    // the mask in yellow over a gray image, as drawn masks are shown
    piece->pipe->mask_display = DT_DEV_PIXELPIPE_DISPLAY_PASSTHRU;
    static const dt_aligned_pixel_t tint = { 0.8f, 0.7f, 0.0f, 0.0f };
    float *const restrict out = ovoid;
    DT_OMP_FOR()
    for(size_t k = 0; k < (size_t)roi_out->width * roi_out->height; k++)
    {
      const float gray =
        CLIP((out[4 * k] + out[4 * k + 1] + out[4 * k + 2]) / 3.0f);
      const float part = 0.6f * mask[k];
      for_three_channels(c)
        out[4 * k + c] = (1.0f - part) * gray + part * tint[c] * (0.3f + 0.7f * gray);
    }
  }

  if(!used)
  {
    dt_free_align(mask);
    mask = NULL;
  }
  _publish_mask(piece, mask, roi_in, roi_out);
}

#ifdef HAVE_OPENCL
int process_cl(dt_iop_module_t *self,
               dt_dev_pixelpipe_iop_t *piece,
               cl_mem dev_in,
               cl_mem dev_out,
               const dt_iop_roi_t *const roi_in,
               const dt_iop_roi_t *const roi_out)
{
  // process() draws the mask
  if(_shows_mask(self, piece)) return DT_OPENCL_PROCESS_CL;

  const size_t region[2] = { roi_out->width, roi_out->height };
  const cl_int err = dt_opencl_enqueue_copy_image(piece->pipe->devid, dev_in, dev_out,
                                                  CLIMG_ORIGIN, CLIMG_ORIGIN, region);
  if(err == CL_SUCCESS)
    _publish_mask(piece,
                  dt_iop_is_raster_mask_stored(piece, BLEND_RASTER_ID)
                    ? _get_mask(self, piece, roi_out) : NULL,
                  roi_in, roi_out);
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
  // the mask, and the grid of up to two floats per pixel
  tiling->factor += 0.75f;
}

// lets the sidecar sweep see which entry a stored params blob references
static int _scan_params(const void *params,
                        const size_t size,
                        const int version,
                        char *entry,
                        const size_t len)
{
  if(version != 1 || size != sizeof(dt_iop_depthmask_params_t)) return -1;
  const dt_iop_depthmask_params_t *p = params;
  if(!p->entry[0]) return 0;
  g_strlcpy(entry, p->entry, MIN(len, sizeof(p->entry)));
  return 1;
}

void init_global(dt_iop_module_so_t *self)
{
  dt_dtdata_register_scanner(self->op, 1u << DT_DTDATA_KIND_DEPTH, _scan_params);
}

void init(dt_iop_module_t *self)
{
  dt_iop_default_init(self);
  _cache_t *cache = calloc(1, sizeof(_cache_t));
  dt_pthread_mutex_init(&cache->lock);
  cache->hash = DT_INVALID_HASH;
  self->data = cache;
}

void cleanup(dt_iop_module_t *self)
{
  dt_iop_default_cleanup(self);
  _cache_t *cache = self->data;
  dt_geometry_map_unref(cache->map);
  dt_pthread_mutex_destroy(&cache->lock);
  free(cache);
  self->data = NULL;
}

#ifdef HAVE_AI
// one analysis at a time: each takes gigabytes
static gint _analyzing = 0;
#endif

static gboolean _is_stored(dt_iop_module_t *self, const char *entry)
{
  if(!entry || !entry[0]) return FALSE;
  GList *entries = dt_dtdata_list_entries(self->dev->image_storage.id);
  const gboolean stored =
    g_list_find_custom(entries, entry, (GCompareFunc)g_strcmp0) != NULL;
  g_list_free_full(entries, g_free);
  return stored;
}

// another module of this image that has a depth map: relight, or another
// instance of this one. both name the fields that describe it alike
static const dt_iop_module_t *_find_source(dt_iop_module_t *self)
{
  for(const GList *l = self->dev->iop; l; l = g_list_next(l))
  {
    const dt_iop_module_t *module = l->data;
    if(module != self
       && (dt_iop_module_is(module, "relight3d") || dt_iop_module_is(module, self->op))
       && _is_stored(self, module->so->get_p(module->params, "entry")))
      return module;
  }
  return NULL;
}

static void _copy_source(dt_iop_depthmask_params_t *p, const dt_iop_module_t *source)
{
  void *(*const get)(const void *, const char *) = source->so->get_p;
  memcpy(p->entry, get(source->params, "entry"), sizeof(p->entry));
  memcpy(p->entry_producer, get(source->params, "entry_producer"),
         sizeof(p->entry_producer));
  p->entry_width = *(const int *)get(source->params, "entry_width");
  p->entry_height = *(const int *)get(source->params, "entry_height");
  p->log_near = *(const float *)get(source->params, "log_near");
  p->log_far = *(const float *)get(source->params, "log_far");
}

static void _update_info(dt_iop_module_t *self)
{
  dt_iop_depthmask_gui_data_t *g = self->gui_data;
  const dt_iop_depthmask_params_t *p = self->params;
  const gboolean present = _is_stored(self, p->entry);

  gchar *text = NULL;
  const gboolean found = !present && _find_source(self);
  gtk_button_set_label(GTK_BUTTON(g->analyze),
                       found ? _("use the existing depth map") : _("analyze"));
#ifdef HAVE_AI
  const gboolean busy = g_atomic_int_get(&_analyzing);
  gtk_widget_set_sensitive(g->analyze, found || (!busy && dt_dtdata_enabled()));
  if(busy) text = g_strdup(_("analyzing..."));
#else
  gtk_widget_set_sensitive(g->analyze, found);
#endif
  if(!text)
    text = present ? g_strdup_printf(_("depth map: %d x %d"),
                                     p->entry_width, p->entry_height / 3)
         : p->entry[0] ? g_strdup(_("depth map: missing from sidecar"))
                       : g_strdup(_("depth map: none"));
  gtk_label_set_text(GTK_LABEL(g->info), text);
  g_free(text);

  gtk_widget_set_sensitive(g->show, present);
  gtk_widget_set_sensitive(g->pick_near, present);
  gtk_widget_set_sensitive(g->pick_far, present);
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

static void _pick_toggled(GtkToggleButton *button, dt_iop_module_t *self)
{
  const dt_iop_depthmask_gui_data_t *g = self->gui_data;
  if(gtk_toggle_button_get_active(button))
  {
    const gboolean pick_near = GTK_WIDGET(button) == g->pick_near;
    gtk_toggle_button_set_active
      (GTK_TOGGLE_BUTTON(pick_near ? g->pick_far : g->pick_near), FALSE);
    dt_iop_request_focus(self);
    dt_control_hinter_message(pick_near
                              ? _("click the image where the mask should begin")
                              : _("click the image where the mask should end"));
  }
  else
    dt_control_hinter_message("");
}

static void _stop_picking(dt_iop_module_t *self)
{
  const dt_iop_depthmask_gui_data_t *g = self->gui_data;
  gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g->pick_near), FALSE);
  gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g->pick_far), FALSE);
}

gboolean canvas_overlay_active(dt_iop_module_t *self)
{
  const dt_iop_depthmask_gui_data_t *g = self->gui_data;
  return g && (gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g->pick_near))
               || gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g->pick_far)));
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
  const dt_iop_depthmask_gui_data_t *g = self->gui_data;
  if(which != GDK_BUTTON_PRIMARY || !canvas_overlay_active(self)) return 0;

  const gboolean pick_near = gtk_toggle_button_get_active(GTK_TOGGLE_BUTTON(g->pick_near));
  const dt_iop_depthmask_params_t *p = self->params;
  dt_geometry_map_t *map = _get_map(self, p, self->dev->image_storage.id);
  // only the distance of the surface matters, not where its ray goes
  const float ray[6] = { 0.0f };
  float u, v, point[3], normal[3];
  if(map && _image_to_input(self, pzx, pzy, &u, &v)
     && dt_geometry_map_surface(map, ray, u, v, point, normal))
    dt_bauhaus_slider_set(pick_near ? g->nearest : g->farthest, _distance(p, -point[2]));
  dt_geometry_map_unref(map);
  _stop_picking(self);
  return 1;
}

void gui_changed(dt_iop_module_t *self, GtkWidget *widget, void *previous)
{
  dt_iop_depthmask_gui_data_t *g = self->gui_data;
  dt_iop_depthmask_params_t *p = self->params;

  // the range cannot be turned inside out: one end pushes the other
  if(widget == g->nearest && p->nearest > p->farthest)
  {
    p->farthest = p->nearest;
    DT_ENTER_GUI_UPDATE();
    dt_bauhaus_slider_set(g->farthest, p->farthest);
    DT_LEAVE_GUI_UPDATE();
  }
  else if(widget == g->farthest && p->farthest < p->nearest)
  {
    p->nearest = p->farthest;
    DT_ENTER_GUI_UPDATE();
    dt_bauhaus_slider_set(g->nearest, p->nearest);
    DT_LEAVE_GUI_UPDATE();
  }
  gtk_widget_set_visible(g->distances, p->sky != DT_DEPTHMASK_SKY_ONLY);
}

#ifdef HAVE_AI
typedef struct _analysis_t
{
  dt_imgid_t imgid;
  int instance;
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
  const gboolean darkroom = dt_view_get_current() == DT_VIEW_DARKROOM;
  dt_iop_module_t *self = NULL;
  for(const GList *l = darkroom ? dev->iop : NULL; l; l = g_list_next(l))
  {
    dt_iop_module_t *module = l->data;
    if(!dt_iop_module_is(module, "depthmask") || !module->gui_data) continue;
    if(module->instance == a->instance) self = module;
  }

  if(!a->ok)
    dt_control_log("%s", a->error);
  else if(!self || dev->image_storage.id != a->imgid)
    dt_control_log(_("the image was closed during its analysis, so the depth map was not kept"));
  else
  {
    dt_iop_depthmask_params_t *p = self->params;
    const dt_ai_geometry_t *geometry = &a->geometry;
    memcpy(p->entry, geometry->ref.entry, sizeof(p->entry));
    memcpy(p->entry_producer, geometry->ref.producer, sizeof(p->entry_producer));
    p->entry_width = geometry->ref.width;
    p->entry_height = geometry->ref.height;
    p->log_near = geometry->log_near;
    p->log_far = geometry->log_far;
    dt_dev_add_history_item(dev, self, TRUE);
  }
  for(const GList *l = darkroom ? dev->iop : NULL; l; l = g_list_next(l))
  {
    dt_iop_module_t *module = l->data;
    if(dt_iop_module_is(module, "depthmask") && module->gui_data) _update_info(module);
  }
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
#endif

static void _analyze_clicked(GtkWidget *widget, dt_iop_module_t *self)
{
  dt_iop_depthmask_params_t *p = self->params;
  const dt_iop_module_t *source = _is_stored(self, p->entry) ? NULL : _find_source(self);
  if(source)
  {
    _copy_source(p, source);
    dt_dev_add_history_item(self->dev, self, TRUE);
    _update_info(self);
    return;
  }

#ifdef HAVE_AI
  if(!g_atomic_int_compare_and_exchange(&_analyzing, 0, 1)) return;

  // the job renders from the stored history
  dt_dev_write_history(self->dev);

  _analysis_t *a = g_new0(_analysis_t, 1);
  a->imgid = self->dev->image_storage.id;
  a->instance = self->instance;
  dt_job_t *job = dt_control_job_create(_analysis_run, "depth mask analysis");
  dt_control_job_set_params(job, a, g_free);
  dt_control_job_add_progress(job, _("analyzing scene geometry"), FALSE);
  dt_control_add_job(DT_JOB_QUEUE_USER_BG, job);
  _update_info(self);
#endif
}

static void _show_toggled(GtkToggleButton *button, dt_iop_module_t *self)
{
  if(darktable.gui->reset) return;
  dt_iop_depthmask_gui_data_t *g = self->gui_data;
  dt_iop_gui_enter_critical_section(self);
  g->show_mask = gtk_toggle_button_get_active(button);
  dt_iop_gui_leave_critical_section(self);
  dt_iop_request_focus(self);
  dt_dev_reprocess_center(self->dev, self->iop_order);
}

void gui_focus(dt_iop_module_t *self, gboolean in)
{
  dt_iop_depthmask_gui_data_t *g = self->gui_data;
  if(!g) return;
  if(in)
    _update_info(self); // relight may have made a depth map since
  else
    _stop_picking(self);
  if(g->show_mask && self->enabled)
    dt_dev_reprocess_center(self->dev, self->iop_order);
}

void gui_update(dt_iop_module_t *self)
{
  _update_info(self);
  gui_changed(self, NULL, NULL);
}

static GtkWidget *_distance_slider(dt_iop_module_t *self, const char *param, const char *tooltip)
{
  GtkWidget *slider = dt_bauhaus_slider_from_params(self, param);
  dt_bauhaus_slider_set_format(slider, "%");
  gtk_widget_set_tooltip_text(slider, tooltip);
  return slider;
}

static GtkWidget *_pick_button(dt_iop_module_t *self, const char *label, const char *tooltip)
{
  GtkWidget *button = gtk_toggle_button_new_with_label(_(label));
  gtk_widget_set_tooltip_text(button, tooltip);
  g_signal_connect(G_OBJECT(button), "toggled", G_CALLBACK(_pick_toggled), self);
  dt_action_define_iop(self, NULL, label, button, &dt_action_def_toggle);
  return button;
}

void gui_init(dt_iop_module_t *self)
{
  dt_iop_depthmask_gui_data_t *g = IOP_GUI_ALLOC(depthmask);
  self->widget = dt_gui_vbox();

  g->info = dt_ui_label_new("");
  gtk_widget_set_tooltip_text
    (g->info,
     _("distances in the photo, stored in its .dtdata sidecar.\n"
       "they stay valid when the photo is cropped, rotated or corrected"));
  dt_gui_box_add(self->widget, g->info);

  g->analyze = dt_iop_button_new(self, N_("analyze"), G_CALLBACK(_analyze_clicked),
                                 FALSE, 0, 0, NULL, 0, self->widget);
  gtk_widget_set_tooltip_text
    (g->analyze,
     _("estimate the distances with an AI model, which runs in the\n"
       "background and can take a while, or use the depth map that\n"
       "relight or another instance already has"));

  g->show_mask = TRUE;
  g->show = gtk_toggle_button_new_with_label(_("show mask"));
  gtk_toggle_button_set_active(GTK_TOGGLE_BUTTON(g->show), TRUE);
  gtk_widget_set_tooltip_text
    (g->show,
     _("show the mask over the image while this module has the focus.\n"
       "to use it, pick this module as the raster mask of another one"));
  g_signal_connect(G_OBJECT(g->show), "toggled", G_CALLBACK(_show_toggled), self);
  dt_action_define_iop(self, NULL, N_("show mask"), g->show, &dt_action_def_toggle);
  dt_gui_box_add(self->widget, g->show);

  gtk_widget_set_tooltip_text
    (dt_bauhaus_combobox_from_params(self, "sky"),
     _("what to do with the sky and other pixels without a surface"));

  GtkWidget *const main_box = self->widget;
  g->distances = self->widget = dt_gui_vbox();

  g->pick_near = _pick_button(self, N_("pick nearest"),
                              _("then click the image to begin the mask\n"
                                "at the distance there"));
  g->pick_far = _pick_button(self, N_("pick farthest"),
                             _("then click the image to end the mask\n"
                               "at the distance there"));
  dt_gui_box_add(self->widget,
                 dt_gui_hbox(dt_gui_expand(g->pick_near), dt_gui_expand(g->pick_far)));

  g->nearest = _distance_slider(self, "nearest",
                                _("where the mask begins.\n"
                                  "0% is the nearest surface in the photo"));
  g->farthest = _distance_slider(self, "farthest",
                                 _("where the mask ends.\n"
                                   "100% is the farthest surface in the photo"));
  g->soft_near = _distance_slider(self, "soft_near",
                                  _("how gradually the mask fades out towards the viewer"));
  g->soft_far = _distance_slider(self, "soft_far",
                                 _("how gradually the mask fades out into the distance"));

  self->widget = main_box;
  // only its children follow gtk_widget_show_all(), see gui_changed()
  gtk_widget_show_all(g->distances);
  gtk_widget_set_no_show_all(g->distances, TRUE);
  dt_gui_box_add(self->widget, g->distances);
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
