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
#include "control/control.h"
#include "control/jobs.h"
#include "develop/develop.h"
#include "develop/imageop.h"
#include "develop/imageop_gui.h"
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

  // the lights, one array per property as the widget helpers address
  // elements of plain arrays only. vectors are in the space of
  // dt_geometry_map_t, anchors relative to the size of the pipe input
  dt_iop_relight3d_type_t type[RELIGHT3D_LIGHTS]; // $DEFAULT: DT_RELIGHT3D_NONE $DESCRIPTION: "type"
  gboolean enabled[RELIGHT3D_LIGHTS];  // $DEFAULT: TRUE $DESCRIPTION: "enabled"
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
  float position_x[RELIGHT3D_LIGHTS];  // $DEFAULT: 0.0
  float position_y[RELIGHT3D_LIGHTS];  // $DEFAULT: 0.0
  float position_z[RELIGHT3D_LIGHTS];  // $DEFAULT: 0.0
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

typedef struct dt_iop_relight3d_gui_data_t
{
  GtkWidget *info;
  GtkWidget *analyze;
  GtkWidget *view_mode;
  _view_t view;   // also read by the pipes, under the gui lock
} dt_iop_relight3d_gui_data_t;

// the decoded geometry, shared by all pipes of this instance
typedef struct _cache_t
{
  dt_pthread_mutex_t lock;
  dt_hash_t hash;
  dt_geometry_map_t *map; // NULL with a valid hash: reading it failed
  guint generation;       // of the sidecars when it failed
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
  return IOP_FLAGS_ONE_INSTANCE | IOP_FLAGS_UNSAFE_COPY;
}

dt_iop_colorspace_type_t default_colorspace(dt_iop_module_t *self,
                                            dt_dev_pixelpipe_t *pipe,
                                            dt_dev_pixelpipe_iop_t *piece)
{
  return IOP_CS_RGB;
}

// the geometry p refers to for an image, NULL if it is missing. the caller
// owns a reference
static dt_geometry_map_t *_get_map(dt_iop_module_t *self,
                                   const dt_iop_relight3d_params_t *p,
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

// where the pixels of roi sit in the pipe input, relative to its size: two
// floats per point of a grid with cells of *step pixels, *gw points wide
static float *_input_grid(dt_iop_module_t *self,
                          const dt_dev_pixelpipe_iop_t *piece,
                          const dt_iop_roi_t *roi,
                          int *step,
                          int *gw)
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

  const float iw = 1.0f / piece->pipe->iwidth;
  const float ih = 1.0f / piece->pipe->iheight;
  DT_OMP_FOR()
  for(size_t k = 0; k < (size_t)w * h; k++)
  {
    points[2 * k] *= iw;
    points[2 * k + 1] *= ih;
  }
  *step = grid;
  *gw = w;
  return points;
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

  int step = 1, gw = 0;
  dt_geometry_map_t *map = _get_map(self, d, piece->pipe->image.id);
  float *points = map ? _input_grid(self, piece, roi, &step, &gw) : NULL;
  if(points)
  {
    const int mw = map->width, mh = map->height;
    DT_OMP_FOR()
    for(int j = 0; j < roi->height; j++)
      for(int i = 0; i < roi->width; i++)
      {
        const float *const cell = points + 2 * ((size_t)(j / step) * gw + i / step);
        const float fx = (float)(i % step) / step, fy = (float)(j % step) / step;
        float uv[2];
        for(int c = 0; c < 2; c++)
          uv[c] = (1.0f - fy) * ((1.0f - fx) * cell[c] + fx * cell[2 + c])
                  + fy * ((1.0f - fx) * cell[2 * gw + c] + fx * cell[2 * gw + 2 + c]);

        // map pixel x lies at x / width, as pixels do all over the pipe
        const float x = uv[0] * mw, y = uv[1] * mh;
        if(!(x > -1.0f && y > -1.0f && x < mw && y < mh)) continue;
        const int x0 = floorf(x), y0 = floorf(y);
        float *const pixel = out + 4 * ((size_t)j * roi->width + i);
        for(int n = 0; n < 4; n++)
        {
          const int nx = x0 + (n & 1), ny = y0 + (n >> 1);
          const float weight = ((n & 1) ? x - x0 : 1.0f - (x - x0))
                               * ((n >> 1) ? y - y0 : 1.0f - (y - y0));
          dt_aligned_pixel_t color;
          _view_color(map, (size_t)CLAMP(ny, 0, mh - 1) * mw + CLAMP(nx, 0, mw - 1),
                      view, d->log_near, d->log_far, color);
          for_each_channel(c) pixel[c] += weight * color[c];
        }
      }
  }
  dt_free_align(points);
  dt_geometry_map_unref(map);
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
    dt_iop_image_copy_by_size(ovoid, ivoid, roi_out->width, roi_out->height, 4);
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

  const size_t region[2] = { roi_out->width, roi_out->height };
  return dt_opencl_enqueue_copy_image(piece->pipe->devid, dev_in, dev_out,
                                      CLIMG_ORIGIN, CLIMG_ORIGIN, region);
}
#endif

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
  const dt_iop_relight3d_gui_data_t *g = self->gui_data;
  if(g && g->view != VIEW_NONE)
    dt_dev_reprocess_center(self->dev, self->iop_order);
}

void gui_reset(dt_iop_module_t *self)
{
  _reset_view(self);
}

void change_image(dt_iop_module_t *self)
{
  _reset_view(self);
}

void gui_update(dt_iop_module_t *self)
{
  _update_info(self);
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
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
