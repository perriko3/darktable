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

#include "common/ai/geometry.h"
#include "ai/backend.h"
#include "common/ai_models.h"
#include "common/darktable.h"
#include "common/geometry_map.h"
#include "common/math.h"
#include "common/mipmap_cache.h"
#include "develop/develop.h"
#include "develop/imageop.h"
#include "develop/pixelpipe_hb.h"

#include <math.h>
#include <string.h>

// MoGe cuts its input into 3600 patches, in as many rows and columns as fit
// the aspect ratio, and predicts 16 x 16 pixels for each. an input of any other
// size is resized inside the model without a filter, which costs accuracy
#define MODEL_PATCHES 3600
#define PATCH_SIZE 16
// long side of the render, which is then reduced to the size above with a
// better filter than the pipe has when it renders small
#define RENDER_SIZE 3000

char *dt_ai_geometry_model(void)
{
  if(!dt_ai_registry_is_enabled()) return NULL;
  dt_ai_environment_t *env = dt_ai_registry_get_env();
  if(!env) return NULL;

  char *active = dt_ai_models_get_active_for_task("geometry");
  if(active && dt_ai_get_model_info_by_id(env, active)) return active;
  g_free(active);

  // models installed by hand are not made active for their task
  const int count = dt_ai_get_model_count(env);
  for(int i = 0; i < count; i++)
  {
    const dt_ai_model_info_t *info = dt_ai_get_model_info_by_index(env, i);
    if(info && !g_strcmp0(info->task_type, "geometry")) return g_strdup(info->id);
  }
  return NULL;
}

// what moves pixels away from where the camera saw them, or draws over them.
// the modules kept only bring the sensor data into an upright frame
static gboolean _leaves_frame(const dt_iop_module_t *module)
{
  if(dt_iop_module_is(module, "rawprepare")
     || dt_iop_module_is(module, "rotatepixels")
     || dt_iop_module_is(module, "scalepixels")
     || dt_iop_module_is(module, "flip"))
    return FALSE;
  return (module->operation_tags() & (IOP_TAG_DISTORT | IOP_TAG_DECORATION))
         || dt_iop_module_is(module, "overlay")
         || dt_iop_module_is(module, "relight3d");
}

typedef struct _frame_t
{
  int width, height;
  float *rgb;           // 3 planes, sRGB encoded in [0,1]: the model's input
  int map_width, map_height;
  float to_frame[6];    // pixel of the stored map to pixel of the frame
} _frame_t;

// one axis of a resize with a Lanczos filter as wide as the reduction, from
// n_in to n_out pixels covering the same extent. pixels are step apart, lines
// line_in and line_out. dt_interpolation_resample() scales both axes alike,
// which cannot reach whole patches without cutting off an edge
static gboolean _resize_axis(const float *const restrict in,
                             float *const restrict out,
                             const int n_in,
                             const int n_out,
                             const size_t step,
                             const size_t line_in,
                             const size_t line_out,
                             const int lines)
{
  const double ratio = (double)n_in / n_out;
  const double support = 3.0 * MAX(ratio, 1.0);
  const int taps = 2 * (int)ceil(support) + 1;
  float *const weights = g_try_malloc_n((size_t)n_out * taps, sizeof(float));
  int *const first = g_try_malloc_n(n_out, sizeof(int));
  if(weights && first)
  {
    for(int i = 0; i < n_out; i++)
    {
      const double center = (i + 0.5) * ratio - 0.5;
      first[i] = (int)ceil(center - support);
      double sum = 0.0;
      for(int pass = 0; pass < 2; pass++)
        for(int t = 0; t < taps; t++)
        {
          const double x = M_PI * (first[i] + t - center) / MAX(ratio, 1.0);
          const int source = first[i] + t;
          const double w = source < 0 || source >= n_in || fabs(x) >= 3.0 * M_PI ? 0.0
            : fabs(x) < 1e-9 ? 1.0
            : 3.0 * sin(x) * sin(x / 3.0) / (x * x);
          if(pass == 0) sum += w;
          else weights[(size_t)i * taps + t] = w / sum;
        }
    }

    DT_OMP_FOR()
    for(int l = 0; l < lines; l++)
      for(int i = 0; i < n_out; i++)
      {
        const float *const w = weights + (size_t)i * taps;
        const int from = MAX(0, -first[i]);
        const int to = MIN(taps, n_in - first[i]);
        float acc = 0.0f;
        for(int t = from; t < to; t++)
          acc += w[t] * in[l * line_in + (first[i] + t) * step];
        out[l * line_out + i * step] = acc;
      }
  }
  const gboolean ok = weights && first;
  g_free(weights);
  g_free(first);
  return ok;
}

// RGBA pixels to the model's input: 3 planes in [0,1] of another size
static float *_model_input(const float *const restrict rgba,
                           const int width,
                           const int height,
                           const int out_width,
                           const int out_height)
{
  const size_t npixels = (size_t)width * height;
  const size_t nout = (size_t)out_width * out_height;
  float *const restrict plane = dt_alloc_align_float(npixels);
  float *const restrict wide = dt_alloc_align_float((size_t)out_width * height);
  float *const restrict out = dt_alloc_align_float(3 * nout);
  gboolean ok = plane && wide && out;
  for(int c = 0; ok && c < 3; c++)
  {
    DT_OMP_FOR()
    for(size_t k = 0; k < npixels; k++) plane[k] = CLIP(rgba[4 * k + c]);
    ok = _resize_axis(plane, wide, width, out_width, 1, width, out_width, height)
         && _resize_axis(wide, out + c * nout, height, out_height, out_width, 1, 1, out_width);
  }
  dt_free_align(plane);
  dt_free_align(wide);
  if(!ok)
  {
    dt_free_align(out);
    return NULL;
  }
  DT_OMP_FOR()
  for(size_t k = 0; k < 3 * nout; k++) out[k] = CLIP(out[k]);
  return out;
}

static gboolean _render_frame(const dt_imgid_t imgid, _frame_t *frame)
{
  gboolean ok = FALSE;
  dt_develop_t dev;
  dt_dev_init(&dev, FALSE);
  dt_dev_load_image(&dev, imgid);

  dt_mipmap_buffer_t buf;
  dt_mipmap_cache_get(&buf, imgid, DT_MIPMAP_FULL, DT_MIPMAP_BLOCKING, 'r');

  dt_dev_pixelpipe_t pipe;
  if(!buf.buf || !buf.width || !buf.height
     || !dt_dev_pixelpipe_init_export(&pipe, dev.image_storage.width,
                                      dev.image_storage.height,
                                      IMAGEIO_RGB | IMAGEIO_FLOAT, FALSE))
  {
    dt_print(DT_DEBUG_AI, "[geometry] cannot load image %d", imgid);
    dt_mipmap_cache_release(&buf);
    dt_dev_cleanup(&dev);
    return FALSE;
  }

  dt_dev_pixelpipe_set_icc(&pipe, DT_COLORSPACE_SRGB, NULL, DT_INTENT_PERCEPTUAL);
  dt_dev_pixelpipe_set_input(&pipe, &dev, (float *)buf.buf,
                             buf.width, buf.height, buf.iscale);
  dt_dev_pixelpipe_create_nodes(&pipe, &dev);
  dt_dev_pixelpipe_synch_all(&pipe, &dev);

  for(GList *n = pipe.nodes; n; n = g_list_next(n))
  {
    dt_dev_pixelpipe_iop_t *piece = n->data;
    if(_leaves_frame(piece->module)) piece->enabled = FALSE;
  }

  dt_dev_pixelpipe_get_dimensions(&pipe, &dev, pipe.iwidth, pipe.iheight,
                                  &pipe.processed_width, &pipe.processed_height);

  const int pw = pipe.processed_width, ph = pipe.processed_height;
  const double scale = fmin(1.0, (double)RENDER_SIZE / MAX(1, MAX(pw, ph)));
  const int width = scale * pw, height = scale * ph;

  // the kept modules only shift, turn and mirror, so three corners of the
  // input tell where all of it went
  float corner[6] = { 0.0f, 0.0f, pipe.iwidth, 0.0f, 0.0f, pipe.iheight };
  if(width > 0 && height > 0
     && dt_dev_distort_transform_plus(&dev, &pipe, 0, DT_DEV_TRANSFORM_DIR_ALL, corner, 3)
     && !dt_dev_pixelpipe_process_no_gamma(&pipe, &dev, 0, 0, width, height, scale)
     && pipe.backbuf)
  {
    const double aspect = (double)width / height;
    frame->width = PATCH_SIZE * MAX(1, (int)lround(sqrt(MODEL_PATCHES * aspect)));
    frame->height = PATCH_SIZE * MAX(1, (int)lround(sqrt(MODEL_PATCHES / aspect)));

    // the pipe puts pixel j of a render at j / scale, the resize above
    // maps edge to edge
    const float sx = (float)frame->width / width, sy = (float)frame->height / height;
    const float ux = sx * scale * (corner[2] - corner[0]);
    const float uy = sy * scale * (corner[3] - corner[1]);
    const float vx = sx * scale * (corner[4] - corner[0]);
    const float vy = sy * scale * (corner[5] - corner[1]);
    frame->map_width = MAX(1, (int)lroundf(hypotf(ux, uy)));
    frame->map_height = MAX(1, (int)lroundf(hypotf(vx, vy)));
    frame->to_frame[0] = ux / frame->map_width;
    frame->to_frame[1] = vx / frame->map_height;
    frame->to_frame[2] = sx * (scale * corner[0] + 0.5f) - 0.5f;
    frame->to_frame[3] = uy / frame->map_width;
    frame->to_frame[4] = vy / frame->map_height;
    frame->to_frame[5] = sy * (scale * corner[1] + 0.5f) - 0.5f;

    frame->rgb = _model_input((const float *)pipe.backbuf, width, height,
                              frame->width, frame->height);
    ok = frame->rgb != NULL;
  }

  dt_dev_pixelpipe_cleanup(&pipe);
  dt_mipmap_cache_release(&buf);
  dt_dev_cleanup(&dev);
  return ok;
}

enum
{
  OUT_POINTS,
  OUT_NORMAL,
  OUT_MASK,
  OUT_SCALE,
  OUT_COUNT
};

static gboolean _run_model(dt_ai_environment_t *env,
                           const char *model_id,
                           const dt_ai_provider_t provider,
                           const _frame_t *frame,
                           float *out[OUT_COUNT])
{
  dt_ai_context_t *ctx = dt_ai_load_model(env, model_id, NULL, provider);
  if(!ctx) return FALSE;

  const int64_t w = frame->width, h = frame->height;
  int64_t in_shape[4] = { 1, 3, h, w };
  dt_ai_tensor_t input = { .data = frame->rgb, .type = DT_AI_FLOAT,
                           .shape = in_shape, .ndim = 4 };
  int64_t shape[OUT_COUNT][4] = { { 1, h, w, 3 }, { 1, h, w, 3 }, { 1, h, w }, { 1 } };
  const int ndim[OUT_COUNT] = { 4, 4, 3, 1 };
  dt_ai_tensor_t outputs[OUT_COUNT];
  for(int i = 0; i < OUT_COUNT; i++)
    outputs[i] = (dt_ai_tensor_t){ .data = NULL, .type = DT_AI_FLOAT,
                                   .shape = shape[i], .ndim = ndim[i] };

  const double start = dt_get_wtime();
  gboolean ok = dt_ai_get_output_count(ctx) == OUT_COUNT
                && dt_ai_run(ctx, &input, 1, outputs, OUT_COUNT) == 0;
  dt_print(DT_DEBUG_AI, "[geometry] %s on %dx%d: %s in %.1fs", model_id,
           frame->width, frame->height, ok ? "done" : "failed", dt_get_wtime() - start);

  // the shapes now are what the model really returned
  for(int i = OUT_POINTS; ok && i <= OUT_MASK; i++)
    ok = outputs[i].data && outputs[i].ndim == ndim[i]
         && shape[i][0] == 1 && shape[i][1] == h && shape[i][2] == w
         && (ndim[i] < 4 || shape[i][3] == 3);

  for(int i = 0; i < OUT_COUNT; i++)
  {
    out[i] = ok ? outputs[i].data : NULL;
    if(!ok) g_free(outputs[i].data);
  }
  dt_ai_unload_model(ctx);
  return ok;
}

gboolean dt_ai_geometry_analyze(const dt_imgid_t imgid,
                                dt_ai_geometry_t *result,
                                const char **error)
{
  memset(result, 0, sizeof(*result));
  *error = NULL;

  char *model_id = dt_ai_geometry_model();
  if(!model_id)
  {
    *error = _("no AI model for geometry is installed");
    return FALSE;
  }

  _frame_t frame = { 0 };
  if(!_render_frame(imgid, &frame))
  {
    *error = _("cannot render the image for analysis");
    g_free(model_id);
    return FALSE;
  }

  dt_ai_environment_t *env = dt_ai_registry_get_env();
  float *out[OUT_COUNT] = { NULL };
  gboolean ok = _run_model(env, model_id, DT_AI_PROVIDER_CONFIGURED, &frame, out);
  if(!ok) ok = _run_model(env, model_id, DT_AI_PROVIDER_CPU, &frame, out);
  dt_free_align(frame.rgb);
  if(!ok) *error = _("the geometry model failed to run");

  dt_geometry_map_t *map = NULL, *stored = NULL;
  float *plane = NULL;
  float fx = 0.0f, fy = 0.0f;
  if(ok)
  {
    map = dt_geometry_map_from_model(out[OUT_POINTS], out[OUT_NORMAL], out[OUT_MASK],
                                     frame.width, frame.height, &fx, &fy);
    stored = dt_geometry_map_resample(map, frame.map_width, frame.map_height,
                                      frame.to_frame);
    plane = stored
      ? dt_geometry_map_encode(stored, &result->log_near, &result->log_far)
      : NULL;
    if(!plane) *error = _("no surfaces were found in this image");
  }
  for(int i = 0; i < OUT_COUNT; i++) g_free(out[i]);

  if(plane)
  {
    // frame pixel i is seen under ((i + 0.5) / size - 0.5) / focal, and y up
    const float *const m = frame.to_frame;
    const float sx = 1.0f / (frame.width * fx);
    const float sy = -1.0f / (frame.height * fy);
    result->ray[0] = m[0] * frame.map_width * sx;
    result->ray[1] = m[1] * frame.map_height * sx;
    result->ray[2] = (m[2] + 0.5f - 0.5f * frame.width) * sx;
    result->ray[3] = m[3] * frame.map_width * sy;
    result->ray[4] = m[4] * frame.map_height * sy;
    result->ray[5] = (m[5] + 0.5f - 0.5f * frame.height) * sy;

    dt_print(DT_DEBUG_AI, "[geometry] focal %.4f x %.4f, depth %.3f to %.3f, map %dx%d",
             fx, fy, expf(result->log_near), expf(result->log_far),
             stored->width, stored->height);

    if(!dt_dtdata_write_gray(imgid, DT_DTDATA_KIND_DEPTH, DT_DTDATA_ORIGIN_REGENERABLE,
                             model_id, plane, stored->width, 3 * stored->height, 16,
                             &result->ref))
      *error = _("cannot write the geometry sidecar for this image");
  }

  dt_free_align(plane);
  dt_geometry_map_unref(stored);
  dt_geometry_map_unref(map);
  g_free(model_id);
  return *error == NULL;
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
