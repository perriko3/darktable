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

#include "common/geometry_map.h"
#include "common/darktable.h"
#include "common/math.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>

// the camera is fitted on a coarse grid, as MoGe's own recover_focal_shift()
#define FIT_GRID 64
// codes of the stored depth: 0 is no surface
#define DEPTH_CODES 65534.0f

typedef struct _shared_map_t
{
  dt_geometry_map_t map; // first, so a map pointer is a pointer to this
  gint refs;
} _shared_map_t;

dt_geometry_map_t *dt_geometry_map_new(const int width, const int height)
{
  if(width <= 0 || height <= 0) return NULL;
  _shared_map_t *s = calloc(1, sizeof(_shared_map_t));
  if(!s) return NULL;
  s->refs = 1;
  s->map.width = width;
  s->map.height = height;
  s->map.depth = dt_alloc_align_float((size_t)width * height);
  s->map.normal = dt_alloc_align_float((size_t)3 * width * height);
  if(!s->map.depth || !s->map.normal)
  {
    dt_geometry_map_unref(&s->map);
    return NULL;
  }
  return &s->map;
}

dt_geometry_map_t *dt_geometry_map_ref(dt_geometry_map_t *map)
{
  if(map) g_atomic_int_inc(&((_shared_map_t *)map)->refs);
  return map;
}

void dt_geometry_map_unref(dt_geometry_map_t *map)
{
  if(!map || !g_atomic_int_dec_and_test(&((_shared_map_t *)map)->refs)) return;
  dt_free_align(map->depth);
  dt_free_align(map->normal);
  free(map);
}

typedef struct _fit_point_t
{
  double x, y, z, u, v;
} _fit_point_t;

// the squared error at a shift, with the focal that is best for it. slope
// and curvature are those of the Gauss-Newton step, wanted only when given
static double _fit_error(const _fit_point_t *const pts,
                         const int n,
                         const double shift,
                         double *focal,
                         double *slope,
                         double *curvature)
{
  double qu = 0.0, qq = 0.0, dqu = 0.0, qdq = 0.0;
  for(int i = 0; i < n; i++)
  {
    const _fit_point_t *p = &pts[i];
    const double iz = 1.0 / (p->z + shift);
    const double qx = p->x * iz, qy = p->y * iz;
    qu += qx * p->u + qy * p->v;
    qq += qx * qx + qy * qy;
    dqu -= (qx * p->u + qy * p->v) * iz;
    qdq -= (qx * qx + qy * qy) * iz;
  }
  if(!(qq > 0.0) || !isfinite(qq)) return INFINITY;
  const double f = qu / qq;
  const double df = (dqu - 2.0 * f * qdq) / qq;

  double error = 0.0, g = 0.0, h = 0.0;
  for(int i = 0; i < n; i++)
  {
    const _fit_point_t *p = &pts[i];
    const double iz = 1.0 / (p->z + shift);
    const double qx = p->x * iz, qy = p->y * iz;
    const double rx = f * qx - p->u, ry = f * qy - p->v;
    const double k = df - f * iz;
    error += rx * rx + ry * ry;
    g += k * (qx * rx + qy * ry);
    h += k * k * (qx * qx + qy * qy);
  }
  *focal = f;
  if(slope) *slope = g;
  if(curvature) *curvature = h;
  return isfinite(error) ? error : INFINITY;
}

gboolean dt_geometry_solve_focal_shift(const float *const points,
                                       const float *const mask,
                                       const int width,
                                       const int height,
                                       float *focal,
                                       float *shift)
{
  _fit_point_t *pts = g_try_malloc_n(FIT_GRID * FIT_GRID, sizeof(_fit_point_t));
  if(!pts) return FALSE;

  const double diagonal = hypot(width, height);
  int n = 0;
  for(int j = 0; j < FIT_GRID; j++)
    for(int i = 0; i < FIT_GRID; i++)
    {
      const int x = i * width / FIT_GRID;
      const int y = j * height / FIT_GRID;
      const size_t k = (size_t)y * width + x;
      const float *const p = points + 3 * k;
      if(!(mask[k] > 0.5f) || !isfinite(p[0]) || !isfinite(p[1]) || !isfinite(p[2]))
        continue;
      pts[n++] = (_fit_point_t){ p[0], p[1], p[2],
                                 (2 * x + 1 - width) / diagonal,
                                 (2 * y + 1 - height) / diagonal };
    }

  double f = 0.0, s = 0.0, g = 0.0, h = 0.0;
  double error = n > 1 ? _fit_error(pts, n, s, &f, &g, &h) : INFINITY;
  double damping = 1e-3;
  for(int iter = 0; iter < 100 && isfinite(error) && h > 0.0; iter++)
  {
    const double next = s - g / (h * (1.0 + damping));
    double nf = 0.0, ng = 0.0, nh = 0.0;
    const double nerror = _fit_error(pts, n, next, &nf, &ng, &nh);
    if(nerror < error)
    {
      const gboolean done = error - nerror <= 1e-10 * error;
      s = next;
      f = nf;
      g = ng;
      h = nh;
      error = nerror;
      damping *= 0.1;
      if(done) break;
    }
    else
    {
      damping *= 10.0;
      if(damping > 1e12) break;
    }
  }
  g_free(pts);

  *focal = f;
  *shift = s;
  return isfinite(error) && isfinite(s) && isfinite(f) && f > 0.0;
}

static int _compare_floats(const void *a, const void *b)
{
  const float x = *(const float *)a, y = *(const float *)b;
  return (x > y) - (x < y);
}

dt_geometry_map_t *dt_geometry_map_from_model(const float *const points,
                                              const float *const normal,
                                              const float *const mask,
                                              const int width,
                                              const int height,
                                              float *fx,
                                              float *fy)
{
  float focal = 0.0f, shift = 0.0f;
  if(!dt_geometry_solve_focal_shift(points, mask, width, height, &focal, &shift))
    return NULL;

  const size_t npixels = (size_t)width * height;
  dt_geometry_map_t *map = dt_geometry_map_new(width, height);
  float *sorted = dt_alloc_align_float(npixels);
  if(!map || !sorted)
  {
    dt_geometry_map_unref(map);
    dt_free_align(sorted);
    return NULL;
  }

  size_t valid = 0;
  for(size_t k = 0; k < npixels; k++)
  {
    const float z = points[3 * k + 2] + shift;
    // the model looks down +z with y down: turn it towards the viewer
    const float n[3] = { normal[3 * k], -normal[3 * k + 1], -normal[3 * k + 2] };
    const float len = sqrtf(sqf(n[0]) + sqf(n[1]) + sqf(n[2]));
    const gboolean ok = mask[k] > 0.5f && z > 0.0f && isfinite(z)
                        && len > 0.0f && isfinite(len);
    map->depth[k] = ok ? z : 0.0f;
    for(int c = 0; c < 3; c++)
      map->normal[3 * k + c] = ok ? n[c] / len : (c == 2 ? 1.0f : 0.0f);
    if(ok) sorted[valid++] = z;
  }

  if(valid == 0)
  {
    dt_geometry_map_unref(map);
    dt_free_align(sorted);
    return NULL;
  }
  qsort(sorted, valid, sizeof(float), _compare_floats);
  const float scale = 1.0f / sorted[(valid - 1) / 2];
  dt_free_align(sorted);

  DT_OMP_FOR()
  for(size_t k = 0; k < npixels; k++)
    map->depth[k] *= scale;

  // relative to the half diagonal, now to the full width and height
  *fx = 0.5f * focal * hypotf(width, height) / width;
  *fy = 0.5f * focal * hypotf(width, height) / height;
  return map;
}

dt_geometry_map_t *dt_geometry_map_resample(const dt_geometry_map_t *map,
                                            const int width,
                                            const int height,
                                            const float m[6])
{
  dt_geometry_map_t *out = map ? dt_geometry_map_new(width, height) : NULL;
  if(!out) return NULL;

  DT_OMP_FOR(collapse(2))
  for(int y = 0; y < height; y++)
    for(int x = 0; x < width; x++)
    {
      const size_t k = (size_t)y * width + x;
      const float sx = m[0] * x + m[1] * y + m[2];
      const float sy = m[3] * x + m[4] * y + m[5];
      // a mirrored grid can be up to one pixel off: that reads the edge
      const gboolean inside = sx > -1.5f && sy > -1.5f
                              && sx < map->width + 0.5f && sy < map->height + 0.5f;
      const int ix = inside ? CLAMP((int)lroundf(sx), 0, map->width - 1) : 0;
      const int iy = inside ? CLAMP((int)lroundf(sy), 0, map->height - 1) : 0;
      const size_t s = (size_t)iy * map->width + ix;
      out->depth[k] = inside ? map->depth[s] : 0.0f;
      for(int c = 0; c < 3; c++)
        out->normal[3 * k + c] = inside ? map->normal[3 * s + c] : (c == 2 ? 1.0f : 0.0f);
    }
  return out;
}

float *dt_geometry_map_encode(const dt_geometry_map_t *map,
                              float *log_near,
                              float *log_far)
{
  const size_t npixels = (size_t)map->width * map->height;
  float near = FLT_MAX, far = 0.0f;
  for(size_t k = 0; k < npixels; k++)
    if(map->depth[k] > 0.0f)
    {
      near = MIN(near, map->depth[k]);
      far = MAX(far, map->depth[k]);
    }
  if(!(far > 0.0f)) return NULL;

  float *plane = dt_alloc_align_float(3 * npixels);
  if(!plane) return NULL;

  const float lo = logf(near);
  const float hi = logf(far);
  const float range = MAX(hi - lo, 1e-6f);
  *log_near = lo;
  *log_far = hi;

  DT_OMP_FOR()
  for(size_t k = 0; k < npixels; k++)
  {
    const float z = map->depth[k];
    plane[k] = z > 0.0f
      ? (1.0f + roundf(DEPTH_CODES * CLIP((logf(z) - lo) / range))) / 65535.0f
      : 0.0f;

    // the unit sphere folded onto a square
    const float *const n = map->normal + 3 * k;
    const float l1 = fabsf(n[0]) + fabsf(n[1]) + fabsf(n[2]);
    float u = l1 > 0.0f ? n[0] / l1 : 0.0f;
    float v = l1 > 0.0f ? n[1] / l1 : 0.0f;
    if(n[2] < 0.0f)
    {
      const float fu = copysignf(1.0f - fabsf(v), u);
      v = copysignf(1.0f - fabsf(u), v);
      u = fu;
    }
    plane[npixels + k] = 0.5f * u + 0.5f;
    plane[2 * npixels + k] = 0.5f * v + 0.5f;
  }
  return plane;
}

dt_geometry_map_t *dt_geometry_map_decode(const float *const plane,
                                          const int width,
                                          const int plane_height,
                                          const float log_near,
                                          const float log_far)
{
  if(!plane || plane_height % 3 || !isfinite(log_near) || !isfinite(log_far))
    return NULL;
  dt_geometry_map_t *map = dt_geometry_map_new(width, plane_height / 3);
  if(!map) return NULL;

  const size_t npixels = (size_t)map->width * map->height;
  const float range = MAX(log_far - log_near, 1e-6f);
  DT_OMP_FOR()
  for(size_t k = 0; k < npixels; k++)
  {
    const float code = roundf(plane[k] * 65535.0f);
    map->depth[k] = code > 0.0f
      ? expf(log_near + range * (code - 1.0f) / DEPTH_CODES)
      : 0.0f;

    const float u = 2.0f * plane[npixels + k] - 1.0f;
    const float v = 2.0f * plane[2 * npixels + k] - 1.0f;
    const float z = 1.0f - fabsf(u) - fabsf(v);
    const float x = z < 0.0f ? copysignf(1.0f - fabsf(v), u) : u;
    const float y = z < 0.0f ? copysignf(1.0f - fabsf(u), v) : v;
    const float ilen = 1.0f / sqrtf(sqf(x) + sqf(y) + sqf(z));
    map->normal[3 * k] = x * ilen;
    map->normal[3 * k + 1] = y * ilen;
    map->normal[3 * k + 2] = z * ilen;
  }
  return map;
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
