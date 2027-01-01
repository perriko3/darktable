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

/*
 * Tests of common/geometry_map.c on scenes whose camera is known.
 */

#include <math.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include <cmocka.h>

#include "common/darktable.h"
#include "common/geometry_map.h"
#include "common/math.h"

#define W 192
#define H 128

typedef struct scene_t
{
  float points[3 * W * H];
  float normal[3 * W * H];
  float mask[W * H];
  float depth[W * H]; // what the camera is really away from the surface
} scene_t;

// a ball in front of a slanted floor under a sky, seen by a camera with
// focal lengths fx and fy, the way a model reports it: depth is off by shift
static void _make_scene(scene_t *s, const float fx, const float fy, const float shift)
{
  for(int y = 0; y < H; y++)
    for(int x = 0; x < W; x++)
    {
      const size_t k = (size_t)y * W + x;
      const float rx = ((x + 0.5f) / W - 0.5f) / fx;
      const float ry = ((y + 0.5f) / H - 0.5f) / fy;
      float z = 0.0f, n[3] = { 0.0f, 0.0f, 0.0f };

      // floor: 0.8 below the camera, y points down
      if(ry > 0.05f)
      {
        z = 0.8f / ry;
        n[1] = -1.0f;
      }
      // ball of radius 0.5 at (0.2, 0.3, 3)
      const float a = rx * rx + ry * ry + 1.0f;
      const float b = 0.2f * rx + 0.3f * ry + 3.0f;
      const float c = 0.04f + 0.09f + 9.0f - 0.25f;
      const float disc = b * b - a * c;
      if(disc > 0.0f)
      {
        z = (b - sqrtf(disc)) / a;
        n[0] = (z * rx - 0.2f) / 0.5f;
        n[1] = (z * ry - 0.3f) / 0.5f;
        n[2] = (z - 3.0f) / 0.5f;
      }
      s->mask[k] = z > 0.0f ? 0.99f : 0.01f;
      s->depth[k] = z;
      s->points[3 * k] = z * rx;
      s->points[3 * k + 1] = z * ry;
      s->points[3 * k + 2] = z - shift;
      memcpy(s->normal + 3 * k, n, sizeof(n));
    }
}

static void test_recovers_camera(void **state)
{
  scene_t *s = malloc(sizeof(scene_t));
  const float cameras[][3] = { { 0.6f, 0.9f, 0.0f },
                               { 1.4f, 2.1f, 0.7f },
                               { 0.5f, 0.75f, -0.8f } };
  for(size_t i = 0; i < sizeof(cameras) / sizeof(cameras[0]); i++)
  {
    _make_scene(s, cameras[i][0], cameras[i][1], cameras[i][2]);
    float focal = 0.0f, shift = 0.0f, fx = 0.0f, fy = 0.0f;
    assert_true(dt_geometry_solve_focal_shift(s->points, s->mask, W, H, &focal, &shift));
    assert_true(fabsf(shift - cameras[i][2]) < 1e-3f);

    dt_geometry_map_t *map =
      dt_geometry_map_from_model(s->points, s->normal, s->mask, W, H, &fx, &fy);
    assert_non_null(map);
    assert_true(fabsf(fx / cameras[i][0] - 1.0f) < 1e-3f);
    assert_true(fabsf(fy / cameras[i][1] - 1.0f) < 1e-3f);

    // depth keeps its proportions, and normals now face the viewer, y up
    float scale = 0.0f;
    for(size_t k = 0; k < W * H; k++)
    {
      assert_int_equal(map->depth[k] > 0.0f, s->depth[k] > 0.0f);
      if(s->depth[k] <= 0.0f) continue;
      if(scale == 0.0f) scale = map->depth[k] / s->depth[k];
      assert_true(fabsf(map->depth[k] / (scale * s->depth[k]) - 1.0f) < 2e-3f);
      assert_true(fabsf(map->normal[3 * k + 1] + s->normal[3 * k + 1]) < 1e-3f);
      assert_true(fabsf(map->normal[3 * k + 2] + s->normal[3 * k + 2]) < 1e-3f);
    }
    dt_geometry_map_unref(map);
  }
  free(s);
}

static void test_rejects_empty_scene(void **state)
{
  scene_t *s = malloc(sizeof(scene_t));
  _make_scene(s, 0.6f, 0.9f, 0.0f);
  memset(s->mask, 0, sizeof(s->mask));
  float fx = 0.0f, fy = 0.0f;
  assert_null(dt_geometry_map_from_model(s->points, s->normal, s->mask, W, H, &fx, &fy));
  free(s);
}

static void test_storage_round_trip(void **state)
{
  scene_t *s = malloc(sizeof(scene_t));
  _make_scene(s, 0.6f, 0.9f, 0.3f);
  float fx = 0.0f, fy = 0.0f, lo = 0.0f, hi = 0.0f;
  dt_geometry_map_t *map =
    dt_geometry_map_from_model(s->points, s->normal, s->mask, W, H, &fx, &fy);
  assert_non_null(map);
  // a surface facing away has to survive too
  map->normal[0] = 0.6f;
  map->normal[1] = 0.0f;
  map->normal[2] = -0.8f;

  float *plane = dt_geometry_map_encode(map, &lo, &hi);
  assert_non_null(plane);
  // what 16-bit storage does to it
  for(size_t k = 0; k < 3 * W * H; k++)
  {
    assert_true(plane[k] >= 0.0f && plane[k] <= 1.0f);
    plane[k] = (uint16_t)(plane[k] * 65535.0f + 0.5f) / 65535.0f;
  }
  dt_geometry_map_t *back = dt_geometry_map_decode(plane, W, 3 * H, lo, hi);
  assert_non_null(back);
  assert_int_equal(back->width, W);
  assert_int_equal(back->height, H);
  for(size_t k = 0; k < W * H; k++)
  {
    if(map->depth[k] > 0.0f)
      assert_true(fabsf(back->depth[k] / map->depth[k] - 1.0f) < 1e-3f);
    else
      assert_true(back->depth[k] == 0.0f);
    for(int c = 0; c < 3; c++)
      assert_true(fabsf(back->normal[3 * k + c] - map->normal[3 * k + c]) < 1e-3f);
  }
  assert_null(dt_geometry_map_decode(plane, W, 3 * H + 1, lo, hi));
  dt_free_align(plane);
  dt_geometry_map_unref(back);
  dt_geometry_map_unref(map);
  free(s);
}

static void test_resample_turns(void **state)
{
  dt_geometry_map_t *map = dt_geometry_map_new(W, H);
  assert_non_null(map);
  for(int y = 0; y < H; y++)
    for(int x = 0; x < W; x++)
    {
      const size_t k = (size_t)y * W + x;
      map->depth[k] = 1.0f + k;
      for(int c = 0; c < 3; c++) map->normal[3 * k + c] = c;
    }
  // a quarter turn: x runs down the source, y from its right edge
  const float turn[6] = { 0.0f, -1.0f, W - 1.0f, 1.0f, 0.0f, 0.0f };
  dt_geometry_map_t *turned = dt_geometry_map_resample(map, H, W, turn);
  assert_non_null(turned);
  for(int y = 0; y < W; y++)
    for(int x = 0; x < H; x++)
      assert_true(turned->depth[(size_t)y * H + x]
                  == map->depth[(size_t)x * W + W - 1 - y]);

  // beyond the source there is no surface
  const float away[6] = { 1.0f, 0.0f, 2.0f * W, 0.0f, 1.0f, 0.0f };
  dt_geometry_map_t *none = dt_geometry_map_resample(map, W, H, away);
  assert_non_null(none);
  for(size_t k = 0; k < W * H; k++) assert_true(none->depth[k] == 0.0f);

  dt_geometry_map_unref(none);
  dt_geometry_map_unref(turned);
  dt_geometry_map_unref(map);
}

// a wall facing the camera at depth 2, seen with a focal length of 1
static const float wall_ray[6] = { 1.0f, 0.0f, -0.5f, 0.0f, -1.0f, 0.5f };

static dt_geometry_map_t *_make_wall(void)
{
  dt_geometry_map_t *map = dt_geometry_map_new(W, H);
  assert_non_null(map);
  for(size_t k = 0; k < W * H; k++)
  {
    // the top row is sky
    map->depth[k] = k < W ? 0.0f : 2.0f;
    map->normal[3 * k] = map->normal[3 * k + 1] = 0.0f;
    map->normal[3 * k + 2] = 1.0f;
  }
  return map;
}

static void test_surface(void **state)
{
  dt_geometry_map_t *map = _make_wall();
  float point[3], normal[3];
  assert_true(dt_geometry_map_surface(map, wall_ray, 0.75f, 0.25f, point, normal));
  assert_true(fabsf(point[0] - 0.5f) < 1e-5f);
  assert_true(fabsf(point[1] - 0.5f) < 1e-5f);
  assert_true(point[2] == -2.0f && normal[2] == 1.0f);

  // in the sky it is the nearest surface
  assert_true(dt_geometry_map_surface(map, wall_ray, 0.5f, 0.0f, point, normal));
  assert_true(fabsf(point[1] - 2.0f * (0.5f - 1.0f / H)) < 1e-5f);

  memset(map->depth, 0, sizeof(float) * W * H);
  assert_false(dt_geometry_map_surface(map, wall_ray, 0.5f, 0.5f, point, normal));
  dt_geometry_map_unref(map);
}

static void test_project(void **state)
{
  dt_geometry_map_t *map = _make_wall();
  // a camera that is turned and off center, as after flipping a photo
  const float turned[6] = { 0.1f, -0.9f, 0.45f, -1.2f, 0.05f, 0.5f };
  const float *const rays[2] = { wall_ray, turned };
  for(int r = 0; r < 2; r++)
    for(int y = 1; y < H; y += 9)
      for(int x = 0; x < W; x += 7)
      {
        const float u = (float)x / W, v = (float)y / H;
        float point[3], normal[3], pu, pv;
        assert_true(dt_geometry_map_surface(map, rays[r], u, v, point, normal));
        assert_true(dt_geometry_project(rays[r], point, &pu, &pv));
        assert_true(fabsf(pu - u) < 1e-5f && fabsf(pv - v) < 1e-5f);
      }
  float u, v;
  const float behind[3] = { 0.0f, 0.0f, 0.5f };
  assert_false(dt_geometry_project(wall_ray, behind, &u, &v));
  dt_geometry_map_unref(map);
}

static void test_shade_point_light(void **state)
{
  dt_geometry_map_t *map = _make_wall();
  const size_t center = (size_t)(H / 2) * W + W / 2;
  const size_t side = center + W / 4; // 0.5 to the right

  // 1 in front of the center of the wall
  dt_geometry_light_t light = { .color = { 1.0f, 2.0f, 0.0f },
                                .position = { 0.0f, 0.0f, -1.0f },
                                .falloff = 0.5f };
  dt_geometry_shading_t *s =
    dt_geometry_shade(map, wall_ray, &light, NULL, 1, 0.25f, 0.1f, 2.0f);
  assert_non_null(s);
  // attenuation is 1 / 1.5 and the wall faces the light and the camera
  assert_true(fabsf(s->gain[4 * center] - 2.0f * (0.25f + 1.0f / 1.5f)) < 1e-4f);
  assert_true(fabsf(s->gain[4 * center + 1] - 2.0f * (0.25f + 2.0f / 1.5f)) < 1e-4f);
  assert_true(fabsf(s->gain[4 * center + 2] - 2.0f * 0.25f) < 1e-4f);
  assert_true(fabsf(s->specular[4 * center] - 2.0f * 0.1f / 1.5f) < 1e-4f);
  // to the side by Lambert, at a squared distance of 1.25
  const float lambert = 1.0f / sqrtf(1.25f) / (1.0f + 0.5f * 1.25f);
  assert_true(fabsf(s->gain[4 * side] - 2.0f * (0.25f + lambert)) < 1e-4f);
  assert_true(s->specular[4 * side] < s->specular[4 * center]);
  // the sky stays as it is
  for(int c = 0; c < 4; c++)
    assert_true(s->gain[c] == 1.0f && s->specular[c] == 0.0f);
  dt_geometry_shading_unref(s);

  // from behind nothing arrives, unless the light wraps around
  light.position[2] = -3.0f;
  s = dt_geometry_shade(map, wall_ray, &light, NULL, 1, 0.0f, 1.0f, 1.0f);
  assert_non_null(s);
  assert_true(s->gain[4 * center] == 0.0f && s->specular[4 * center] == 0.0f);
  dt_geometry_shading_unref(s);
  light.position[0] = 2.0f;
  light.wrap = 1.0f;
  s = dt_geometry_shade(map, wall_ray, &light, NULL, 1, 0.0f, 1.0f, 1.0f);
  assert_non_null(s);
  assert_true(s->gain[4 * center] > 0.0f && s->specular[4 * center] == 0.0f);
  dt_geometry_shading_unref(s);

  // without a light and with all of the original, nothing changes
  s = dt_geometry_shade(map, wall_ray, NULL, NULL, 0, 1.0f, 1.0f, 1.0f);
  assert_non_null(s);
  for(size_t k = 0; k < 4 * W * H; k++)
    if(k % 4 != 3) assert_true(s->gain[k] == 1.0f && s->specular[k] == 0.0f);
  dt_geometry_shading_unref(s);
  dt_geometry_map_unref(map);
}

static void test_shade_light_types(void **state)
{
  dt_geometry_map_t *map = _make_wall();
  const size_t center = (size_t)(H / 2) * W + W / 2;
  const size_t side = center + W / 4; // 0.5 to the right

  // a spot 1 in front of the center, which sees side at 26.6 degrees
  dt_geometry_light_t lights[4] = {
    { .type = DT_GEOMETRY_LIGHT_SPOT, .color = { 1.0f, 1.0f, 1.0f },
      .position = { 0.0f, 0.0f, -1.0f }, .target = { 0.0f, 0.0f, -2.0f },
      .inner = 10.0f, .outer = 20.0f },
    { .type = DT_GEOMETRY_LIGHT_DIRECTIONAL, .color = { 1.0f, 1.0f, 1.0f },
      .position = { 3.0f, 0.0f, 0.0f }, .target = { 0.0f, 0.0f, -4.0f },
      .falloff = 5.0f },
    { .type = DT_GEOMETRY_LIGHT_AMBIENT, .color = { 0.1f, 0.2f, 0.3f } },
    { .type = DT_GEOMETRY_LIGHT_POINT, .color = { 0.5f, 0.5f, 0.5f },
      .position = { 0.3f, 0.2f, -1.0f }, .falloff = 1.0f, .wrap = 0.5f } };

  dt_geometry_shading_t *s =
    dt_geometry_shade(map, wall_ray, lights, NULL, 1, 0.0f, 0.0f, 1.0f);
  assert_non_null(s);
  assert_true(fabsf(s->gain[4 * center] - 1.0f) < 1e-4f);
  assert_true(s->gain[4 * side] == 0.0f);
  dt_geometry_shading_unref(s);
  // halfway in cosines the edge lets half of the light through
  const float middle = acosf(0.5f * (cosf(deg2radf(10.0f)) + cosf(deg2radf(40.0f))));
  lights[0].inner = 10.0f;
  lights[0].outer = 40.0f;
  lights[0].position[0] = -tanf(middle);
  lights[0].target[0] = -tanf(middle);
  s = dt_geometry_shade(map, wall_ray, lights, NULL, 1, 0.0f, 0.0f, 1.0f);
  assert_non_null(s);
  assert_true(fabsf(s->gain[4 * center] - 0.5f * cosf(middle)) < 1e-4f);
  dt_geometry_shading_unref(s);

  // directional light is the same all over the wall, without any falloff
  s = dt_geometry_shade(map, wall_ray, lights + 1, NULL, 1, 0.0f, 0.0f, 1.0f);
  assert_non_null(s);
  assert_true(fabsf(s->gain[4 * center] - 0.8f) < 1e-4f);
  assert_true(fabsf(s->gain[4 * side] - 0.8f) < 1e-4f);
  dt_geometry_shading_unref(s);

  s = dt_geometry_shade(map, wall_ray, lights + 2, NULL, 1, 0.5f, 1.0f, 1.0f);
  assert_non_null(s);
  assert_true(fabsf(s->gain[4 * side + 1] - 0.7f) < 1e-5f);
  assert_true(s->specular[4 * side] == 0.0f);
  dt_geometry_shading_unref(s);

  // lights add up
  dt_geometry_shading_t *all =
    dt_geometry_shade(map, wall_ray, lights, NULL, 4, 0.0f, 0.5f, 1.0f);
  dt_geometry_shading_t *one[4];
  for(int i = 0; i < 4; i++)
    one[i] = dt_geometry_shade(map, wall_ray, lights + i, NULL, 1, 0.0f, 0.5f, 1.0f);
  for(size_t k = 4 * W; k < 4 * W * H; k++)
  {
    float gain = 0.0f, specular = 0.0f;
    for(int i = 0; i < 4; i++)
    {
      gain += one[i]->gain[k];
      specular += one[i]->specular[k];
    }
    assert_true(fabsf(all->gain[k] - gain) < 1e-5f);
    assert_true(fabsf(all->specular[k] - specular) < 1e-5f);
  }
  for(int i = 0; i < 4; i++) dt_geometry_shading_unref(one[i]);
  dt_geometry_shading_unref(all);
  dt_geometry_map_unref(map);
}

static void test_visibility(void **state)
{
  // the box filter sizes its buffers by this
  darktable.num_openmp_threads = 1;

  // a card in front of the middle of the wall, 0.4 wide, and light from the
  // right: its shadow falls on the wall from -0.6 to -0.2
  dt_geometry_map_t *map = _make_wall();
  for(int y = 1; y < H; y++)
    for(int x = 0; x < W; x++)
      if(fabsf(1.6f * ((float)x / W - 0.5f)) < 0.2f) map->depth[y * W + x] = 1.6f;

  dt_geometry_light_t light = { .type = DT_GEOMETRY_LIGHT_DIRECTIONAL,
                                .color = { 1.0f, 1.0f, 1.0f },
                                .position = { 1.0f, 0.0f, 1.0f } };
  const size_t row = (size_t)(H / 2) * W;
  const size_t shadow = row + W * 3 / 10, left = row + W / 20, right = row + W * 17 / 20;

  float *hard = dt_geometry_visibility(map, wall_ray, &light, 0.6f);
  assert_non_null(hard);
  assert_true(hard[shadow] < 0.01f);
  assert_true(hard[left] > 0.999f && hard[right] > 0.999f);
  assert_true(hard[row + W / 2] > 0.999f);

  // the edge gets wider, and the sky does not leak into it
  light.softness = 0.5f;
  float *soft = dt_geometry_visibility(map, wall_ray, &light, 0.6f);
  assert_non_null(soft);
  int hard_edge = 0, soft_edge = 0;
  for(size_t k = row; k < row + W; k++)
  {
    hard_edge += hard[k] > 0.05f && hard[k] < 0.95f;
    soft_edge += soft[k] > 0.05f && soft[k] < 0.95f;
  }
  assert_true(soft_edge > hard_edge + 4);
  assert_true(fabsf(soft[W + W * 17 / 20] - 1.0f) < 1e-4f);

  // the shadow takes the light, but not what is in the photo
  const float *const visibility = hard;
  dt_geometry_shading_t *s =
    dt_geometry_shade(map, wall_ray, &light, &visibility, 1, 0.25f, 0.0f, 1.0f);
  assert_non_null(s);
  assert_true(fabsf(s->gain[4 * shadow] - 0.25f) < 0.01f);
  assert_true(fabsf(s->gain[4 * right] - 0.25f - sqrtf(0.5f)) < 1e-4f);

  dt_geometry_shading_unref(s);
  dt_free_align(hard);
  dt_free_align(soft);
  dt_geometry_map_unref(map);
}

int main(int argc, char *argv[])
{
  const struct CMUnitTest tests[] = {
    cmocka_unit_test(test_recovers_camera),
    cmocka_unit_test(test_rejects_empty_scene),
    cmocka_unit_test(test_storage_round_trip),
    cmocka_unit_test(test_resample_turns),
    cmocka_unit_test(test_surface),
    cmocka_unit_test(test_project),
    cmocka_unit_test(test_shade_point_light),
    cmocka_unit_test(test_shade_light_types),
    cmocka_unit_test(test_visibility),
  };
  return cmocka_run_group_tests(tests, NULL, NULL);
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
