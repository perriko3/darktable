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

#include "common.h"

// the same as _apply_shading() in src/iop/relight3d.c. gain and specular are a
// map_width x map_height map, grid tells where in it every step-th pixel lies
kernel void
relight3d_apply(read_only image2d_t in,
                write_only image2d_t out,
                const int width,
                const int height,
                global const float2 *grid,
                const int step,
                const int grid_width,
                global const float4 *gain,
                global const float4 *specular,
                const int map_width,
                const int map_height)
{
  const int x = get_global_id(0);
  const int y = get_global_id(1);
  if(x >= width || y >= height) return;

  global const float2 *cell = grid + (y / step) * grid_width + x / step;
  const float fx = (float)(x % step) / (float)step;
  const float fy = (float)(y % step) / (float)step;
  const float2 at = (1.0f - fy) * ((1.0f - fx) * cell[0] + fx * cell[1])
                    + fy * ((1.0f - fx) * cell[grid_width] + fx * cell[grid_width + 1]);

  float4 pixel = readpixel(in, x, y);
  if(at.x > -1.0f && at.y > -1.0f && at.x < map_width && at.y < map_height)
  {
    const int x0 = (int)floor(at.x);
    const int y0 = (int)floor(at.y);
    const float wx = at.x - x0;
    const float wy = at.y - y0;
    const int left = max(x0, 0);
    const int right = min(x0 + 1, map_width - 1);
    const int top = max(y0, 0) * map_width;
    const int bottom = min(y0 + 1, map_height - 1) * map_width;

    const float4 g = (1.0f - wy) * ((1.0f - wx) * gain[top + left] + wx * gain[top + right])
                     + wy * ((1.0f - wx) * gain[bottom + left] + wx * gain[bottom + right]);
    const float4 s = (1.0f - wy) * ((1.0f - wx) * specular[top + left] + wx * specular[top + right])
                     + wy * ((1.0f - wx) * specular[bottom + left] + wx * specular[bottom + right]);
    pixel.xyz = pixel.xyz * g.xyz + s.xyz;
  }
  write_imagef(out, (int2)(x, y), pixel);
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
