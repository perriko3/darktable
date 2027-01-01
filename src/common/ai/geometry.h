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

#include "common/dtdata.h"
#include "common/image.h"

#include <glib.h>

/* the "geometry" task: depth and normals of an image, estimated once and
   kept in its .dtdata sidecar. see dev-doc/AI_Tasks.md */

typedef struct dt_ai_geometry_t
{
  dt_dtdata_ref_t ref;       // the plane of dt_geometry_map_encode(), in the
                             // orientation of the pipe input
  float log_near, log_far;   // to decode it
  // the camera ray through a point: at (u, v), relative to the size of the
  // pipe input, it passes ray[0] u + ray[1] v + ray[2] to the right of and
  // ray[3] u + ray[4] v + ray[5] above the view axis, at depth 1
  float ray[6];
} dt_ai_geometry_t;

/** id of the model to use, or NULL when none is installed. g_free() it */
char *dt_ai_geometry_model(void);

/** render the whole frame of imgid from its stored history, without crop,
    perspective or lens correction, run the model on it and store the
    result. takes seconds and gigabytes: never call it on the gui thread or
    from a pipe. on failure FALSE and *error is a message for the user */
gboolean dt_ai_geometry_analyze(const dt_imgid_t imgid,
                                dt_ai_geometry_t *result,
                                const char **error);

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
