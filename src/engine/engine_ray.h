// Copyright 2021 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MUJOCO_SRC_ENGINE_ENGINE_RAY_H_
#define MUJOCO_SRC_ENGINE_ENGINE_RAY_H_

#include <mujoco/mjdata.h>
#include <mujoco/mjexport.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mjtype.h>

#ifdef __cplusplus
extern "C" {
#endif

// Visible geoms and bounding cones for rays sharing one origin.
// The origin and arrays on the mjData stack must stay valid until the last query.
typedef struct {
  const mjtNum* pnt;
  const mjtNum *cx, *cy, *cz, *thresh, *rpad, *blk_dmin;
  const int *unb_gid, *bnd_gid;
  int nunb, nblk;
  int check_sphere;  // retain mj_ray's sphere test for site rangefinders
} mjRayContext;

// whether the stack can hold a prepared ray context even if all geoms are visible
int mji_canPrepareRays(const mjModel* m, const mjData* d);

// caller must mark the stack before preparing rays and free it after tracing
mjRayContext mji_prepareRays(const mjModel* m, mjData* d, const mjtNum pnt[3],
                             const mjtByte* geomgroup, mjtBool flg_static, int bodyexclude,
                             int nray, mjtNum cutoff);

// intersect a batch of rays with the prepared geom list
void mji_traceRays(const mjModel* m, const mjData* d, const mjRayContext* rays,
                   const mjtNum* vec, int* geomid, mjtNum* dist, mjtNum* normal, int nray);

// intersect multiple rays emanating from a single source, compute normals if given
//  similar semantics to mj_ray, but vec, normal and dist are arrays
MJAPI void mj_multiRay(const mjModel* m, mjData* d, const mjtNum pnt[3], const mjtNum* vec,
                       const mjtByte* geomgroup, mjtBool flg_static, int bodyexclude,
                       int* geomid, mjtNum* dist, mjtNum* normal, int nray, mjtNum cutoff);


// intersect ray (pnt+x*vec, x>=0) with visible geoms, except geoms on bodyexclude
//  return geomid and distance (x) to nearest surface, or -1 if no intersection
//  geomgroup, flg_static are as in mjvOption; geomgroup==NULL skips group exclusion
MJAPI mjtNum mj_ray(const mjModel* m, const mjData* d, const mjtNum pnt[3], const mjtNum vec[3],
                    const mjtByte* geomgroup, mjtBool flg_static, int bodyexclude,
                    int geomid[1], mjtNum normal[3]);

// intersect projected camera rays, writing distance and optional normal to each pixel
// return 0 without writing if the projected bounds cover too much of the image
int mji_rayCamera(const mjModel* m, const mjData* d, int cam, int stride, int normals,
                  mjtNum* hits);

// intersect ray with hfield, compute normal if given
MJAPI mjtNum mj_rayHfield(const mjModel* m, const mjData* d, int geomid,
                          const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]);

// intersect ray with triangle
MJAPI mjtNum mju_rayTriangle(mjtNum v[][3], const mjtNum lpnt[3], const mjtNum lvec[3],
                             const mjtNum b0[3], const mjtNum b1[3], mjtNum normal[3]);

// intersect ray with mesh, compute normal if given
MJAPI mjtNum mj_rayMesh(const mjModel* m, const mjData* d, int geomid,
                        const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]);

// intersect ray with mesh site, compute normal if given
mjtNum mj_raySiteMesh(const mjModel* m, const mjData* d, int siteid,
                      const mjtNum pnt[3], const mjtNum vec[3], mjtNum normal[3]);

// intersect ray with primitive geom, no meshes or hfields, compute normal if given
MJAPI mjtNum mju_rayGeom(const mjtNum pos[3], const mjtNum mat[9], const mjtNum size[3],
                         const mjtNum pnt[3], const mjtNum vec[3], int geomtype,
                         mjtNum normal[3]);

// intersect ray with flex, return nearest vertex id, compute normal if given
MJAPI mjtNum mj_rayFlex(const mjModel* m, const mjData* d, int flex_layer,
                        mjtBool flg_vert, mjtBool flg_edge, mjtBool flg_face,
                        mjtBool flg_skin, int flexid, const mjtNum pnt[3],
                        const mjtNum vec[3], int vertid[1], mjtNum normal[3]);

// intersect ray with skin, return nearest vertex id
MJAPI mjtNum mju_raySkin(int nface, int nvert, const int* face, const float* vert,
                         const mjtNum pnt[3], const mjtNum vec[3], int vertid[1]);

#ifdef __cplusplus
}
#endif

#endif  // MUJOCO_SRC_ENGINE_ENGINE_RAY_H_
