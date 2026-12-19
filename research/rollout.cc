// Whole-step CPU timing and binary trajectory comparison for deterministic CPU simulation.
// Run one model per process. The driver uses no private MuJoCo functions.
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <vector>

static void Check(const mjModel* m, const mjData* d) {
  for (int i = 0; i < mjNWARNING; ++i) {
    if (d->warning[i].number) {
      std::fprintf(stderr, "MuJoCo warning %d at t=%g\n", i, double(d->time));
      std::exit(2);
    }
  }
  for (int i = 0; i < m->nv; ++i) {
    if (!std::isfinite(d->qvel[i])) std::exit(3);
  }
}

template <typename T>
static void Write(const T* ptr, size_t n) {
  if (n && std::fwrite(ptr, sizeof(T), n, stdout) != n) std::exit(4);
}

static void WriteFinite(const mjtNum* ptr, mjtSize n) {
  for (mjtSize i = 0; i < n; ++i) {
    if (!std::isfinite(ptr[i])) std::exit(3);
  }
  Write(ptr, n);
}

static void Trace(const mjModel* m, mjData* d, std::vector<mjtNum>& state, bool tendons) {
  mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
  Write(state.data(), state.size());
  for (int i = 0; i < m->nsensordata; ++i) {
    if (!std::isfinite(d->sensordata[i])) std::exit(3);
  }
  Write(d->sensordata, m->nsensordata);
  Write(&d->ncon, 1);
  for (int i = 0; i < d->ncon; ++i) {
    const mjContact& c = d->contact[i];
    Write(c.geom, 2);
    Write(&c.dist, 1);
    Write(c.pos, 3);
    Write(c.frame, 9);
  }
  Write(d->qfrc_actuator, m->nv);
  Write(d->actuator_length, m->nout);
  Write(d->actuator_velocity, m->nout);
  Write(d->actuator_force, m->nout);
  Write(d->moment_rownnz, m->nout);
  Write(d->moment_rowadr, m->nout);
  int nnz = m->nout ? d->moment_rowadr[m->nout - 1] + d->moment_rownnz[m->nout - 1] : 0;
  Write(d->moment_colind, nnz);
  Write(d->actuator_moment, nnz);
  if (tendons) {
    WriteFinite(d->ten_length, m->ntendon);
    WriteFinite(d->ten_velocity, m->ntendon);
    WriteFinite(d->ten_J, m->nJten);
    WriteFinite(d->M, m->nC);
    WriteFinite(d->qLD, m->nC);
    WriteFinite(d->qacc, m->nv);
    WriteFinite(d->qfrc_damper, m->nv);
    WriteFinite(d->qfrc_passive, m->nv);
  }
  Write(&d->nefc, 1);
  Write(d->efc_force, d->nefc);
  if (m->opt.integrator == mjINT_IMPLICIT) {
    WriteFinite(d->qDeriv, m->nD);
    WriteFinite(d->qLU, m->nD);
  }
}

int main(int argc, char** argv) {
  bool keyframe = argc == 5 && !std::strcmp(argv[4], "key0");
  bool controls = argc == 5 && !std::strcmp(argv[4], "ctrl0");
  bool inertia = argc == 5 && !std::strcmp(argv[4], "inertia");
  bool full = argc == 5 && !std::strcmp(argv[4], "full");
  bool tendons = inertia || (argc == 5 && !std::strcmp(argv[4], "tendons"));
  if (argc != 4 && !keyframe && !controls && !tendons && !full) {
    std::fprintf(stderr, "Usage: rollout MODEL STEPS time|trace [key0|ctrl0|tendons|inertia|full]\n");
    return 1;
  }
  const int steps = std::atoi(argv[2]);
  const bool trace = std::strcmp(argv[3], "trace") == 0;
  if (steps < 1 || (!trace && std::strcmp(argv[3], "time"))) return 1;
  char error[2048] = {};
  mjModel* m = tendons ? mj_loadModel(argv[1], nullptr)
                       : mj_loadXML(argv[1], nullptr, error, sizeof(error));
  if (!m) {
    std::fprintf(stderr, "Cannot load %s. %s\n", argv[1], error);
    return 1;
  }
  mjData* d = mj_makeData(m);
  std::vector<mjtNum> state(mj_stateSize(m, mjSTATE_INTEGRATION));
  if ((keyframe || controls) && !m->nkey) {
    std::fprintf(stderr, "%s has no keyframe\n", argv[1]);
    mj_deleteData(d);
    mj_deleteModel(m);
    return 1;
  }
  if (keyframe) mj_resetDataKeyframe(m, d, 0);
  if (controls) mju_copy(d->ctrl, m->key_ctrl, m->nu);
  if (inertia) {
    for (int i = 0; i < m->nv; ++i) d->qvel[i] = .04 * std::sin(.1 + .7*i);
    mj_integratePos(m, d->qpos, d->qvel, .002);
  }
  // The Crazyflie hover thrust and small, nonzero torque commands. Other
  // site-actuator models get the same deterministic range of control inputs.
  for (int i = 0; !keyframe && !controls && i < m->nu; ++i) {
    const char* name = mj_id2name(m, mjOBJ_ACTUATOR, i);
    d->ctrl[i] = name && !std::strncmp(name, "body_thrust", 11)
                     ? 0.26487 : 0.05 * std::sin(1.25 + i);
  }
  for (int i = 0; i < 4; ++i) {
    mj_step(m, d);
    Check(m, d);
    if (trace) Trace(m, d, state, tendons || full);
  }

  if (trace) {
    for (int i = 0; i < steps; ++i) {
      mj_step(m, d);
      Check(m, d);
      Trace(m, d, state, tendons || full);
    }
  } else {
    mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
    std::vector<double> times;
    for (int rep = 0; rep < 9; ++rep) {
      mj_setState(m, d, state.data(), mjSTATE_INTEGRATION);
      std::clock_t start = std::clock();
      for (int i = 0; i < steps; ++i) mj_step(m, d);
      double us = 1e6 * (std::clock() - start) / CLOCKS_PER_SEC / steps;
      Check(m, d);
      times.push_back(us);
    }
    std::sort(times.begin(), times.end());
    std::printf("%s %d %d %d %.6f %.6f %.6f\n", argv[1], int(m->nv), int(m->nu),
                steps, times[4], times[0], times[8]);
  }
  mj_deleteData(d);
  mj_deleteModel(m);
}
