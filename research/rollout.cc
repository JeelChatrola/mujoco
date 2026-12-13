// Whole-step CPU timing and binary trajectory comparison for replicated site actuators.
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

static void Trace(const mjModel* m, mjData* d, std::vector<mjtNum>& state) {
  mj_getState(m, d, state.data(), mjSTATE_INTEGRATION);
  Write(state.data(), state.size());
  Write(d->sensordata, m->nsensordata);
  Write(d->qfrc_actuator, m->nv);
  Write(d->actuator_length, m->nout);
  Write(d->actuator_velocity, m->nout);
  Write(d->actuator_force, m->nout);
  Write(d->moment_rownnz, m->nout);
  Write(d->moment_rowadr, m->nout);
  int nnz = m->nout ? d->moment_rowadr[m->nout - 1] + d->moment_rownnz[m->nout - 1] : 0;
  Write(d->moment_colind, nnz);
  Write(d->actuator_moment, nnz);
  Write(&d->nefc, 1);
  Write(d->efc_force, d->nefc);
  if (m->opt.integrator == mjINT_IMPLICIT) {
    Write(d->qDeriv, m->nD);
    Write(d->qLU, m->nD);
  }
}

int main(int argc, char** argv) {
  if (argc != 4) {
    std::fprintf(stderr, "Usage: rollout MODEL.xml STEPS time|trace\n");
    return 1;
  }
  const int steps = std::atoi(argv[2]);
  const bool trace = std::strcmp(argv[3], "trace") == 0;
  if (steps < 1 || (!trace && std::strcmp(argv[3], "time"))) return 1;
  char error[2048] = {};
  mjModel* m = mj_loadXML(argv[1], nullptr, error, sizeof(error));
  if (!m) {
    std::fprintf(stderr, "%s\n", error);
    return 1;
  }
  mjData* d = mj_makeData(m);
  std::vector<mjtNum> state(mj_stateSize(m, mjSTATE_INTEGRATION));
  // The Crazyflie hover thrust and small, nonzero torque commands. Other
  // site-actuator models get the same deterministic range of control inputs.
  for (int i = 0; i < m->nu; ++i) {
    const char* name = mj_id2name(m, mjOBJ_ACTUATOR, i);
    d->ctrl[i] = name && !std::strncmp(name, "body_thrust", 11)
                     ? 0.26487 : 0.05 * std::sin(1.25 + i);
  }
  for (int i = 0; i < 4; ++i) {
    mj_step(m, d);
    Check(m, d);
    if (trace) Trace(m, d, state);
  }

  if (trace) {
    for (int i = 0; i < steps; ++i) {
      mj_step(m, d);
      Check(m, d);
      Trace(m, d, state);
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
