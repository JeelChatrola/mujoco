// Linux CPU timing for XML compilation, constant setup and tendon stages.
// Include the internal declaration of mj_tendonDot for the isolated derivative sweep.
#include <mujoco/mujoco.h>
#include <sys/resource.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <vector>

#include "src/engine/engine_core_smooth.h"

static double CpuTime() {
  timespec t;
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &t);
  return 1e6 * t.tv_sec + 1e-3 * t.tv_nsec;
}

static void Check(mjData* d) {
  for (int i = 0; i < mjNWARNING; ++i) {
    if (d->warning[i].number) {
      std::fprintf(stderr, "Warning %d\n", i);
      std::exit(4);
    }
  }
  if (d->pstack) std::exit(5);
}

static int Compile(const char* xml, const char* output) {
  char error[2048] = {};
  double start = CpuTime();
  mjSpec* s = mj_parseXML(xml, nullptr, error, sizeof(error));
  double parsed = CpuTime();
  if (!s) {
    std::fprintf(stderr, "%s\n", error);
    return 2;
  }
  mjModel* m = mj_compile(s, nullptr);
  double compiled = CpuTime();
  if (!m) {
    std::fprintf(stderr, "%s\n", mjs_getError(s));
    mj_deleteSpec(s);
    return 3;
  }
  rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  mj_saveModel(m, output, nullptr, 0);
  mjData* d = mj_makeData(m);
  d->maxuse_stack = 0;
  double before = CpuTime();
  mj_setConst(m, d);
  double finished = CpuTime();
  Check(d);
  std::printf("parse_us=%.3f compile_us=%.3f const_us=%.3f rss_kib=%ld const_stack=%lld\n",
              parsed - start, compiled - parsed, finished - before, usage.ru_maxrss,
              static_cast<long long>(d->maxuse_stack));
  mj_deleteData(d);
  mj_deleteModel(m);
  mj_deleteSpec(s);
  return 0;
}

template <class F>
static void Time(const char* name, mjData* d, int count, F call) {
  d->maxuse_stack = 0;
  call();
  double times[9];
  for (int sample = 0; sample < 9; ++sample) {
    double start = CpuTime();
    for (int i = 0; i < count; ++i) call();
    times[sample] = (CpuTime() - start) / count;
    Check(d);
  }
  std::sort(times, times + 9);
  std::printf("%s_us=%.6f %s_stack=%lld\n", name, times[4], name,
              static_cast<long long>(d->maxuse_stack));
}

static int Stages(const char* path, int count, const char* result) {
  if (count < 1) return 2;
  mjModel* m = mj_loadModel(path, nullptr);
  if (!m) return 2;
  mjData* d = mj_makeData(m);
  for (int i = 0; i < m->nv; ++i) d->qvel[i] = .17 * std::sin(.1*i + .23);
  mj_integratePos(m, d->qpos, d->qvel, .002);
  mj_forward(m, d);
  Check(d);
  std::vector<mjtNum> values(m->ntendon);
  if (m->ntendon) {
    Time("tendon", d, count, [&]() { mj_tendon(m, d); });
    if (m->tendon_type[0] == mjTENDON_SPATIAL) {
      Time("dot", d, count, [&]() {
        for (int i = 0; i < m->ntendon; ++i) {
          values[i] = mj_tendonDot(m, d, i, d->qvel);
        }
      });
    }
  }
  if (m->nu > m->nv) {
    Time("passive", d, count, [&]() { mj_passive(m, d); });
    Time("crb", d, count, [&]() { mj_crb(m, d); });
  }
  FILE* file = std::fopen(result, "wb");
  if (!file) return 3;
  auto write = [&](const mjtNum* ptr, size_t n) {
    for (size_t i = 0; i < n; ++i) {
      if (!std::isfinite(ptr[i])) std::exit(6);
    }
    if (n && std::fwrite(ptr, sizeof(mjtNum), n, file) != n) std::exit(7);
  };
  write(values.data(), m->ntendon);
  write(d->ten_length, m->ntendon);
  write(d->ten_J, m->nJten);
  write(d->qfrc_passive, m->nv);
  write(d->M, m->nC);
  if (std::fclose(file)) return 8;
  mj_deleteData(d);
  mj_deleteModel(m);
  return 0;
}

int main(int argc, char** argv) {
  if (argc == 4 && !std::strcmp(argv[1], "compile")) return Compile(argv[2], argv[3]);
  if (argc == 5 && !std::strcmp(argv[1], "stages")) {
    return Stages(argv[2], std::atoi(argv[3]), argv[4]);
  }
  std::fprintf(stderr, "Expected compile MODEL.xml OUTPUT.mjb or stages MODEL.mjb COUNT OUTPUT\n");
  return 1;
}
