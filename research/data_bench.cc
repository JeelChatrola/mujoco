// Allocation sizes and warm per-operation latency for a single CPU simulation.
#include <mujoco/mujoco.h>
#include <sys/resource.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using Clock = std::chrono::steady_clock;

template <class Op>
static double Time(Op op, int n, int reps = 9) {
  std::vector<double> times;
  op();
  for (int r = 0; r < reps; ++r) {
    auto start = Clock::now();
    for (int i = 0; i < n; ++i) op();
    double us = std::chrono::duration<double, std::micro>(Clock::now() - start).count();
    times.push_back(us / n);
  }
  std::sort(times.begin(), times.end());
  return times[reps / 2];
}

static void Check(const mjModel* m, const mjData* d) {
  for (int i = 0; i < mjNWARNING; ++i) {
    if (d->warning[i].number) {
      std::fprintf(stderr, "warning %d, lastinfo %d\n", i, d->warning[i].lastinfo);
      std::exit(2);
    }
  }
  for (int i = 0; i < m->nv; ++i) {
    if (!std::isfinite(d->qvel[i]) || !std::isfinite(d->qfrc_actuator[i])) std::exit(3);
  }
}

static void Parse(const char* path) {
  std::vector<double> times;
  for (int i = 0; i < 6; ++i) {
    char error[4096] = {};
    auto start = Clock::now();
    mjSpec* spec = mj_parseXML(path, nullptr, error, sizeof(error));
    auto stop = Clock::now();
    if (!spec) {
      std::fprintf(stderr, "%s\n", error);
      std::exit(1);
    }
    if (i) times.push_back(std::chrono::duration<double, std::milli>(stop - start).count());
    mj_deleteSpec(spec);
  }
  std::sort(times.begin(), times.end());
  std::printf("parse_ms=%.6f\n", times[2]);
}

static void Data(const mjModel* m, mjData* d) {
  mjData* copy = mj_makeData(m);
  int count = std::clamp<int>((8 << 20) / std::max<mjtSize>(1, d->nbuffer), 1, 1000);
  double reset = Time([&] { mj_resetData(m, d); }, count);
  if (m->nkey) mj_resetDataKeyframe(m, d, 0);
  mj_forward(m, d);
  Check(m, d);
  double duplicate = Time([&] { mj_copyData(copy, m, d); }, count);
  double make = Time([&] { mj_deleteData(mj_makeData(m)); }, std::min(count, 10), 5);
  double transmission = Time([&] { mj_transmission(m, d); },
                             std::clamp<int>(10000 / std::max<mjtSize>(1, m->nv), 1, 4096));
  int nnz = m->nout ? d->moment_rowadr[m->nout - 1] + d->moment_rownnz[m->nout - 1] : 0;
  std::printf("reserved_slots=%zu used_slots=%d make_us=%.6f reset_us=%.6f copy_us=%.6f "
              "transmission_us=%.6f ", size_t(m->nJmom), nnz, make, reset, duplicate, transmission);
  mj_deleteData(copy);
}

// Count minor faults during allocation, then include the first step that touches fresh pages.
static void Startup(const mjModel* m) {
  if (!m->nkey || !m->nu) std::exit(6);
  std::vector<double> make, first, total;
  std::vector<long> faults;
  for (int i = 0; i < 10; ++i) {
    struct rusage before, after;
    if (getrusage(RUSAGE_SELF, &before)) std::exit(5);
    auto start = Clock::now();
    mjData* d = mj_makeData(m);
    auto created = Clock::now();
    if (getrusage(RUSAGE_SELF, &after)) std::exit(5);
    auto ready = Clock::now();
    mju_copy(d->ctrl, m->key_ctrl, m->nu);
    mj_step(m, d);
    auto finished = Clock::now();
    Check(m, d);
    if (i) {
      make.push_back(std::chrono::duration<double, std::micro>(created - start).count());
      first.push_back(std::chrono::duration<double, std::micro>(finished - ready).count());
      total.push_back(make.back() + first.back());
      faults.push_back(after.ru_minflt - before.ru_minflt);
    } else {
      std::printf("data_bytes=%zu ncon=%d reserved_slots=%zu ", size_t(d->nbuffer), d->ncon,
                  size_t(m->nJmom));
    }
    mj_deleteData(d);
  }
  std::sort(make.begin(), make.end());
  std::sort(first.begin(), first.end());
  std::sort(total.begin(), total.end());
  std::sort(faults.begin(), faults.end());
  struct rusage usage;
  if (getrusage(RUSAGE_SELF, &usage)) std::exit(5);
  std::printf("create_us=%.6f first_step_us=%.6f startup_us=%.6f minor_faults=%ld peak_rss_kib=%ld\n",
              make[4], first[4], total[4], faults[4], usage.ru_maxrss);
}

int main(int argc, char** argv) {
  if (argc != 3) {
    std::fprintf(stderr, "Usage: data_bench MODEL.xml data|collision|camera|parse|mjb|startup|transmission\n");
    return 1;
  }
  const char* mode = argv[2];
  if (!std::strcmp(mode, "parse")) {
    Parse(argv[1]);
    return 0;
  }

  char error[4096] = {};
  mjModel* m = mj_loadXML(argv[1], nullptr, error, sizeof(error));
  if (!m) {
    std::fprintf(stderr, "%s\n", error);
    return 1;
  }
  if (!std::strcmp(mode, "startup")) {
    Startup(m);
    mj_deleteModel(m);
    return 0;
  }
  if (!std::strcmp(mode, "mjb")) {
    std::vector<char> buffer(mj_sizeModel(m));
    mj_saveModel(m, nullptr, buffer.data(), buffer.size());
    mj_deleteModel(m);
    return std::fwrite(buffer.data(), 1, buffer.size(), stdout) == buffer.size() ? 0 : 4;
  }

  mjData* d = mj_makeData(m);
  if (m->nkey) mj_resetDataKeyframe(m, d, 0);
  if (!std::strcmp(mode, "data")) {
    Data(m, d);
  } else if (!std::strcmp(mode, "collision")) {
    mj_fwdKinematics(m, d);
    d->maxuse_stack = d->maxuse_arena = 0;
    mj_collision(m, d);
    int n = std::clamp(50000 / int(m->nbody + 10 * d->ncon), 1, 1000);
    double us = Time([&] { mj_collision(m, d); }, n);
    std::printf("collision_us=%.6f ", us);
  } else if (!std::strcmp(mode, "transmission")) {
    mj_fwdPosition(m, d);
    d->maxuse_stack = d->maxuse_arena = 0;
    int n = std::clamp(50000 / std::max(1, int(m->nv * m->nactuator)), 1, 1000);
    double us = Time([&] { mj_transmission(m, d); }, n);
    std::printf("transmission_us=%.6f ", us);
  } else if (!std::strcmp(mode, "camera")) {
    mj_fwdPosition(m, d);
    d->maxuse_stack = d->maxuse_arena = 0;
    double us = Time([&] { mj_sensorPos(m, d); }, 1);
    std::printf("sensor_us=%.6f ", us);
  } else {
    std::fprintf(stderr, "Unknown measurement %s\n", mode);
    mj_deleteData(d);
    mj_deleteModel(m);
    return 1;
  }
  Check(m, d);
  struct rusage usage;
  if (getrusage(RUSAGE_SELF, &usage)) return 5;
  std::printf("nv=%d nu=%d ncon=%d nefc=%d data_bytes=%zu stack_bytes=%zu peak_rss_kib=%ld\n",
              int(m->nv), int(m->nu), int(d->ncon), int(d->nefc), size_t(d->nbuffer),
              size_t(d->maxuse_stack), usage.ru_maxrss);
  mj_deleteData(d);
  mj_deleteModel(m);
}
