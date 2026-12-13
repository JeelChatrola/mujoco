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

// A benchmark which steps various models without rendering, and measures speed.

#include <string>
#include <vector>

#include <benchmark/benchmark.h>
#include "absl/base/attributes.h"
#include <mujoco/mjdata.h>
#include <mujoco/mjmodel.h>
#include <mujoco/mujoco.h>
#include "test/fixture.h"

namespace mujoco {
namespace {

// number of steps to roll out before benchmarking
static const int kNumWarmupSteps = 500;

// number of steps to benchmark
static const int kNumBenchmarkSteps = 50;

static void run_step_benchmark(const mjModel* model, benchmark::State& state) {
  mjData* data = mj_makeData(model);

  // compute noise
  int nsteps = kNumWarmupSteps+kNumBenchmarkSteps;
  std::vector<mjtNum> ctrl = GetCtrlNoise(model, nsteps);

  // warm-up rollout to get a typical state
  for (int i=0; i < kNumWarmupSteps; i++) {
    mju_copy(data->ctrl, ctrl.data()+model->nu*i, model->nu);
    mj_step(model, data);
  }

  // save state
  int spec = mjSTATE_INTEGRATION;
  int size = mj_stateSize(model, spec);
  std::vector<mjtNum> initial_state(size);
  mj_getState(model, data, initial_state.data(), spec);

  // reset state, benchmark subsequent kNumBenchmarkSteps steps
  while (state.KeepRunningBatch(kNumBenchmarkSteps)) {
    mj_setState(model, data, initial_state.data(), spec);

    for (int i=0; i < kNumBenchmarkSteps; i++) {
      mjtNum* ctrl_data = ctrl.data()+model->nu*(i+kNumWarmupSteps);
      mju_copy(data->ctrl, ctrl_data, model->nu);
      mj_step(model, data);
    }
  }

  // finalize
  mj_deleteData(data);
  state.SetItemsProcessed(state.iterations());
}

// Use ABSL_ATTRIBUTE_NO_TAIL_CALL to make sure the benchmark functions appear
// separately in CPU profiles (and don't get replaced with raw calls to
// run_step_benchmark).

void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepFlagPlugin(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  static mjModel* model = LoadModelFromPath("flex/flag.xml");
  run_step_benchmark(model, state);
}
BENCHMARK(BM_StepFlagPlugin);

void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepParticle(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  static mjModel* model = LoadModelFromPath("replicate/particle.xml");
  run_step_benchmark(model, state);
}
BENCHMARK(BM_StepParticle);

void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepBodyDistance(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  static mjModel* model =
      LoadModelFromPath("../test/engine/testdata/sensor/fromto_body_body.xml");
  run_step_benchmark(model, state);
}
BENCHMARK(BM_StepBodyDistance);

void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepFlag(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  static mjModel* model =
      LoadModelFromPath("../test/benchmark/testdata/flag.xml");
  run_step_benchmark(model, state);
}
BENCHMARK(BM_StepFlag);

void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepHumanoid(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  static mjModel* model = LoadModelFromPath("humanoid/humanoid.xml");
  run_step_benchmark(model, state);
}
BENCHMARK(BM_StepHumanoid);

void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepHumanoid100(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  static mjModel* model = LoadModelFromPath("humanoid/humanoid100.xml");
  run_step_benchmark(model, state);
}
BENCHMARK(BM_StepHumanoid100);

// Each slider rests on four contacts with its joint limits inactive.
void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepLimitSensors(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  int n = state.range(0);
  std::string xml = R"(<mujoco><worldbody><geom type="plane" size="0 0 .1"/>)";
  std::string sensors;
  for (int i = 0; i < n; ++i) {
    std::string name = "slide" + std::to_string(i);
    xml += "<body pos='" + std::to_string(.3 * (i % 64)) + " " +
           std::to_string(.3 * (i / 64)) + " .0999'>"
           "<joint name='" + name + "' type='slide' range='-.05 .05'/>"
           "<geom type='box' size='.1 .1 .1' mass='1'/></body>";
    sensors += "<jointlimitpos joint='" + name + "'/>"
               "<jointlimitvel joint='" + name + "'/>"
               "<jointlimitfrc joint='" + name + "'/>";
  }
  xml += "</worldbody><sensor>" + sensors + "</sensor></mujoco>";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml.c_str(), error, sizeof(error));
  if (!model) {
    state.SkipWithError(error);
    return;
  }
  MjDataPtr data = MakeData(model);
  mj_step(model.get(), data.get());
  if (data->ncon != 4 * n || data->nl || model->nsensor != 3 * n) {
    state.SkipWithError("Unexpected number of contacts, limits or sensors");
    return;
  }
  for (auto s : state) {
    mj_step(model.get(), data.get());
  }
  state.SetItemsProcessed(state.iterations());
}
BENCHMARK(BM_StepLimitSensors)->Arg(16)->Arg(256)->Arg(2048);

// Four actuators apply thrust and torque at a site on each free body.
void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepSiteActuators(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  std::string xml = R"(
  <mujoco>
    <worldbody>
      <replicate count=")" + std::to_string(state.range(0)) + R"(" offset=".3 0 0">
        <body>
          <freejoint/>
          <geom type="box" size=".05 .05 .02" mass="1"/>
          <site name="center"/>
        </body>
      </replicate>
    </worldbody>
    <actuator>
      <motor site="center" gear="0 0 1 0 0 0"/>
      <motor site="center" gear="0 0 0 1 0 0"/>
      <motor site="center" gear="0 0 0 0 1 0"/>
      <motor site="center" gear="0 0 0 0 0 1"/>
    </actuator>
  </mujoco>)";
  char error[1024];
  MjModelPtr model = LoadModelFromString(xml, error, sizeof(error));
  if (!model) {
    state.SkipWithError(error);
    return;
  }
  MjDataPtr data = MakeData(model);
  for (int i = 0; i < model->nu; ++i) {
    data->ctrl[i] = model->actuator_gear[6*i + 2] ? 9.81 : 0;
  }
  mj_step(model.get(), data.get());
  for (auto s : state) {
    mj_step(model.get(), data.get());
  }
  state.SetItemsProcessed(state.iterations());
}
BENCHMARK(BM_StepSiteActuators)->Arg(1)->Arg(128)->Arg(512)->Arg(1024);

// A diagonal implicit system exposes work spent looking for absent entries.
void ABSL_ATTRIBUTE_NO_TAIL_CALL BM_StepImplicitPendulums(benchmark::State& state) {
  MujocoErrorTestGuard guard;
  mjSpec* spec = mj_makeSpec();
  spec->option.integrator = mjINT_IMPLICIT;
  spec->option.disableflags |= mjDSBL_CONTACT;
  mjsBody* world = mjs_findBody(spec, "world");
  for (int i = 0; i < state.range(0); ++i) {
    mjsBody* body = mjs_addBody(world, nullptr);
    body->pos[0] = i;
    mjsJoint* joint = mjs_addJoint(body, nullptr);
    joint->axis[1] = 1;
    joint->axis[2] = 0;
    joint->damping[0] = .1;
    mjsGeom* geom = mjs_addGeom(body, nullptr);
    geom->size[0] = .05;
    geom->mass = 1;
    geom->pos[0] = .25;
  }
  MjModelPtr model(mj_compile(spec, nullptr));
  if (!model) {
    state.SkipWithError(mjs_getError(spec));
    mj_deleteSpec(spec);
    return;
  }
  mj_deleteSpec(spec);
  MjDataPtr data = MakeData(model);
  mj_step(model.get(), data.get());
  for (auto s : state) {
    mj_step(model.get(), data.get());
  }
  state.SetItemsProcessed(state.iterations());
}
BENCHMARK(BM_StepImplicitPendulums)->Arg(64)->Arg(1024)->Arg(8192)->Arg(16384);

}  // namespace
}  // namespace mujoco
