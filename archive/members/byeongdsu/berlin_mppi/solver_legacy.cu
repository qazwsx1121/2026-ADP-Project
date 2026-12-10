#include "bicycle.cuh"

#include <mppi/controllers/MPPI/mppi_controller.cuh>
#include <mppi/cost_functions/cost.cuh>
#include <mppi/feedback_controllers/DDP/ddp.cuh>
#include <mppi/sampling_distributions/colored_noise/colored_noise.cuh>

#include <algorithm>
#include <exception>
#include <cstdio>
#include <memory>

namespace
{
constexpr int horizon = 30;
constexpr int samples = 1024;
constexpr float dt = 0.05f;
constexpr int grid_size = 500;
constexpr float resolution = 0.05f;

struct RaceCostParams : CostParams<F1TenthBicycle::CONTROL_DIM>
{
  float reference[horizon * 4]{};
  float clearance[grid_size * grid_size]{};
  float origin_x = 0.0f;
  float origin_y = 0.0f;
};

class RaceCost : public Cost<RaceCost, RaceCostParams, F1TenthParams>
{
public:
  std::string getCostFunctionName() const override { return "Raceline and obstacle clearance"; }

  __host__ __device__ float footprintClearance(const float* state) const
  {
    float clearance = 10.0f;
    // Three disks cover the simulator's 0.58 x 0.2032 m footprint.
    for (int i = -1; i <= 1; ++i)
    {
      const float offset = 0.19f * i;
      const float x = state[0] + offset * cosf(state[2]);
      const float y = state[1] + offset * sinf(state[2]);
      const int col = static_cast<int>(floorf((x - params_.origin_x) / resolution));
      const int row = static_cast<int>(floorf((y - params_.origin_y) / resolution));
      if (col < 0 || col >= grid_size || row < 0 || row >= grid_size)
      {
        return 0.0f;
      }
      clearance = fminf(clearance, params_.clearance[row * grid_size + col]);
    }
    return clearance;
  }

  __device__ float computeStateCost(float* state, int step, float*, int* crash)
  {
    const float* ref = params_.reference + 4 * min(step, horizon - 1);
    const float dx = state[0] - ref[0];
    const float dy = state[1] - ref[1];
    const float heading = state[2] - ref[2];
    const float speed_error = state[3] - ref[3];
    const float clearance = footprintClearance(state);
    if (clearance < 0.19f)
    {
      *crash = 1;
      return 10000.0f;
    }
    const float clearance_error = fmaxf(0.0f, 0.38f - clearance);
    return 85.0f * clearance_error * clearance_error + 12.0f * (dx * dx + dy * dy) + 2.0f * (1.0f - cosf(heading)) +
           2.0f * speed_error * speed_error;
  }

  __device__ float terminalCost(float*, float*) { return 0.0f; }
};

using Feedback = DDPFeedback<F1TenthBicycle, horizon>;
using Sampler = mppi::sampling_distributions::ColoredNoiseDistribution<F1TenthParams>;
using RaceMppi = VanillaMPPIController<F1TenthBicycle, RaceCost, Feedback, horizon, samples, Sampler>;

Sampler::SAMPLING_PARAMS_T sampling_parameters()
{
  Sampler::SAMPLING_PARAMS_T params;
  params.std_dev[0] = 0.23f;
  params.std_dev[1] = 1.0f;
  params.exponents[0] = 1.5f;
  params.exponents[1] = 1.0f;
  return params;
}

struct Solver
{
  F1TenthBicycle model;
  RaceCost cost;
  Feedback feedback{&model, dt};
  Sampler sampler{sampling_parameters()};
  RaceMppi controller{&model, &cost, &feedback, &sampler, dt, 1, 2.0f, 1.0f};

  Solver()
  {
    auto params = controller.getParams();
    params.dynamics_rollout_dim_ = dim3(64, 1, 1);
    // The split cost kernel requires its x dimension to fit the horizon.
    params.cost_rollout_dim_ = dim3(16, 1, 1);
    controller.setParams(params);
  }
};
}

extern "C" int berlin_mppi_grid_size()
{
  return grid_size;
}

extern "C" void* berlin_mppi_create()
{
  try { return new Solver(); }
  catch (const std::exception& error)
  {
    std::fprintf(stderr, "MPPI initialization: %s\n", error.what());
    return nullptr;
  }
}

extern "C" void berlin_mppi_destroy(void* solver)
{
  delete static_cast<Solver*>(solver);
}

extern "C" int berlin_mppi_plan(void* handle, const float* state, const float* reference,
                                const float* clearance, float origin_x, float origin_y, float* output)
{
  try
  {
    auto& solver = *static_cast<Solver*>(handle);
    RaceCostParams params;
    std::copy_n(reference, horizon * 4, params.reference);
    std::copy_n(clearance, grid_size * grid_size, params.clearance);
    params.origin_x = origin_x;
    params.origin_y = origin_y;
    solver.cost.setParams(params);
    const F1TenthBicycle::state_array initial = Eigen::Map<const F1TenthBicycle::state_array>(state);
    solver.controller.slideControlSequence(1);
    const auto previous = solver.controller.getControlSeq();
    solver.controller.computeControl(initial, 1);
    auto path = solver.controller.getTargetStateSeq();
    const auto is_clear = [&solver](const auto& trajectory) {
      if (!trajectory.allFinite())
      {
        return false;
      }
      for (int step = 0; step < horizon; ++step)
      {
        if (solver.cost.footprintClearance(trajectory.col(step).data()) < 0.19f)
        {
          return false;
        }
      }
      return true;
    };
    bool clear = is_clear(path);
    if (!clear && initial[3] > 0.2f)
    {
      // Try a braking rollout while preserving the last steering sequence.
      // Publish only a new MPPI solution that passes the full footprint check.
      auto seed = previous;
      seed.row(1).setConstant(-2.0f);
      solver.controller.updateImportanceSampler(seed);
      solver.controller.computeControl(initial, 1);
      path = solver.controller.getTargetStateSeq();
      clear = is_clear(path);
      if (!clear)
      {
        return 0;
      }
    }
    const auto progress = [&initial](const auto& trajectory) {
      return (trajectory.template topRows<2>().col(horizon - 1) -
              initial.template head<2>()).norm();
    };
    if (initial[3] <= 0.2f && (!clear || progress(path) < 0.16f))
    {
      // A stationary rollout can be collision-free and still leave the car stuck.
      // Seed the same MPPI sampler with gentle forward maneuvers on both sides.
      for (float steering : {0.0f, -0.30f, 0.30f})
      {
        RaceMppi::control_trajectory seed = RaceMppi::control_trajectory::Zero();
        seed.row(0).setConstant(steering);
        seed.row(1).head(horizon / 2).setConstant(0.65f);
        solver.controller.updateImportanceSampler(seed);
        solver.controller.computeControl(initial, 1);
        path = solver.controller.getTargetStateSeq();
        if (is_clear(path) && progress(path) >= 0.16f)
        {
          std::copy_n(path.data(), horizon * 4, output);
          return 1;
        }
      }
      return 0;
    }
    std::copy_n(path.data(), horizon * 4, output);
    return 1;
  }
  catch (const std::exception& error)
  {
    std::fprintf(stderr, "MPPI planning: %s\n", error.what());
    return -1;
  }
}
