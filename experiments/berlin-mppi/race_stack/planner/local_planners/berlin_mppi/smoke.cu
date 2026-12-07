#include "bicycle.cuh"

#include <mppi/controllers/MPPI/mppi_controller.cuh>
#include <mppi/cost_functions/quadratic_cost/quadratic_cost.cuh>
#include <mppi/feedback_controllers/DDP/ddp.cuh>

#include <iostream>

int main(int argc, char** argv)
{
  if (argc != 4)
  {
    std::cerr << "Usage: berlin_mppi_smoke START_X START_Y START_YAW\n";
    return 2;
  }

  constexpr int horizon = 30;
  constexpr int samples = 1024;
  constexpr float dt = 0.05f;
  using Cost = QuadraticCost<F1TenthBicycle>;
  using Feedback = DDPFeedback<F1TenthBicycle, horizon>;
  using Sampler = mppi::sampling_distributions::GaussianDistribution<F1TenthParams>;

  F1TenthBicycle model;
  Cost cost;
  Feedback feedback(&model, dt);
  Sampler::SAMPLING_PARAMS_T noise;
  noise.std_dev[0] = 0.18f;
  noise.std_dev[1] = 0.8f;
  Sampler sampler(noise);

  F1TenthBicycle::state_array state;
  state << std::stof(argv[1]), std::stof(argv[2]), std::stof(argv[3]), 0.0f;
  auto params = cost.getParams();
  params.s_goal[0] = state[0] + 1.0f * std::cos(state[2]);
  params.s_goal[1] = state[1] + 1.0f * std::sin(state[2]);
  params.s_goal[2] = state[2];
  params.s_goal[3] = 1.0f;
  params.s_coeffs[0] = 8.0f;
  params.s_coeffs[1] = 8.0f;
  params.s_coeffs[2] = 2.0f;
  params.s_coeffs[3] = 2.0f;
  cost.setParams(params);

  VanillaMPPIController<F1TenthBicycle, Cost, Feedback, horizon, samples, Sampler> controller(
      &model, &cost, &feedback, &sampler, dt, 1, 1.0f, 1.0f);
  auto controller_params = controller.getParams();
  controller_params.dynamics_rollout_dim_ = dim3(64, 1, 1);
  controller_params.cost_rollout_dim_ = dim3(64, 1, 1);
  controller.setParams(controller_params);

  for (int iteration = 0; iteration < 5; ++iteration)
  {
    controller.computeControl(state, 1);
  }
  const auto prediction = controller.getTargetStateSeq();
  const auto end = prediction.col(horizon - 1);
  const float forward = (end[0] - state[0]) * std::cos(state[2]) +
                        (end[1] - state[1]) * std::sin(state[2]);
  std::cout << "Start: " << state.transpose() << "\nPredicted end: " << end.transpose()
            << "\nForward progress: " << forward << " m\n";
  return prediction.allFinite() && prediction.row(3).minCoeff() >= 0.0f && forward > 0.1f ? 0 : 1;
}
