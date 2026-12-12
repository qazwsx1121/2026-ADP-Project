// biased_mppi_node.cpp
// [담당] 이 파일의 함수는 모두 국소이 담당 (pose_stamp_clock.hpp 의 PoseStampClock 클래스만 이해담 담당)
//
// Biased-MPPI (Trevisan & Alonso-Mora, RA-L 2024, "Biased-MPPI: Informing Sampling-Based Model Predictive Control
// by Fusing Ancillary Controllers") for the ForzaETH race stack, ported to C++ from the authors' reference planner
// tud-amr/mppi_torch (mppi_torch/mppi.py, mppi_mode "simple", sample_other_priors=True).
//
// What is ported 1:1 from MPPIPlanner (simple mode):
//   - U (T x nu) is shifted by one step each cycle (warm start)
//   - K perturbed sequences  U + noise  (Gaussian, diag sigma), bounded to [u_min, u_max]
//   - the last sample is U itself (sample_previous_plan), the second-to-last is the null action (sample_null_action)
//   - the first n samples are REPLACED by ancillary controllers ("priors"), evaluated closed loop on their own
//     rollout state at every step t (prior(state, t))  <- the "bias" of Biased-MPPI
//   - weights w_k = exp(-(c_k - min c) / lambda) / eta ;  U += sum_k w_k (u_k - U)   (prior samples included)
//   - lambda adaptation: eta > eta_u_bound -> lambda *= 0.9 ; eta < eta_l_bound -> lambda *= 1.2
//   - Savitzky-Golay filter (window 9, order 2, mode interp) on the returned sequence, first element applied
// Differences: U's last element is repeated on the shift (torch.roll wraps the first element to the end);
// the robot model, the cost and the ancillary controllers are written for this car (below).
//
// Everything runs in the car frame of the current (latency-compensated) pose:
//   in : /scan (LaserScan), /car_state/odom (Odometry), /global_waypoints_scaled (f110_msgs/WpntArray)
//   out: /drive (AckermannDriveStamped)  [steering AND speed come from Biased-MPPI]
//   viz: /mppi/best_path, /mppi/candidate_paths (priors), /mppi/local_costmap, /mppi/calculation_time [ms],
//        /mppi/collision_rate, /mppi/cost, /mppi/speed, /mppi/prior_weight, /mppi/lambda
//
// Control u = [steering angle command, speed command].
// Model (f1tenth_gym's pid + kinematic single track): steering moves to the command at <= max_steer_vel;
// speed follows a = clamp(speed_gain * (v_cmd - v), -max_decel, max_accel); x' = v cos yaw, yaw' = v tan(steer) / L.
// Cost per step: collision with the lidar obstacle field (3 circles on the car body), clearance margin,
// lateral offset from the raceline, raceline speed tracking, heading error, steering-rate.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <vector>
#include <cstdio>

#include <omp.h>

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <f110_msgs/msg/wpnt_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "pose_stamp_clock.hpp"

namespace {

constexpr int NU = 2;  // [steer, speed]
constexpr int STEER = 0;
constexpr int SPEED = 1;

// [12/10] O(1): the while-loop version took seconds when the particle filter diverged (weights nan, "Resetting to uniform")
// and published a huge yaw: 2.8 s control stalls in B10 o3 seed 2026 and B11 o5 seed 42, both ended at a wall.
double wrap(double a) { return std::isfinite(a) ? std::remainder(a, 2.0 * M_PI) : 0.0; }
double yaw_from_quat(double x, double y, double z, double w) { return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)); }
double steady_sec() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

struct Wp {  // raceline point (map frame, or car frame after transform)
  double x, y, psi, v, dl, dr;
};

struct State {
  double x, y, yaw, v, steer;
};

struct Prior {  // ancillary controller: pure pursuit on the raceline shifted by `offset` [m, + = left], speed = scale * raceline speed
  double offset;
  double speed_scale;
  bool gap = false;  // [12/10 B4] follow-the-gap on the lidar distance field instead of pure pursuit
  double rev_time = 0.0;  // [12/10 B11] reverse with full steer rev_dir for rev_time [s] first, then the pure pursuit above
  int rev_dir = 0;
};

// Euclidean distance transform (Felzenszwalb & Huttenlocher), 1-D pass on squared distances
void edt_1d(const float* f, int n, float* d, int* v, float* z) {
  int k = 0;
  v[0] = 0;
  z[0] = -1e20f;
  z[1] = 1e20f;
  for (int q = 1; q < n; ++q) {
    float s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0f * q - 2.0f * v[k]);
    while (s <= z[k]) {
      --k;
      s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2.0f * q - 2.0f * v[k]);
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = 1e20f;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < q) ++k;
    d[q] = (q - v[k]) * (q - v[k]) + f[v[k]];
  }
}

}  // namespace

class BiasedMPPINode : public rclcpp::Node {
 public:
  BiasedMPPINode() : Node("biased_mppi") {
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/scan");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/car_state/odom");
    wpnts_topic_ = declare_parameter<std::string>("waypoints_topic", "/global_waypoints_scaled");
    drive_topic_ = declare_parameter<std::string>("drive_topic", "/drive");
    robot_frame_param_ = declare_parameter<std::string>("robot_frame_id", "");
    drive_enabled_ = declare_parameter<bool>("drive_publish_enabled", true);
    dt_ctrl_ = declare_parameter<double>("control_sampling_time", 0.025);
    latency_comp_ = declare_parameter<bool>("pose_latency_comp", true);
    latency_max_ = declare_parameter<double>("pose_latency_max", 0.4);
    laser_offset_x_ = declare_parameter<double>("laser_offset_x", 0.275);
    // [12/11 B31] lidar shadow [m] (0 = off): the lidar sees only the near faces of an obstacle, so the gap between its far
    // side and the wall looks wider than it is. Seed 306 lap 10 (hairpin, obstacles s22.6 / s25.1): the right gap of the
    // second obstacle (0.35~0.41 m, too narrow for the 0.31 x 0.58 car) was taken every time (B20s185 stopped, B25/B28 hit).
    shadow_depth_ = declare_parameter<double>("obstacle_field.shadow_depth", 0.0);
    threads_ = declare_parameter<int>("thread_num", 4);
    viz_priors_ = declare_parameter<bool>("visualize_priors", false);
    costmap_every_ = declare_parameter<int>("publish_costmap_every", 0);
    // [12/10] diagnosis: one CSV line per cycle (pose, best sample, each prior's cost/collision, random samples), off when empty
    const auto dump = declare_parameter<std::string>("debug.dump_file", "");
    if (!dump.empty()) dump_ = std::fopen(dump.c_str(), "w");

    // --- mppi_torch MPPIConfig (simple mode) ---
    K_ = declare_parameter<int>("mppi.num_samples", 1000);
    T_ = declare_parameter<int>("mppi.horizon", 30);
    dt_ = declare_parameter<double>("mppi.dt", 0.05);
    // [12/10 B3] horizon by distance: dt = clamp(horizon_dist / (T * max(v, 0.5)), dt_min, dt_max), 0 = fixed dt.
    // With a fixed 1.5 s the car crawling at 0.3 m/s saw 0.45 m ahead: no way around an obstacle, and stopping looked best.
    // The warm start is then shifted by the real elapsed time (control period) with interpolation.
    horizon_dist_ = declare_parameter<double>("mppi.horizon_dist", 0.0);
    dt_min_ = declare_parameter<double>("mppi.dt_min", 0.03);
    dt_max_ = declare_parameter<double>("mppi.dt_max", 0.15);
    dt_prev_ = dt_;
    lambda_ = declare_parameter<double>("mppi.lambda", 1.0);
    update_lambda_ = declare_parameter<bool>("mppi.update_lambda", true);
    eta_u_ = declare_parameter<double>("mppi.eta_u_bound", 50.0);
    eta_l_ = declare_parameter<double>("mppi.eta_l_bound", 10.0);
    lambda_min_ = declare_parameter<double>("mppi.lambda_min", 1e-3);
    lambda_max_ = declare_parameter<double>("mppi.lambda_max", 1e5);
    const auto sigma = declare_parameter<std::vector<double>>("mppi.noise_sigma", {0.04, 1.0});  // variances (diag)
    sample_null_ = declare_parameter<bool>("mppi.sample_null_action", true);
    sample_prev_ = declare_parameter<bool>("mppi.sample_previous_plan", true);
    sample_priors_ = declare_parameter<bool>("mppi.sample_other_priors", true);
    filter_u_ = declare_parameter<bool>("mppi.filter_u", true);
    seed_ = declare_parameter<int>("mppi.seed_val", 0);
    for (int i = 0; i < NU; ++i) noise_std_[i] = std::sqrt(std::max(0.0, sigma.at(i)));

    // --- vehicle (f1tenth_gym defaults) ---
    wheelbase_ = declare_parameter<double>("vehicle.wheelbase", 0.3302);
    max_steer_ = declare_parameter<double>("vehicle.max_steer", 0.4189);
    max_steer_vel_ = declare_parameter<double>("vehicle.max_steer_vel", 3.2);
    speed_gain_ = declare_parameter<double>("vehicle.speed_gain", 4.755);
    max_accel_ = declare_parameter<double>("vehicle.max_accel", 9.51);
    // [12/11 B52] acceleration limit for the car (0 = off): the speed command is kept <= v + cmd_accel / speed_gain (the gym
    // speed loop then accelerates at <= cmd_accel) and the model uses the same limit. B46/B50/B51: the command jumped from
    // ~4 to 8~9 m/s the moment the brake cap released between obstacles (car accelerated at ~10 m/s^2) and hit the next one.
    cmd_accel_ = declare_parameter<double>("vehicle.cmd_accel", 0.0);
    // [12/11 B54] visibility speed cap (0 = off): speed command <= sqrt(vis_speed^2 + 2 vis_decel (visible raceline length -
    // vis_margin)). B46 50 laps seed 5 (twice) and B51/B53 seed 12: 7.7~8.5 m/s into the first corner after the straight,
    // obstacles just behind the corner (hidden by the inner wall) seen < 2 m before, wall hit at s2~3.
    vis_decel_ = declare_parameter<double>("mppi.vis_decel", 0.0);
    vis_speed_ = declare_parameter<double>("mppi.vis_speed", 3.5);
    vis_margin_ = declare_parameter<double>("mppi.vis_margin", 0.5);
    vis_tol_ = declare_parameter<double>("mppi.vis_tol", 0.3);
    max_decel_ = declare_parameter<double>("vehicle.max_decel", 9.51);
    v_max_ = declare_parameter<double>("vehicle.max_speed", 10.0);
    v_min_ = declare_parameter<double>("vehicle.min_speed", 0.0);
    body_offsets_ = declare_parameter<std::vector<double>>("vehicle.collision_offsets", {-0.19, 0.0, 0.19});
    body_radius_ = declare_parameter<double>("vehicle.collision_radius", 0.17);
    // [12/10 B5] tyre friction: path curvature limited to max_lat_accel / v^2 (0 = pure kinematic model). The simulator is a
    // single-track model with mu = 1.05: at 3.3 m/s full steer (kinematic radius 0.74 m) would need 14.7 m/s^2 and the car
    // understeers. Seed 2026 lap 2: MPPI accelerated to 3.3 m/s at full steer around the hairpin apex into the outer wall.
    max_lat_accel_ = declare_parameter<double>("vehicle.max_lat_accel", 0.0);

    // --- cost ---
    w_coll_ = declare_parameter<double>("cost.collision", 1e4);
    // [12/10 B1] true: after the first collision every remaining step costs `collision` (the car stops at the wall).
    // false (B0): only steps inside an obstacle cost -> driving fast THROUGH a wall looked cheaper than stopping
    // (seed 2026: all samples colliding at the hairpin, MPPI accelerated to 3.4 m/s at full steer into the wall).
    coll_latch_ = declare_parameter<bool>("cost.collision_latch", false);
    // [12/10 B10] with the latch: after the first hit the predicted car stays where it hit (it would stop there). Otherwise
    // a fast sample drove through an obstacle, came out with zero overlap and looked cheaper than one stopped at it
    // (B9 seed 2026 o5 lap 5: full steer + 3.9 m/s into the obstacle while 98% of the samples collided).
    coll_freeze_ = declare_parameter<bool>("cost.collision_freeze", false);
    // [12/10 B2] + penetration * (overlap depth [m]) at every step in collision (also after the latch). Without it a car
    // already touching the wall in the model gives every sample the same cost and nothing steers it away (seed 301).
    w_pen_ = declare_parameter<double>("cost.penetration", 0.0);
    clear_margin_ = declare_parameter<double>("cost.clearance_margin", 0.30);
    // [12/11 B44] margin + clearance_margin_v * (v - clearance_margin_v0) above that speed (0 = off). B40dbg seed 304 lap 1: at
    // 7~8 m/s the raceline prior (best, cost ~70) passed an obstacle at d +0.9 from d +0.5, a graze; the same lap crashed in B40.
    clear_margin_v_ = declare_parameter<double>("cost.clearance_margin_v", 0.0);
    // [12/11 B45] stall escape (0 = off). B44 seeds 304 lap 7 / 306 lap 10: stopped at the hairpin s24.3 for the rest of the run
    // (B34dbg: standing still ~1,500 < free follow-the-gap ~3,000). The extra cost grows while the car stays stopped.
    stall_w_ = declare_parameter<double>("cost.stall_weight", 0.0);
    stall_after_ = declare_parameter<double>("cost.stall_after", 1.5);
    // [12/11 B47] stall cost on samples that end < 0.5 m from the start in any direction (false: < 0.5 m ahead along the raceline).
    // B46 50 laps seeds 304/6: stopped 700 s at the hairpin; forward samples collide (frozen) and reverse / three-point samples
    // also end < 0.5 m ahead, so every sample paid the same and nothing changed.
    stall_any_dir_ = declare_parameter<bool>("cost.stall_any_dir", false);
    // [12/11 B48] with stall_any_dir: the sample must also have moved 0.25 m (reverse is limited to 0.4 m/s) within this time (0 = horizon end only). B47dbg seed
    // 304: all 12 priors collided, the best free samples cost ~1,440 with no stall cost: they moved >= 0.5 m only late in the
    // 4.5 s horizon, so the first command stayed ~0 every cycle (the plan kept postponing the move).
    stall_check_time_ = declare_parameter<double>("cost.stall_check_time", 0.0);
    // [12/11 B51] obstacle-aware reference speed (0 = off). B46/B50 50 laps: the speed command jumped to 7~8 m/s between
    // obstacles while 70~90 % of the samples collided (seeds 3, 8, 10: s15.7 -> hit at s18.6; seed 10: s44 at 7.4 m/s):
    // the reference speed knew only the raceline curvature.
    obs_speed_ = declare_parameter<double>("cost.obs_speed", 0.0);
    obs_decel_ = declare_parameter<double>("cost.obs_decel", 5.0);
    obs_bound_margin_ = declare_parameter<double>("cost.obs_bound_margin", 0.25);
    clear_margin_v0_ = declare_parameter<double>("cost.clearance_margin_v0", 4.0);
    // [12/11 B53] clearance weight + clearance_w_v per m/s above clearance_margin_v0 (0 = off). B52 50 laps seed 10: at 4~5.5 m/s
    // the car took the 0.5 m gap left of an obstacle (1.4 m free on the right) and hit the wall: with clearance 100 (B37, for
    // the hairpin deadlock) a tight gap costs little more than a wide one. Low speed (hairpins) keeps 100.
    clear_w_v_ = declare_parameter<double>("cost.clearance_w_v", 0.0);
    w_clear_ = declare_parameter<double>("cost.clearance", 300.0);
    w_lat_ = declare_parameter<double>("cost.lateral", 2.0);
    w_speed_ = declare_parameter<double>("cost.speed", 1.0);
    w_head_ = declare_parameter<double>("cost.heading", 1.0);
    w_steer_rate_ = declare_parameter<double>("cost.steer_rate", 0.05);
    w_bound_ = declare_parameter<double>("cost.track_bound", 0.0);
    speed_scale_ = declare_parameter<double>("cost.reference_speed_scale", 1.0);
    // [12/10 B16] + progress * max(0, distance at the reference speed - distance along the raceline over the rollout) [per m],
    // 0 = off. Seed 302 lap 8 (B15 dump): stopped at the outer wall of the hairpin for 25 s,
    // standing still cost 155 (speed term only) while the only free prior (follow the gap) cost 620~730 (clearance near walls).
    w_prog_ = declare_parameter<double>("cost.progress", 0.0);
    // [12/11 B36] + progress_slow while |v| < progress_slow_v (0 = off). B34dbg seed 304 lap 7 (hairpin, obstacles 1 m apart):
    // stopped 100+ s, the follow-the-gap priors were free (cost ~3,000) but standing still cost ~1,500 (progress 100 x 13 m).
    // B35 (progress 250 everywhere): 3 crashes at s43~46, braking for an obstacle at 7 m/s also looked like a deficit.
    w_prog_slow_ = declare_parameter<double>("cost.progress_slow", 0.0);
    // [12/11 B38] clearance weight while |v| < clearance_slow_v (< 0 = off). B37 (clearance 100 everywhere) got the car out of
    // the hairpin deadlock (seed 304 lap 7) but hit the wall inside a 4-obstacle cluster at 2~3 m/s (seed 4 lap 2), which B20s185
    // (300) passed: lower the weight only where the deadlock happens (standing still).
    clear_slow_ = declare_parameter<double>("cost.clearance_slow", -1.0);
    // [12/11 B41] brake cap: limit the steered arc's curvature to max_lat_accel / speed^2, like step() does (false = commanded
    // steer). B40 seeds 304/306: right-hand bend s42~46 at 7~8 m/s, the model can only turn 8/v^2 < road curvature, so the car
    // drifted outside onto an obstacle at d +0.6~0.9 while the cap checked the tighter (free) commanded arc and kept accelerating.
    brake_arc_lat_ = declare_parameter<bool>("mppi.brake_arc_latlimit", false);
    // [12/11 B43] B40 seeds 304/306 (and B39/B42): bend s42~46, obstacle at d +0.6~0.9 with room on both sides; 50~70 % of the
    // samples collided for ~1 s while the output kept accelerating straight at it (left- and right-passing samples averaged)
    avg_check_ = declare_parameter<bool>("mppi.avg_check", false);
    clear_slow_v_ = declare_parameter<double>("cost.clearance_slow_v", 1.0);
    prog_slow_v_ = declare_parameter<double>("cost.progress_slow_v", 1.0);
    // [12/11 B24] reference speed <= sqrt(ref_lat_accel / |raceline curvature|) (0 = off), then a backward pass so it is reached
    // braking at <= ref_decel (0 = no pass). B20s20 (scale 2.0): 5 of 6 crashes at s40~45, a long gentle bend (R ~7 m) whose
    // reference (8.7~9 m/s) needs 11 m/s^2 > max_lat_accel 8: the car drifted to the outside (d +0.2 -> +0.8), where the
    // obstacles stood, with no curvature left to dodge.
    ref_lat_accel_ = declare_parameter<double>("cost.ref_lat_accel", 0.0);
    ref_decel_ = declare_parameter<double>("cost.ref_decel", 0.0);
    // [12/10 B17] every sample's speed command <= sqrt(2 * brake_decel * (free length straight ahead - brake_margin)) at the
    // predicted state (0 = off). Seed 999 lap 4: four obstacles 1 m apart, 97% of the samples collided and the survivors
    // accelerated to 5.5 m/s inside the cluster.
    brake_decel_ = declare_parameter<double>("mppi.brake_decel", 0.0);
    brake_margin_ = declare_parameter<double>("mppi.brake_margin", 0.3);
    // [12/10 B18] the cap never goes below brake_vmin (slow manoeuvring is left to the collision cost). B17 seed 42 lap 1:
    // between two obstacles of an S every arc was short, speeds were capped to ~0 and the car dithered for 155 s.
    brake_vmin_ = declare_parameter<double>("mppi.brake_vmin", 0.0);
    // [12/11 B26] free length = max(along the steered arc, along the raceline shifted to the sample's lateral offset). The arc
    // alone runs into the outer wall of every bend ahead: B20s185/B25 both top out at ~8 m/s = sqrt(2 * 5 * (6.7 - 0.3)), with the
    // same speed per 2 m bin whatever the reference (scale 1.85 or 2.0 + curvature cap).
    brake_lane_ = declare_parameter<bool>("mppi.brake_lane", false);
    // [12/10 B12] speed command <= speed_cap * reference speed + speed_cap_add at the predicted position (0 = off), for every
    // sample before it is rolled out (the update then averages capped actions). B10 seed 42: while dodging, a sample at
    // 5.4 m/s (reference 3.0) won and the car reached the hairpin at 4.1 m/s (reference 2.3): beyond the 4 m horizon.
    speed_cap_ = declare_parameter<double>("mppi.speed_cap", 0.0);
    speed_cap_add_ = declare_parameter<double>("mppi.speed_cap_add", 0.5);
    // [12/10 B7] speed cost on the speed ALONG the raceline (v cos(heading error)) instead of |v|. With |v| the car circled for
    // 60 s in the open area before two obstacles it could only pass slowly (seed 2026 lap 5): circling at 2.5 m/s looked
    // cheaper than creeping through.
    speed_along_ = declare_parameter<bool>("cost.speed_along", false);

    // --- ancillary controllers (priors) ---
    const auto p_off = declare_parameter<std::vector<double>>("priors.offsets", {0.0, 0.4, -0.4, 0.0});
    const auto p_vs = declare_parameter<std::vector<double>>("priors.speed_scales", {1.0, 1.0, 1.0, 0.5});
    for (size_t i = 0; i < std::min(p_off.size(), p_vs.size()); ++i) priors_.push_back({p_off[i], p_vs[i]});
    la_off_ = declare_parameter<double>("priors.lookahead_offset", 0.5);
    la_time_ = declare_parameter<double>("priors.lookahead_time", 0.25);
    la_min_ = declare_parameter<double>("priors.lookahead_min", 0.6);
    la_max_ = declare_parameter<double>("priors.lookahead_max", 3.0);
    // [12/10 B4] follow-the-gap priors, one per speed scale (empty = none). Closed loop on each predicted state: rays are
    // sphere-traced in the lidar distance field (free while clearance > collision_radius + gap.margin); the ray with the best
    // score = free length / range - gap.align * |angle - angle to the raceline lookahead point| is followed by pure pursuit.
    // Seed 301 lap 3: two obstacles 2 m apart in the hairpin needed "right, then left"; the offset priors cannot make that.
    for (double vs : declare_parameter<std::vector<double>>("priors.gap_speed_scales", std::vector<double>{})) priors_.push_back({0.0, vs, true});
    // [12/10 B11] three-point-turn priors: for each time, reverse at priors.reverse_speed with full left / full right steer,
    // then pure pursuit on the raceline at priors.reverse_speed_scale. B10 seed 42: stopped nose-first at the outer wall of
    // the hairpin, the samples reversed straight (noise around a forward plan), so every forward try ended closer to the wall.
    rev_speed_ = declare_parameter<double>("priors.reverse_speed", -0.8);
    {
      const double vs = declare_parameter<double>("priors.reverse_speed_scale", 0.6);
      // [12/10 B15] after reversing, follow the gap instead of pure pursuit on the raceline. Seed 302 lap 8: obstacles in the
      // hairpin needed "outside, then inside"; stopped near the outer wall for 60 s, the reverse-then-raceline priors drove
      // back into the first obstacle.
      const bool then_gap = declare_parameter<bool>("priors.reverse_then_gap", false);
      for (double tr : declare_parameter<std::vector<double>>("priors.reverse_times", std::vector<double>{}))
        for (int dir : {1, -1}) priors_.push_back({0.0, vs, then_gap, tr, dir});
    }
    gap_rays_ = declare_parameter<int>("priors.gap.rays", 25);
    gap_fov_ = declare_parameter<double>("priors.gap.half_fov", 1.2);
    gap_margin_ = declare_parameter<double>("priors.gap.margin", 0.08);
    gap_align_ = declare_parameter<double>("priors.gap.align", 0.3);
    gap_rmin_ = declare_parameter<double>("priors.gap.range_min", 1.5);
    gap_rtime_ = declare_parameter<double>("priors.gap.range_time", 0.6);
    gap_rmax_ = declare_parameter<double>("priors.gap.range_max", 4.0);
    gap_decel_ = declare_parameter<double>("priors.gap.decel", 3.0);

    // --- local obstacle field from the lidar (car frame) ---
    grid_res_ = declare_parameter<double>("obstacle_field.resolution", 0.05);
    grid_x0_ = declare_parameter<double>("obstacle_field.x_min", -3.0);
    grid_y0_ = -declare_parameter<double>("obstacle_field.half_width", 6.0);
    const double gx_len = declare_parameter<double>("obstacle_field.x_max", 11.0) - grid_x0_;
    grid_nx_ = static_cast<int>(std::ceil(gx_len / grid_res_));
    grid_ny_ = static_cast<int>(std::ceil(-2.0 * grid_y0_ / grid_res_));
    dist_.assign(static_cast<size_t>(grid_nx_) * grid_ny_, 0.0f);

    if (K_ < static_cast<int>(priors_.size()) + 3) K_ = static_cast<int>(priors_.size()) + 3;
    U_.assign(static_cast<size_t>(T_) * NU, 0.0);
    pert_.assign(static_cast<size_t>(K_) * T_ * NU, 0.0);
    cost_.assign(K_, 0.0);
    coll_.assign(K_, 0);
    rngs_.clear();
    for (int i = 0; i < std::max(1, threads_); ++i) rngs_.emplace_back(static_cast<unsigned>(seed_ * 1000 + i));
    init_savgol();

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(scan_topic_, rclcpp::SensorDataQoS(),
                                                                 [this](sensor_msgs::msg::LaserScan::SharedPtr m) {
                                                                   std::lock_guard<std::mutex> lk(mtx_);
                                                                   scan_ = m;
                                                                 });
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>(odom_topic_, 10, [this](nav_msgs::msg::Odometry::SharedPtr m) { on_odom(*m); });
    sub_wpnts_ = create_subscription<f110_msgs::msg::WpntArray>(wpnts_topic_, 10,
                                                                [this](f110_msgs::msg::WpntArray::SharedPtr m) { on_waypoints(*m); });

    pub_drive_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic_, 1);
    pub_best_ = create_publisher<nav_msgs::msg::Path>("/mppi/best_path", 1);
    pub_priors_ = create_publisher<visualization_msgs::msg::MarkerArray>("/mppi/candidate_paths", 1);
    pub_costmap_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/mppi/local_costmap", 1);
    pub_calc_ = create_publisher<std_msgs::msg::Float32>("/mppi/calculation_time", 1);
    pub_coll_ = create_publisher<std_msgs::msg::Float32>("/mppi/collision_rate", 1);
    pub_cost_ = create_publisher<std_msgs::msg::Float32>("/mppi/cost", 1);
    pub_speed_ = create_publisher<std_msgs::msg::Float32>("/mppi/speed", 1);
    pub_prior_w_ = create_publisher<std_msgs::msg::Float32>("/mppi/prior_weight", 1);
    pub_lambda_ = create_publisher<std_msgs::msg::Float32>("/mppi/lambda", 1);

    timer_ = create_wall_timer(std::chrono::duration<double>(dt_ctrl_), [this]() { control_loop(); });
    RCLCPP_INFO(get_logger(), "Biased-MPPI ready: K=%d T=%d dt=%.3f (%.2f s), %zu priors, null=%d prev=%d, lambda0=%.3g, %.0f Hz, threads=%d, drive_publish_enabled=%s",
                K_, T_, dt_, T_ * dt_, priors_.size(), sample_null_, sample_prev_, lambda_, 1.0 / dt_ctrl_, threads_,
                drive_enabled_ ? "true" : "false");
  }

 private:
  // ==================================================================== inputs
  void on_odom(const nav_msgs::msg::Odometry& m) {
    std::lock_guard<std::mutex> lk(mtx_);
    const auto stamp = rclcpp::Time(m.header.stamp, get_clock()->get_clock_type());
    const double recv = steady_sec();
    const auto lat = pose_clock_.receive(stamp.nanoseconds(), now().nanoseconds(), recv);
    const auto& q = m.pose.pose.orientation;
    if (!std::isfinite(m.pose.pose.position.x) || !std::isfinite(m.pose.pose.position.y) || !std::isfinite(q.z) || !std::isfinite(q.w) ||
        !std::isfinite(m.twist.twist.linear.x) || !std::isfinite(m.twist.twist.angular.z)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "non-finite pose ignored");
      return;
    }
    pose_v_ = m.twist.twist.linear.x;
    pose_wz_ = m.twist.twist.angular.z;
    if (!lat) return;  // repeated PF pose with a fresh twist
    pose_x_ = m.pose.pose.position.x;
    pose_y_ = m.pose.pose.position.y;
    pose_yaw_ = yaw_from_quat(q.x, q.y, q.z, q.w);
    pose_lat_ = *lat;
    pose_recv_ = recv;
    map_frame_ = m.header.frame_id;
    if (robot_frame_.empty()) robot_frame_ = robot_frame_param_.empty() ? m.child_frame_id : robot_frame_param_;
    odom_ok_ = true;
  }

  void on_waypoints(const f110_msgs::msg::WpntArray& msg) {
    if (msg.wpnts.size() < 3) return;
    std::vector<Wp> w;
    std::vector<double> kap;
    for (const auto& p : msg.wpnts) {
      w.push_back({p.x_m, p.y_m, 0.0, p.vx_mps * speed_scale_, p.d_left, p.d_right});
      kap.push_back(p.kappa_radpm);
    }
    while (w.size() > 3 && std::hypot(w.back().x - w.front().x, w.back().y - w.front().y) < 1e-3) w.pop_back();  // closing duplicate
    const size_t n = w.size();
    if (ref_lat_accel_ > 0.0) {  // [12/11 B24] curvature cap + braking pass on the (scaled) reference speed
      for (size_t i = 0; i < n; ++i) w[i].v = std::min(w[i].v, std::sqrt(ref_lat_accel_ / std::max(1e-3, std::abs(kap[i]))));
      if (ref_decel_ > 0.0)
        for (int pass = 0; pass < 2; ++pass)  // closed loop: twice around covers the wrap
          for (int i = static_cast<int>(n) - 1; i >= 0; --i) {
            const Wp& b = w[(i + 1) % n];
            const double ds = std::hypot(b.x - w[i].x, b.y - w[i].y);
            w[i].v = std::min(w[i].v, std::sqrt(b.v * b.v + 2.0 * ref_decel_ * ds));
          }
    }
    for (size_t i = 0; i < n; ++i) {
      const auto& b = w[(i + 1) % n];
      w[i].psi = std::atan2(b.y - w[i].y, b.x - w[i].x);
    }
    double len = 0.0;
    for (size_t i = 0; i < n; ++i) len += std::hypot(w[(i + 1) % n].x - w[i].x, w[(i + 1) % n].y - w[i].y);
    std::lock_guard<std::mutex> lk(mtx_);
    if (!wp_ok_) RCLCPP_INFO(get_logger(), "raceline: %zu points, %.1f m", n, len);
    if (n != raceline_.size()) wp_idx_ = -1;
    raceline_ = std::move(w);
    wp_spacing_ = len / n;
    wp_ok_ = true;
  }

  // ==================================================================== per-cycle preprocessing
  // raceline window around the car, transformed to the car frame
  void build_local_raceline(double X, double Y, double yaw) {
    const int n = static_cast<int>(raceline_.size());
    auto d2 = [&](int i) { return std::pow(raceline_[i].x - X, 2) + std::pow(raceline_[i].y - Y, 2); };
    int best = 0;
    if (wp_idx_ < 0) {
      double bd = 1e18;
      for (int i = 0; i < n; ++i)
        if (d2(i) < bd) bd = d2(i), best = i;
    } else {
      double bd = 1e18;
      for (int k = -60; k <= 60; ++k) {
        const int i = ((wp_idx_ + k) % n + n) % n;
        if (d2(i) < bd) bd = d2(i), best = i;
      }
      if (bd > 4.0) {  // lost (e.g. relocalised): full search
        for (int i = 0; i < n; ++i)
          if (d2(i) < bd) bd = d2(i), best = i;
      }
    }
    wp_idx_ = best;
    const double behind = 2.0, ahead = v_max_ * T_ * dt_ + la_max_ + 2.0;
    const int nb = static_cast<int>(behind / std::max(1e-3, wp_spacing_)), na = static_cast<int>(ahead / std::max(1e-3, wp_spacing_));
    const double c = std::cos(yaw), s = std::sin(yaw);
    loc_.clear();
    for (int k = -nb; k <= na && static_cast<int>(loc_.size()) < n; ++k) {
      const Wp& w = raceline_[((best + k) % n + n) % n];
      const double dx = w.x - X, dy = w.y - Y;
      loc_.push_back({c * dx + s * dy, -s * dx + c * dy, wrap(w.psi - yaw), w.v, w.dl, w.dr});  // w.v already scaled
    }
    loc_start_ = nb;  // index of the nearest point in loc_
  }

  // [12/11 B51] obstacle-aware reference speed: a lidar point inside the track (track bounds of the map raceline minus
  // obs_bound_margin) ahead of the car is an obstacle; the reference speed before it is capped to
  // sqrt(obs_speed^2 + 2 obs_decel * distance). Walls are outside the bounds and do not count.
  void mark_obstacle_point(double px, double py) {
    if (loc_.empty() || px < -0.5) return;
    int bi = -1;
    double bd = 1e18;
    for (size_t i = loc_start_; i < loc_.size(); ++i) {
      const double d = (loc_[i].x - px) * (loc_[i].x - px) + (loc_[i].y - py) * (loc_[i].y - py);
      if (d < bd) bd = d, bi = static_cast<int>(i);
    }
    if (bi <= loc_start_ || bi + 1 >= static_cast<int>(loc_.size())) return;  // behind, beside or past the local raceline
    const Wp& w = loc_[bi];
    const double e = -std::sin(w.psi) * (px - w.x) + std::cos(w.psi) * (py - w.y);
    if (e < w.dl - obs_bound_margin_ && e > -w.dr + obs_bound_margin_) obs_idx_[bi] = 1;
  }
  // [12/11 B54] how far along the raceline ahead the lidar sees: the first raceline point whose beam is blocked before it
  // (by a wall in a corner or by an obstacle) ends the visible part
  double visible_raceline(const sensor_msgs::msg::LaserScan& scan, double lx, double ly, double lyaw) const {
    const int nr = static_cast<int>(scan.ranges.size());
    for (size_t i = loc_start_; i < loc_.size(); ++i) {
      const double dx = loc_[i].x - lx, dy = loc_[i].y - ly, r = std::hypot(dx, dy);
      if (r < 0.5) continue;
      const double a = wrap(std::atan2(dy, dx) - lyaw);
      const int k = static_cast<int>(std::lround((a - scan.angle_min) / scan.angle_increment));
      if (k < 0 || k >= nr) return (i - loc_start_) * wp_spacing_;  // out of the field of view
      const float rk = scan.ranges[k];
      if (std::isfinite(rk) && rk >= scan.range_min && rk < r - vis_tol_) return (i - loc_start_) * wp_spacing_;
    }
    return 1e9;
  }

  void cap_speed_at_obstacles() {
    n_obs_pts_ = 0;
    double dist = 1e9;  // distance to the next obstacle point ahead, walking backwards
    for (int i = static_cast<int>(loc_.size()) - 1; i >= 0; --i) {
      if (obs_idx_[i]) dist = 0.0, ++n_obs_pts_;
      else dist += wp_spacing_;
      if (dist < 1e8) loc_[i].v = std::min(loc_[i].v, std::sqrt(obs_speed_ * obs_speed_ + 2.0 * obs_decel_ * dist));
    }
  }

  // obstacle distance field [m] from the lidar points, car frame
  void build_obstacle_field(const sensor_msgs::msg::LaserScan& scan) {
    double lx = laser_offset_x_, ly = 0.0, lyaw = 0.0;
    if (!robot_frame_.empty() && !scan.header.frame_id.empty()) {
      try {
        const auto tf = tf_buffer_->lookupTransform(robot_frame_, scan.header.frame_id, tf2::TimePointZero);
        lx = tf.transform.translation.x;
        ly = tf.transform.translation.y;
        const auto& q = tf.transform.rotation;
        lyaw = yaw_from_quat(q.x, q.y, q.z, q.w);
      } catch (const tf2::TransformException&) {
      }
    }
    const int nx = grid_nx_, ny = grid_ny_;
    const float INF = 1e10f;
    if (obs_speed_ > 0.0) obs_idx_.assign(loc_.size(), 0);
    std::vector<float> f(static_cast<size_t>(nx) * ny, INF);
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const float r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) continue;
      const double a = scan.angle_min + i * scan.angle_increment + lyaw;
      const double px = lx + r * std::cos(a), py = ly + r * std::sin(a);
      const int ix = static_cast<int>(std::floor((px - grid_x0_) / grid_res_));
      const int iy = static_cast<int>(std::floor((py - grid_y0_) / grid_res_));
      if (ix < 0 || iy < 0 || ix >= nx || iy >= ny) continue;
      f[static_cast<size_t>(ix) * ny + iy] = 0.0f;
      if (obs_speed_ > 0.0) mark_obstacle_point(px, py);  // [12/11 B51]
      // [12/11 B31] the unseen back of what the beam hit: mark the ray behind the hit up to shadow_depth as occupied too
      for (double b = grid_res_; b <= shadow_depth_ + 1e-9; b += grid_res_) {
        const int jx = static_cast<int>(std::floor((lx + (r + b) * std::cos(a) - grid_x0_) / grid_res_));
        const int jy = static_cast<int>(std::floor((ly + (r + b) * std::sin(a) - grid_y0_) / grid_res_));
        if (jx < 0 || jy < 0 || jx >= nx || jy >= ny) break;
        f[static_cast<size_t>(jx) * ny + jy] = 0.0f;
      }
    }
    if (obs_speed_ > 0.0) cap_speed_at_obstacles();
    if (vis_decel_ > 0.0) vis_dist_ = visible_raceline(scan, lx, ly, lyaw);  // [12/11 B54]
    // 2-D EDT: along y (contiguous), then along x
    const int m = std::max(nx, ny);
    std::vector<float> col(m), out(m), z(m + 1);
    std::vector<int> v(m);
    for (int ix = 0; ix < nx; ++ix) {
      edt_1d(&f[static_cast<size_t>(ix) * ny], ny, out.data(), v.data(), z.data());
      std::copy(out.begin(), out.begin() + ny, f.begin() + static_cast<size_t>(ix) * ny);
    }
    for (int iy = 0; iy < ny; ++iy) {
      for (int ix = 0; ix < nx; ++ix) col[ix] = f[static_cast<size_t>(ix) * ny + iy];
      edt_1d(col.data(), nx, out.data(), v.data(), z.data());
      for (int ix = 0; ix < nx; ++ix) dist_[static_cast<size_t>(ix) * ny + iy] = std::sqrt(out[ix]) * static_cast<float>(grid_res_);
    }
  }

  double obstacle_dist(double x, double y) const {
    const int ix = static_cast<int>(std::floor((x - grid_x0_) / grid_res_));
    const int iy = static_cast<int>(std::floor((y - grid_y0_) / grid_res_));
    if (ix < 0 || iy < 0 || ix >= grid_nx_ || iy >= grid_ny_) return 1e3;  // outside the field: unknown = free
    return dist_[static_cast<size_t>(ix) * grid_ny_ + iy];
  }

  // nearest local raceline index, searched from a hint
  int nearest_loc(double x, double y, int hint) const {
    const int n = static_cast<int>(loc_.size());
    auto d2 = [&](int i) { return (loc_[i].x - x) * (loc_[i].x - x) + (loc_[i].y - y) * (loc_[i].y - y); };
    int i = std::clamp(hint, 0, n - 1);
    while (i + 1 < n && d2(i + 1) <= d2(i)) ++i;
    while (i > 0 && d2(i - 1) < d2(i)) --i;
    return i;
  }

  // ==================================================================== model, cost, priors
  void step(State& s, const double* u) const {
    const double ds = std::clamp(u[STEER] - s.steer, -max_steer_vel_ * dt_, max_steer_vel_ * dt_);
    s.steer = std::clamp(s.steer + ds, -max_steer_, max_steer_);
    const double a = std::clamp(speed_gain_ * (u[SPEED] - s.v), -max_decel_, cmd_accel_ > 0.0 ? std::min(max_accel_, cmd_accel_) : max_accel_);
    const double v_mid = s.v + 0.5 * a * dt_;
    double kappa = std::tan(s.steer) / wheelbase_;
    if (max_lat_accel_ > 0.0) {
      const double kmax = max_lat_accel_ / std::max(1e-3, v_mid * v_mid);
      kappa = std::clamp(kappa, -kmax, kmax);
    }
    const double yaw_mid = s.yaw + 0.5 * v_mid * kappa * dt_;
    s.x += v_mid * std::cos(yaw_mid) * dt_;
    s.y += v_mid * std::sin(yaw_mid) * dt_;
    s.yaw += v_mid * kappa * dt_;
    s.v = std::max(std::min(0.0, v_min_), s.v + a * dt_);  // [12/10 B9] reverse allowed when vehicle.min_speed < 0
  }

  double penetration(const State& s) const {
    const double cy = std::cos(s.yaw), sy = std::sin(s.yaw);
    double dmin = 1e3;
    for (double o : body_offsets_) dmin = std::min(dmin, obstacle_dist(s.x + o * cy, s.y + o * sy));
    return std::max(0.0, body_radius_ - dmin);
  }

  // returns the step cost; sets `hit` on collision
  double step_cost(const State& s, const double* u, const double* u_prev, int& hint, bool& hit) const {
    double c = 0.0;
    const double cy = std::cos(s.yaw), sy = std::sin(s.yaw);
    double dmin = 1e3;
    for (double o : body_offsets_) dmin = std::min(dmin, obstacle_dist(s.x + o * cy, s.y + o * sy));
    const double clear = dmin - body_radius_;
    if (clear < 0.0) {
      c += w_coll_ + w_pen_ * (-clear);
      hit = true;
    } else {
      const double m = clear_margin_ + clear_margin_v_ * std::max(0.0, s.v - clear_margin_v0_);  // [12/11 B44]
      const double wc = w_clear_eff_ + clear_w_v_ * std::max(0.0, s.v - clear_margin_v0_);  // [12/11 B53]
      if (clear < m) c += wc * (m - clear) * (m - clear);
    }
    hint = nearest_loc(s.x, s.y, hint);
    const Wp& w = loc_[hint];
    const double e = -std::sin(w.psi) * (s.x - w.x) + std::cos(w.psi) * (s.y - w.y);  // + = left of the raceline
    c += w_lat_ * e * e;
    const double he = wrap(s.yaw - w.psi);
    const double v_eff = speed_along_ ? s.v * std::cos(he) : s.v;
    c += w_speed_ * (v_eff - w.v) * (v_eff - w.v);
    c += w_head_ * he * he;
    const double sr = (u[STEER] - u_prev[STEER]) / dt_;
    c += w_steer_rate_ * sr * sr;
    if (w_bound_ > 0.0) {
      const double half = 0.5 * 0.31;
      const double out = std::max(e - (w.dl - half), -e - (w.dr - half));
      if (out > 0.0) c += w_bound_ * out * out;
    }
    return c;
  }

  // free length along a ray from (x, y) at heading th, up to L, keeping clearance r
  // [12/10 B17] free length along the arc of curvature k from (x, y, th), up to L, keeping clearance r. Straight rays
  // deadlocked B17 v1 (seed 7 lap 9): stopped at an obstacle, so every sample was capped to ~0 and could not turn.
  double arc_free(double x, double y, double th, double k, double L, double r) const {
    double t = 0.0;
    while (t < L) {
      const double d = obstacle_dist(x, y) - r;
      if (d <= 0.0) return t;
      const double ds = std::max(d, 0.5 * grid_res_);
      x += ds * std::cos(th + 0.5 * k * ds);
      y += ds * std::sin(th + 0.5 * k * ds);
      th += k * ds;
      t += ds;
    }
    return L;
  }

  // [12/11 B26] free length along the local raceline shifted sideways by the offset of (x, y) from loc_[hint], up to L, keeping
  // clearance r (sphere tracing along the polyline; past the end of the window = free)
  double lane_free(double x, double y, int hint, double L, double r) const {
    const int n = static_cast<int>(loc_.size());
    int k = std::clamp(hint, 0, n - 1);
    const Wp& w0 = loc_[k];
    const double e = -std::sin(w0.psi) * (x - w0.x) + std::cos(w0.psi) * (y - w0.y);
    double t = 0.0;
    while (t < L) {
      if (k >= n - 1) return L;
      const Wp& w = loc_[k];
      const double d = obstacle_dist(w.x - std::sin(w.psi) * e, w.y + std::cos(w.psi) * e) - r;
      if (d <= 0.0) return t;
      double adv = std::max(d, 0.5 * grid_res_);
      while (adv > 0.0 && k < n - 1) {
        const double seg = std::hypot(loc_[k + 1].x - loc_[k].x, loc_[k + 1].y - loc_[k].y);
        adv -= seg;
        t += seg;
        ++k;
      }
    }
    return L;
  }

  double ray_free(double x, double y, double th, double L, double r) const {
    const double c = std::cos(th), sn = std::sin(th);
    double t = 0.0;
    while (t < L) {
      const double d = obstacle_dist(x + t * c, y + t * sn) - r;
      if (d <= 0.0) return t;
      t += std::max(d, 0.5 * grid_res_);
    }
    return L;
  }

  void gap_action(const State& s, const Prior& p, int hint, double* u) const {
    const int i0 = nearest_loc(s.x, s.y, hint), n = static_cast<int>(loc_.size());
    const double Lr = std::clamp(gap_rmin_ + gap_rtime_ * s.v, gap_rmin_, gap_rmax_);
    int i = i0;  // raceline point at the range: reference direction
    while (i + 1 < n && std::hypot(loc_[i].x - s.x, loc_[i].y - s.y) < Lr) ++i;
    const double a_ref = wrap(std::atan2(loc_[i].y - s.y, loc_[i].x - s.x) - s.yaw);
    double best = -1e9, a_best = 0.0, f_best = 0.0;
    const double r = body_radius_ + gap_margin_;
    for (int k = 0; k < gap_rays_; ++k) {
      const double a = -gap_fov_ + 2.0 * gap_fov_ * k / std::max(1, gap_rays_ - 1);
      const double f = ray_free(s.x, s.y, s.yaw + a, Lr, r);
      const double score = f / Lr - gap_align_ * std::abs(wrap(a - a_ref));
      if (score > best) best = score, a_best = a, f_best = f;
    }
    const double Ld = std::max(0.5, 0.7 * f_best);
    u[STEER] = std::clamp(std::atan(2.0 * wheelbase_ * std::sin(a_best) / Ld), -max_steer_, max_steer_);
    const double v_stop = std::sqrt(2.0 * gap_decel_ * std::max(0.0, f_best - 0.3));
    u[SPEED] = std::clamp(std::min(p.speed_scale * loc_[i0].v, v_stop), v_min_, v_max_);
  }

  // ancillary controller: pure pursuit on the (shifted) raceline, speed = scale * raceline speed
  void prior_action(const State& s, const Prior& p, int hint, double* u) const {
    if (p.gap) return gap_action(s, p, hint, u);
    const int n = static_cast<int>(loc_.size());
    int i = nearest_loc(s.x, s.y, hint);
    const double Ld = std::clamp(la_off_ + la_time_ * s.v, la_min_, la_max_);
    double tx = 0, ty = 0, dist = 0;
    for (; i < n; ++i) {
      tx = loc_[i].x - p.offset * std::sin(loc_[i].psi);
      ty = loc_[i].y + p.offset * std::cos(loc_[i].psi);
      dist = std::hypot(tx - s.x, ty - s.y);
      if (dist >= Ld) break;
    }
    const double cy = std::cos(s.yaw), sy = std::sin(s.yaw);
    const double lx = cy * (tx - s.x) + sy * (ty - s.y), ly = -sy * (tx - s.x) + cy * (ty - s.y);
    const double L2 = std::max(1e-3, lx * lx + ly * ly);
    u[STEER] = std::clamp(std::atan(2.0 * wheelbase_ * ly / L2), -max_steer_, max_steer_);
    u[SPEED] = std::clamp(p.speed_scale * loc_[nearest_loc(s.x, s.y, hint)].v, v_min_, v_max_);
  }

  // ==================================================================== Savitzky-Golay (window 9, order 2, mode interp): value at t = 0
  void init_savgol() {
    sg_w_.assign(9, 0.0);
    // least squares fit of p(t) = a0 + a1 t + a2 t^2 on t = 0..8, evaluated at t = 0  ->  row 0 of (A^T A)^-1 A^T
    double M[3][3] = {{0}}, Minv[3][3];
    for (int t = 0; t < 9; ++t)
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) M[r][c] += std::pow(t, r) * std::pow(t, c);
    const double det = M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) +
                       M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]);
    Minv[0][0] = (M[1][1] * M[2][2] - M[1][2] * M[2][1]) / det;
    Minv[0][1] = -(M[0][1] * M[2][2] - M[0][2] * M[2][1]) / det;
    Minv[0][2] = (M[0][1] * M[1][2] - M[0][2] * M[1][1]) / det;
    for (int t = 0; t < 9; ++t) sg_w_[t] = Minv[0][0] + Minv[0][1] * t + Minv[0][2] * t * t;
  }

  // ==================================================================== control loop
  void control_loop() {
    const auto t0 = std::chrono::steady_clock::now();
    sensor_msgs::msg::LaserScan::SharedPtr scan;
    double X, Y, yaw, v;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (!odom_ok_ || !wp_ok_ || !scan_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Not ready: odom=%d waypoints=%d scan=%d", odom_ok_, wp_ok_, scan_ != nullptr);
        return;
      }
      scan = scan_;
      X = pose_x_, Y = pose_y_, yaw = pose_yaw_, v = pose_v_;
      if (latency_comp_) {  // predict the pose to now (PF latency)
        const double tau = std::clamp(pose_lat_ + (steady_sec() - pose_recv_), 0.0, latency_max_);
        const double ym = yaw + 0.5 * pose_wz_ * tau;
        X += v * std::cos(ym) * tau;
        Y += v * std::sin(ym) * tau;
        yaw = wrap(yaw + pose_wz_ * tau);
      }
      build_local_raceline(X, Y, yaw);
    }
    const auto t_a = std::chrono::steady_clock::now();
    build_obstacle_field(*scan);
    const auto t_b = std::chrono::steady_clock::now();

    // steering state: the simulator moves the wheels toward the last command at max_steer_vel
    steer_est_ += std::clamp(last_u_[STEER] - steer_est_, -max_steer_vel_ * dt_ctrl_, max_steer_vel_ * dt_ctrl_);
    const State x0{0.0, 0.0, 0.0, v, steer_est_};
    // [12/11 B36] extra progress weight while the car is (almost) stopped
    const double w_prog_eff = w_prog_ + (std::abs(v) < prog_slow_v_ ? w_prog_slow_ : 0.0);
    // [12/11 B45] stall escape: after stall_after s below 0.3 m/s, samples that end < 0.5 m ahead pay stall_weight per extra s
    {
      const double tnow = now().seconds();
      if (std::abs(v) > 0.3 || stall_since_ <= 0.0) stall_since_ = tnow;
    }
    const double stall_t = now().seconds() - stall_since_;
    const double stall_pen = (stall_w_ > 0.0 && stall_t > stall_after_) ? stall_w_ * (stall_t - stall_after_) : 0.0;
    // [12/11 B38] clearance weight while the car is (almost) stopped (< 0 = same as cost.clearance)
    w_clear_eff_ = (clear_slow_ >= 0.0 && std::abs(v) < clear_slow_v_) ? clear_slow_ : w_clear_;

    // --- shift U (warm start) ---
    if (horizon_dist_ > 0.0) {
      dt_ = std::clamp(horizon_dist_ / (T_ * std::max(0.5, v)), dt_min_, dt_max_);
      // U_old was planned on the grid t * dt_prev_; the new grid starts dt_ctrl_ later with step dt_
      std::vector<double> Uo = U_;
      for (int t = 0; t < T_; ++t) {
        const double q = std::min((dt_ctrl_ + t * dt_) / dt_prev_, static_cast<double>(T_ - 1));
        const int i0 = static_cast<int>(std::floor(q)), i1 = std::min(i0 + 1, T_ - 1);
        const double a = q - i0;
        for (int j = 0; j < NU; ++j) U_[t * NU + j] = (1 - a) * Uo[i0 * NU + j] + a * Uo[i1 * NU + j];
      }
      dt_prev_ = dt_;
    } else {
      for (int t = 0; t + 1 < T_; ++t)
        for (int j = 0; j < NU; ++j) U_[t * NU + j] = U_[(t + 1) * NU + j];
    }
    if (first_) {  // first cycle: straight at the current speed
      for (int t = 0; t < T_; ++t) U_[t * NU + STEER] = 0.0, U_[t * NU + SPEED] = v;
      first_ = false;
    }

    const int stall_check_n = stall_check_time_ > 0.0 ? std::max(1, static_cast<int>(std::ceil(stall_check_time_ / dt_))) : 0;
    // --- sample: U + noise, bounded ---
    const int K = K_, T = T_;
    const int n_pri = sample_priors_ ? static_cast<int>(priors_.size()) : 0;
    const double umin[NU] = {-max_steer_, v_min_}, umax[NU] = {max_steer_, v_max_};
#pragma omp parallel num_threads(threads_)
    {
      auto& rng = rngs_[omp_get_thread_num() % rngs_.size()];
      std::normal_distribution<double> nd(0.0, 1.0);
#pragma omp for schedule(static)
      for (int k = 0; k < K; ++k) {
        const bool plain = (sample_prev_ && k == K - 1) || (sample_null_ && k == K - 2);
        for (int t = 0; t < T; ++t)
          for (int j = 0; j < NU; ++j) {
            double u = U_[t * NU + j] + (plain ? 0.0 : noise_std_[j] * nd(rng));
            if (sample_null_ && k == K - 2) u = 0.0;  // null action = [0 steer, 0 speed]: brake straight
            pert_[(static_cast<size_t>(k) * T + t) * NU + j] = std::clamp(u, umin[j], umax[j]);
          }
      }
      // --- rollouts (priors overwrite their samples closed loop) ---
#pragma omp for schedule(dynamic, 16)
      for (int k = 0; k < K; ++k) {
        double disp_early = 1e9;  // [12/11 B48] displacement after stall_check_time
        State s = x0;
        int hint = loc_start_;
        bool hit = false;
        double c = 0.0;
        double u_prev[NU] = {last_u_[0], last_u_[1]};
        double ref_dist = 0.0;
        for (int t = 0; t < T; ++t) {
          double* u = &pert_[(static_cast<size_t>(k) * T + t) * NU];
          if (k < n_pri) {
            const Prior& pr = priors_[k];
            if (pr.rev_time > 0.0 && t * dt_ < pr.rev_time) {
              u[STEER] = pr.rev_dir * max_steer_;
              u[SPEED] = std::max(rev_speed_, v_min_);
            } else {
              prior_action(s, pr, hint, u);
            }
          }
          if (speed_cap_ > 0.0) u[SPEED] = std::min(u[SPEED], speed_cap_ * loc_[nearest_loc(s.x, s.y, hint)].v + speed_cap_add_);
          if (brake_decel_ > 0.0 && u[SPEED] > 0.0) {  // [12/10 B17] can stop within the free length along the steered arc
            const double L = u[SPEED] * u[SPEED] / (2.0 * brake_decel_) + brake_margin_;
            double karc = std::tan(u[STEER]) / wheelbase_;
            if (brake_arc_lat_ && max_lat_accel_ > 0.0) {  // [12/11 B41] the arc the model can actually drive at this speed
              const double kmax = max_lat_accel_ / std::max(1e-3, u[SPEED] * u[SPEED]);
              karc = std::clamp(karc, -kmax, kmax);
            }
            double f = arc_free(s.x, s.y, s.yaw, karc, L, body_radius_);
            if (brake_lane_ && f < L) f = std::max(f, lane_free(s.x, s.y, hint, L, body_radius_));
            if (f < L) u[SPEED] = std::min(u[SPEED], std::max(brake_vmin_, std::sqrt(2.0 * brake_decel_ * std::max(0.0, f - brake_margin_))));
          }
          if (!(coll_freeze_ && hit)) step(s, u);
          if (t + 1 == stall_check_n) disp_early = std::hypot(s.x, s.y);  // [12/11 B48]
          if (coll_latch_ && hit) {
            c += w_coll_ + w_pen_ * penetration(s);
          } else {
            c += step_cost(s, u, u_prev, hint, hit);
          }
          u_prev[0] = u[0], u_prev[1] = u[1];
          ref_dist += loc_[hint].v * dt_;
        }
        // [12/10 B16] progress deficit: distance the reference speed would cover minus the progress along the raceline (no
        // reward beyond the reference: a plain progress reward drove the car to 9 m/s into the first corner)
        if (w_prog_eff > 0.0) c += w_prog_eff * std::max(0.0, ref_dist - (hint - loc_start_) * wp_spacing_);
        if (stall_pen > 0.0 && (stall_any_dir_ ? (disp_early < 0.25 || std::hypot(s.x, s.y) < 0.5) : (hint - loc_start_) * wp_spacing_ < 0.5)) c += stall_pen;
        cost_[k] = c;
        coll_[k] = hit;
      }
    }

    const auto t_c = std::chrono::steady_clock::now();
    // --- weights and update (mppi_torch simple mode) ---
    const double cmin = *std::min_element(cost_.begin(), cost_.end());
    std::vector<double> w(K);
    double eta = 0.0;
    for (int k = 0; k < K; ++k) eta += (w[k] = std::exp(-(cost_[k] - cmin) / lambda_));
    int best = 0;
    double prior_w = 0.0;
    for (int k = 0; k < K; ++k) {
      w[k] /= eta;
      if (w[k] > w[best]) best = k;
      if (k < n_pri) prior_w += w[k];
    }
    std::vector<double> dU(static_cast<size_t>(T) * NU, 0.0);
    for (int k = 0; k < K; ++k) {
      if (w[k] < 1e-12) continue;
      const double* pk = &pert_[static_cast<size_t>(k) * T * NU];
      for (int i = 0; i < T * NU; ++i) dU[i] += w[k] * (pk[i] - U_[i]);
    }
    for (int t = 0; t < T; ++t)
      for (int j = 0; j < NU; ++j) U_[t * NU + j] = std::clamp(U_[t * NU + j] + dU[t * NU + j], umin[j], umax[j]);
    // [12/11 B43] the weighted average of two ways around an obstacle can go through it: if the averaged sequence collides
    // and the best sample does not, use the best sample
    n_avg_swap_ = 0;
    if (avg_check_ && !coll_[best]) {
      bool avg_hit = false;
      for (const State& p : rollout(x0, U_.data()))
        if (penetration(p) > 0.0) { avg_hit = true; break; }
      if (avg_hit) {
        std::copy(&pert_[static_cast<size_t>(best) * T * NU], &pert_[static_cast<size_t>(best + 1) * T * NU], U_.begin());
        n_avg_swap_ = 1, ++n_avg_total_;
      }
    }
    if (update_lambda_) {
      if (eta > eta_u_) lambda_ *= 0.9;
      else if (eta < eta_l_) lambda_ *= 1.2;
      lambda_ = std::clamp(lambda_, lambda_min_, lambda_max_);
    }
    double u_out[NU] = {U_[STEER], U_[SPEED]};
    if (filter_u_ && T >= 9) {
      for (int j = 0; j < NU; ++j) {
        double a = 0.0;
        for (int t = 0; t < 9; ++t) a += sg_w_[t] * U_[t * NU + j];
        u_out[j] = std::clamp(a, umin[j], umax[j]);
      }
    }
    if (vis_decel_ > 0.0) {  // [12/11 B54] be able to slow to vis_speed before the end of the visible raceline
      const double vcap = std::sqrt(vis_speed_ * vis_speed_ + 2.0 * vis_decel_ * std::max(0.0, vis_dist_ - vis_margin_));
      if (u_out[SPEED] > vcap) u_out[SPEED] = std::max(vcap, 0.0), ++n_vis_cap_;
    }
    if (cmd_accel_ > 0.0 && u_out[SPEED] > v) u_out[SPEED] = std::min(u_out[SPEED], v + cmd_accel_ / speed_gain_);  // [12/11 B52]
    last_u_[0] = u_out[0], last_u_[1] = u_out[1];

    ackermann_msgs::msg::AckermannDriveStamped cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = robot_frame_;
    cmd.drive.steering_angle = u_out[STEER];
    cmd.drive.speed = u_out[SPEED];
    if (drive_enabled_) pub_drive_->publish(cmd);
    const double calc_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

    int n_coll = 0;
    for (int k = 0; k < K; ++k) n_coll += coll_[k];
    publish_f32(pub_calc_, calc_ms);
    publish_f32(pub_coll_, static_cast<double>(n_coll) / K);
    publish_f32(pub_cost_, cost_[best]);
    publish_f32(pub_speed_, u_out[SPEED]);
    publish_f32(pub_prior_w_, prior_w);
    publish_f32(pub_lambda_, lambda_);
    publish_rollout(pub_best_, x0, &pert_[static_cast<size_t>(best) * T * NU], X, Y, yaw);
    if (viz_priors_) publish_priors(x0, n_pri, X, Y, yaw);
    if (costmap_every_ > 0 && ++cycle_ % costmap_every_ == 0) publish_costmap(X, Y, yaw);
    if (dump_) {
      double rmin = 1e30;
      int rcoll = 0, nr = 0;
      for (int k = n_pri; k < K; ++k) rmin = std::min(rmin, cost_[k]), rcoll += coll_[k], ++nr;
      std::fprintf(dump_, "%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.1f,%.4g,%.1f", now().seconds(), X, Y, yaw, v, best, cost_[best], lambda_, eta);
      for (int k = 0; k < n_pri; ++k) std::fprintf(dump_, ",%.1f,%d", cost_[k], static_cast<int>(coll_[k]));
      std::fprintf(dump_, ",%.1f,%.3f,%.3f,%.3f,%.3f,%.3f\n", rmin, nr ? static_cast<double>(rcoll) / nr : 0.0, u_out[0], u_out[1], U_[(T - 1) * NU], prior_w);
    }
    if (calc_ms > dt_ctrl_ * 1e3)  // [12/10] where the time went (a 2.4 s stall was seen once)
      RCLCPP_WARN(get_logger(), "cycle %.1f ms > %.0f ms: pose+raceline %.1f, field %.1f, rollouts %.1f, rest %.1f (dt %.3f, v %.2f)", calc_ms,
                  dt_ctrl_ * 1e3, std::chrono::duration<double, std::milli>(t_a - t0).count(), std::chrono::duration<double, std::milli>(t_b - t_a).count(), std::chrono::duration<double, std::milli>(t_c - t_b).count(),
                  std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_c).count(), dt_, v);
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000, "calc %.1f ms, dt %.3f, lambda %.3g, eta %.1f, prior weight %.2f, collide %.0f%%, v_cmd %.2f, avg swaps %ld, vis %.1f m caps %ld",
                         calc_ms, dt_, lambda_, eta, prior_w, 100.0 * n_coll / K, u_out[SPEED], n_avg_total_, vis_dist_, n_vis_cap_);
  }

  // ==================================================================== visualization
  void publish_f32(const rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr& p, double v) {
    std_msgs::msg::Float32 m;
    m.data = static_cast<float>(v);
    p->publish(m);
  }

  std::vector<State> rollout(const State& x0, const double* useq) const {
    std::vector<State> out;
    State s = x0;
    for (int t = 0; t < T_; ++t) step(s, &useq[t * NU]), out.push_back(s);
    return out;
  }

  void publish_rollout(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr& pub, const State& x0, const double* useq, double X, double Y,
                       double yaw) {
    nav_msgs::msg::Path path;
    path.header.stamp = now();
    path.header.frame_id = map_frame_.empty() ? "map" : map_frame_;
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (const auto& st : rollout(x0, useq)) {
      geometry_msgs::msg::PoseStamped p;
      p.header = path.header;
      p.pose.position.x = X + c * st.x - s * st.y;
      p.pose.position.y = Y + s * st.x + c * st.y;
      p.pose.orientation.z = std::sin(0.5 * (st.yaw + yaw));
      p.pose.orientation.w = std::cos(0.5 * (st.yaw + yaw));
      path.poses.push_back(p);
    }
    pub->publish(path);
  }

  void publish_priors(const State& x0, int n_pri, double X, double Y, double yaw) {
    visualization_msgs::msg::MarkerArray arr;
    const double c = std::cos(yaw), s = std::sin(yaw);
    for (int k = 0; k < n_pri; ++k) {
      visualization_msgs::msg::Marker m;
      m.header.stamp = now();
      m.header.frame_id = map_frame_.empty() ? "map" : map_frame_;
      m.ns = "priors";
      m.id = k;
      m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      m.scale.x = 0.03;
      m.color.a = 0.8;
      m.color.g = coll_[k] ? 0.2 : 1.0;
      m.color.r = coll_[k] ? 1.0 : 0.2;
      m.pose.orientation.w = 1.0;
      for (const auto& st : rollout(x0, &pert_[static_cast<size_t>(k) * T_ * NU])) {
        geometry_msgs::msg::Point p;
        p.x = X + c * st.x - s * st.y;
        p.y = Y + s * st.x + c * st.y;
        m.points.push_back(p);
      }
      arr.markers.push_back(m);
    }
    pub_priors_->publish(arr);
  }

  void publish_costmap(double X, double Y, double yaw) {
    nav_msgs::msg::OccupancyGrid g;
    g.header.stamp = now();
    g.header.frame_id = robot_frame_.empty() ? "base_link" : robot_frame_;
    g.info.resolution = static_cast<float>(grid_res_);
    g.info.width = grid_nx_;
    g.info.height = grid_ny_;
    g.info.origin.position.x = grid_x0_;
    g.info.origin.position.y = grid_y0_;
    g.info.origin.orientation.w = 1.0;
    g.data.resize(static_cast<size_t>(grid_nx_) * grid_ny_);
    for (int iy = 0; iy < grid_ny_; ++iy)
      for (int ix = 0; ix < grid_nx_; ++ix) {
        const double d = dist_[static_cast<size_t>(ix) * grid_ny_ + iy] - body_radius_;
        g.data[static_cast<size_t>(iy) * grid_nx_ + ix] = d < 0 ? 100 : (d < clear_margin_ ? static_cast<int8_t>(50 * (1 - d / clear_margin_)) : 0);
      }
    (void)X, (void)Y, (void)yaw;
    pub_costmap_->publish(g);
  }

  // ==================================================================== members
  std::string scan_topic_, odom_topic_, wpnts_topic_, drive_topic_, robot_frame_param_, robot_frame_, map_frame_;
  bool drive_enabled_, latency_comp_, viz_priors_;
  double dt_ctrl_, latency_max_, laser_offset_x_, shadow_depth_;
  int threads_, costmap_every_, cycle_ = 0;
  std::FILE* dump_ = nullptr;

  int K_, T_, seed_;
  double dt_, lambda_, eta_u_, eta_l_, lambda_min_, lambda_max_;
  bool update_lambda_, sample_null_, sample_prev_, sample_priors_, filter_u_;
  double noise_std_[NU];
  bool brake_arc_lat_ = false, avg_check_ = false, stall_any_dir_ = false;
  double cmd_accel_ = 0.0, clear_w_v_ = 0.0, vis_decel_ = 0.0, vis_speed_ = 3.5, vis_margin_ = 0.5, vis_tol_ = 0.3, vis_dist_ = 1e9;
  long n_vis_cap_ = 0;
  double stall_check_time_ = 0.0, obs_speed_ = 0.0, obs_decel_ = 5.0, obs_bound_margin_ = 0.25;
  std::vector<char> obs_idx_;
  int n_obs_pts_ = 0;
  double clear_margin_v_ = 0.0, clear_margin_v0_ = 4.0, stall_w_ = 0.0, stall_after_ = 1.5, stall_since_ = -1.0;
  int n_avg_swap_ = 0;
  long n_avg_total_ = 0;
  double rev_speed_, speed_cap_, speed_cap_add_, w_prog_, brake_decel_, brake_margin_, brake_vmin_, ref_lat_accel_, ref_decel_, w_prog_slow_, prog_slow_v_, clear_slow_, clear_slow_v_, w_clear_eff_ = 0.0;
  double wheelbase_, max_steer_, max_steer_vel_, speed_gain_, max_accel_, max_decel_, v_max_, v_min_, body_radius_;
  std::vector<double> body_offsets_;
  bool coll_latch_;
  bool coll_freeze_;
  bool speed_along_, brake_lane_;
  double max_lat_accel_;
  int gap_rays_;
  double gap_fov_, gap_margin_, gap_align_, gap_rmin_, gap_rtime_, gap_rmax_, gap_decel_;
  double horizon_dist_, dt_min_, dt_max_, dt_prev_;
  double w_pen_;
  double w_coll_, clear_margin_, w_clear_, w_lat_, w_speed_, w_head_, w_steer_rate_, w_bound_, speed_scale_;
  std::vector<Prior> priors_;
  double la_off_, la_time_, la_min_, la_max_;

  double grid_res_, grid_x0_, grid_y0_;
  int grid_nx_, grid_ny_;
  std::vector<float> dist_;

  std::vector<double> U_, pert_, cost_, sg_w_;
  std::vector<char> coll_;
  std::vector<std::mt19937> rngs_;
  double last_u_[NU] = {0.0, 0.0};
  double steer_est_ = 0.0;
  bool first_ = true;

  std::mutex mtx_;
  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  PoseStampClock pose_clock_;
  double pose_x_ = 0, pose_y_ = 0, pose_yaw_ = 0, pose_v_ = 0, pose_wz_ = 0, pose_lat_ = 0, pose_recv_ = 0;
  bool odom_ok_ = false, wp_ok_ = false;
  std::vector<Wp> raceline_, loc_;
  double wp_spacing_ = 0.1;
  int wp_idx_ = -1, loc_start_ = 0;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<f110_msgs::msg::WpntArray>::SharedPtr sub_wpnts_;
  rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr pub_drive_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_best_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_priors_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_costmap_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_calc_, pub_coll_, pub_cost_, pub_speed_, pub_prior_w_, pub_lambda_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BiasedMPPINode>());
  rclcpp::shutdown();
  return 0;
}
