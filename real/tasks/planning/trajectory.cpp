// 保留原有 Minimum Snap 数学求解，不依赖地图或飞控。
#include "tasks/planning/trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace rm_drone
{

// ------------------------------------------------------------ minimum snap
namespace
{
double fact(int n, int k)  // n!/(n-k)!
{
  double r = 1.0;
  for (int i = 0; i < k; ++i) {r *= (n - i);}
  return r;
}

Eigen::Matrix<double, 1, 8> basis(double t, int d)
{
  Eigen::Matrix<double, 1, 8> b = Eigen::Matrix<double, 1, 8>::Zero();
  for (int i = d; i < 8; ++i) {b(i) = fact(i, d) * std::pow(t, i - d);}
  return b;
}

double allocTime(double L, double v, double a)
{
  if (L < v * v / a) {return 2.0 * std::sqrt(L / a);}
  return L / v + v / a;
}
}  // namespace

bool MinSnapTrajectory::solve(const std::vector<Eigen::Vector3d> & wps, const Eigen::Vector3d & v0,
  const Eigen::Vector3d & a0, const Eigen::Vector3d & vf, const std::vector<double> & T, Solved & out)
{
  const int N = static_cast<int>(wps.size()) - 1;
  if (N < 1 || static_cast<int>(T.size()) != N) {return false;}
  const int nv = 8 * N;
  const int nc = 8 + (N - 1) * 6;
  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(nv, nv);
  for (int s = 0; s < N; ++s) {
    for (int i = 4; i < 8; ++i) {
      for (int j = 4; j < 8; ++j) {
        const int pw = i + j - 7;
        Q(8 * s + i, 8 * s + j) = fact(i, 4) * fact(j, 4) * std::pow(T[s], pw) / pw;
      }
    }
  }
  Eigen::MatrixXd A = Eigen::MatrixXd::Zero(nc, nv);
  Eigen::MatrixXd b = Eigen::MatrixXd::Zero(nc, 3);
  int r = 0;
  for (int d = 0; d < 4; ++d) {
    A.block(r, 0, 1, 8) = basis(0.0, d);
    if (d == 0) {b.row(r) = wps.front().transpose();}
    if (d == 1) {b.row(r) = v0.transpose();}
    if (d == 2) {b.row(r) = a0.transpose();}
    ++r;
  }
  for (int d = 0; d < 4; ++d) {
    A.block(r, 8 * (N - 1), 1, 8) = basis(T[N - 1], d);
    if (d == 0) {b.row(r) = wps.back().transpose();}
    if (d == 1) {b.row(r) = vf.transpose();}
    ++r;
  }
  for (int s = 0; s < N - 1; ++s) {
    A.block(r, 8 * s, 1, 8) = basis(T[s], 0);
    b.row(r) = wps[s + 1].transpose();
    ++r;
    for (int d = 0; d < 5; ++d) {
      A.block(r, 8 * s, 1, 8) = basis(T[s], d);
      A.block(r, 8 * (s + 1), 1, 8) = -basis(0.0, d);
      ++r;
    }
  }
  Eigen::MatrixXd KKT = Eigen::MatrixXd::Zero(nv + nc, nv + nc);
  KKT.topLeftCorner(nv, nv) = 2.0 * Q;
  KKT.topRightCorner(nv, nc) = A.transpose();
  KKT.bottomLeftCorner(nc, nv) = A;
  Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(nv + nc, 3);
  rhs.bottomRows(nc) = b;
  const Eigen::MatrixXd sol = KKT.fullPivLu().solve(rhs);
  if (!sol.allFinite() || r != nc) {return false;}
  out.T = T;
  out.coef.resize(N);
  out.total = 0.0;
  for (int s = 0; s < N; ++s) {
    out.coef[s] = sol.block(8 * s, 0, 8, 3);
    out.total += T[s];
    if (!out.coef[s].allFinite()) {return false;}
  }
  const Eigen::MatrixXd coefs = sol.topRows(nv);
  const Eigen::MatrixXd residual = A * coefs - b;
  out.residual = residual.norm();
  const auto s0 = sampleSolved(out, 0.0);
  const auto s1 = sampleSolved(out, out.total);
  out.residual += (s0.p - wps.front()).norm() + (s0.v - v0).norm() + (s0.a - a0).norm();
  out.residual += (s1.p - wps.back()).norm() + (s1.v - vf).norm();
  double pv = 0.0, pa = 0.0;
  const double dt = std::min(0.01, std::max(1e-3, out.total / 400.0));
  for (double t = 0.0; t <= out.total; t += dt) {
    const auto st = sampleSolved(out, std::min(t, out.total));
    if (!st.p.allFinite() || !st.v.allFinite() || !st.a.allFinite()) {return false;}
    pv = std::max(pv, st.v.norm());
    pa = std::max(pa, st.a.norm());
  }
  out.peak_v = pv;
  out.peak_a = pa;
  return out.residual < 1e-2;
}

TrajState MinSnapTrajectory::sampleSolved(const Solved & sol, double t)
{
  TrajState st{Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
  if (sol.T.empty() || sol.coef.empty()) {return st;}
  t = std::clamp(t, 0.0, sol.total);
  size_t s = 0;
  while (s + 1 < sol.T.size() && t > sol.T[s]) {
    t -= sol.T[s];
    ++s;
  }
  t = std::min(t, sol.T[s]);
  st.p = (basis(t, 0) * sol.coef[s]).transpose();
  st.v = (basis(t, 1) * sol.coef[s]).transpose();
  st.a = (basis(t, 2) * sol.coef[s]).transpose();
  return st;
}

bool MinSnapTrajectory::withinLimits(const Solved & s, double v_max, double a_max)
{
  return s.peak_v <= v_max * 1.02 && s.peak_a <= a_max * 1.02;
}

bool MinSnapTrajectory::generate(const std::vector<Eigen::Vector3d> & wps, const Eigen::Vector3d & v0,
  const Eigen::Vector3d & a0, const Eigen::Vector3d & vf, double v_max, double a_max)
{
  if (wps.size() < 2 || !(v_max > 0.05) || !(a_max > 0.05)) {return false;}
  if (!v0.allFinite() || !a0.allFinite() || !vf.allFinite()) {return false;}
  for (const auto & p : wps) {
    if (!p.allFinite()) {return false;}
  }
  // 边界条件本身已经超限时，拉长时间也无法满足，不能把起点速度清成 0 再假装通过。
  if (v0.norm() > v_max * 1.02 || a0.norm() > a_max * 1.02 || vf.norm() > v_max * 1.02) {return false;}

  const int N = static_cast<int>(wps.size()) - 1;
  std::vector<double> T(N, 0.0);
  for (int i = 0; i < N; ++i) {
    T[i] = std::max(0.3, allocTime((wps[i + 1] - wps[i]).norm(), v_max, a_max));
  }
  Solved best;
  bool found = false;
  for (int iter = 0; iter < 8; ++iter) {
    Solved cand;
    if (!solve(wps, v0, a0, vf, T, cand)) {return false;}
    if (withinLimits(cand, v_max, a_max)) {
      best = std::move(cand);
      found = true;
      break;
    }
    const double sv = cand.peak_v > v_max ? cand.peak_v / v_max : 1.0;
    const double sa = cand.peak_a > a_max ? std::sqrt(cand.peak_a / a_max) : 1.0;
    const double scale = std::max(sv, sa) * 1.15;
    if (!(scale > 1.02) || !std::isfinite(scale)) {return false;}
    for (double & seg : T) {seg *= scale;}
  }
  if (!found) {return false;}
  T_ = best.T;
  coef_ = best.coef;
  wps_ = wps;
  total_ = best.total;
  peak_v_ = best.peak_v;
  peak_a_ = best.peak_a;
  approved_ = true;
  return true;
}

TrajState MinSnapTrajectory::sample(double t) const
{
  Solved sol;
  sol.T = T_;
  sol.coef = coef_;
  sol.total = total_;
  if (!approved_) {return {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};}
  return sampleSolved(sol, t);
}

}  // namespace rm_drone
