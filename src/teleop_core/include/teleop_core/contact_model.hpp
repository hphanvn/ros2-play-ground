#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace teleop_core
{

struct ContactResult
{
  bool in_contact{false};
  std::string object_name{"FREE"};
  Eigen::Vector3d contact_point_world{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal_world{Eigen::Vector3d::UnitZ()};
  double penetration_m{0.0};
  Eigen::Vector3d force_world{Eigen::Vector3d::Zero()};
  Eigen::Vector3d force_ee{Eigen::Vector3d::Zero()};
  double force_norm{0.0};
};

/// Lightweight analytical contact & compliant-stop model matching the studio workcell
/// (`tools/generate_visual_assets.py` / `teleop_arena.sdf`) in `base_link` coordinates.
class WorkcellContactModel
{
public:
  static constexpr double kProbeOffsetX = 0.045;
  static constexpr double kProbeRadius = 0.026;
  static constexpr double kDefaultKp = 650.0;      // N/m
  static constexpr double kDefaultKd = 18.0;       // N*s/m
  static constexpr double kDefaultMaxForce = 45.0; // N

  WorkcellContactModel()
  {
    // Tabletop props + workbench + pedestal in base_link frame (top of workbench at z = 0)
    primitives_ = {
      Primitive::make_box("RED CUBE", {0.52, 0.16, 0.035}, {0.035, 0.035, 0.035}, 0.25),
      Primitive::make_cylinder("GREEN CANISTER", {0.58, -0.15, 0.045}, 0.035, 0.045),
      Primitive::make_box("BLUE CUBE", {0.70, 0.02, 0.0325}, {0.0325, 0.0325, 0.0325}, -0.40),
      Primitive::make_cylinder("TARGET PAD", {0.46, -0.02, 0.005}, 0.085, 0.005),
      Primitive::make_box("PARTS TRAY", {0.83, -0.33, 0.012}, {0.07, 0.10, 0.012}, 0.0),
      Primitive::make_box("WORKBENCH", {0.62, 0.0, -0.0225}, {0.325, 0.45, 0.0225}, 0.0),
      Primitive::make_cylinder("PEDESTAL", {0.0, 0.0, -0.39}, 0.11, 0.39),
    };
  }

  /// Evaluate contact between the gripper tip probe and workcell primitives.
  [[nodiscard]] ContactResult evaluate(
    const Eigen::Isometry3d & t_ee,
    const Eigen::Vector3d & v_tip_world = Eigen::Vector3d::Zero(),
    double kp = kDefaultKp,
    double kd = kDefaultKd,
    double max_force = kDefaultMaxForce) const
  {
    const Eigen::Vector3d p_tip = t_ee * Eigen::Vector3d(kProbeOffsetX, 0.0, 0.0);
    const Hit best = deepest_hit(p_tip);

    ContactResult res;
    if (!best.hit || best.penetration <= 0.0) {
      return res;
    }

    const double v_n = v_tip_world.dot(best.normal);
    const double f_mag = std::clamp(kp * best.penetration - kd * v_n, 0.0, max_force);

    res.in_contact = true;
    res.object_name = best.name;
    res.contact_point_world = best.surface_point;
    res.normal_world = best.normal;
    res.penetration_m = best.penetration;
    res.force_world = best.normal * f_mag;
    res.force_ee = t_ee.linear().transpose() * res.force_world;
    res.force_norm = f_mag;
    return res;
  }

  /// Push `t_ee_target` translation back along the deepest contact normal so the gripper
  /// feels compliant surface resistance instead of clipping through objects/table.
  [[nodiscard]] Eigen::Vector3d apply_compliant_stop(
    const Eigen::Isometry3d & t_ee_target,
    double max_penetration = 0.022) const
  {
    Eigen::Isometry3d tf = t_ee_target;
    for (int iter = 0; iter < 3; ++iter) {
      const Eigen::Vector3d p_tip = tf * Eigen::Vector3d(kProbeOffsetX, 0.0, 0.0);
      const Hit best = deepest_hit(p_tip);
      if (!best.hit || best.penetration <= max_penetration) {
        break;
      }
      tf.translation() += best.normal * (best.penetration - max_penetration);
    }
    return tf.translation();
  }

private:
  struct Primitive
  {
    enum class Kind { BOX, CYLINDER };

    Kind kind{Kind::BOX};
    std::string name;
    Eigen::Vector3d center{Eigen::Vector3d::Zero()};
    Eigen::Vector3d half_extents{Eigen::Vector3d::Zero()};
    double yaw{0.0};
    double cos_yaw{1.0};
    double sin_yaw{0.0};
    double radius{0.0};
    double half_height{0.0};

    static Primitive make_box(
      const std::string & n,
      const Eigen::Vector3d & c,
      const Eigen::Vector3d & he,
      double y)
    {
      Primitive p;
      p.kind = Kind::BOX;
      p.name = n;
      p.center = c;
      p.half_extents = he;
      p.yaw = y;
      p.cos_yaw = std::cos(y);
      p.sin_yaw = std::sin(y);
      return p;
    }

    static Primitive make_cylinder(
      const std::string & n,
      const Eigen::Vector3d & c,
      double r,
      double hh)
    {
      Primitive p;
      p.kind = Kind::CYLINDER;
      p.name = n;
      p.center = c;
      p.radius = r;
      p.half_height = hh;
      return p;
    }
  };

  struct Hit
  {
    bool hit{false};
    std::string name;
    double penetration{0.0};
    Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
    Eigen::Vector3d surface_point{Eigen::Vector3d::Zero()};
  };

  static Hit eval_box(const Primitive & box, const Eigen::Vector3d & p_world)
  {
    const Eigen::Vector3d d = p_world - box.center;
    // Rotate into box local frame (R_z(-yaw) * d)
    const Eigen::Vector3d p_loc(
      box.cos_yaw * d.x() + box.sin_yaw * d.y(),
      -box.sin_yaw * d.x() + box.cos_yaw * d.y(),
      d.z());

    const Eigen::Vector3d q(
      std::clamp(p_loc.x(), -box.half_extents.x(), box.half_extents.x()),
      std::clamp(p_loc.y(), -box.half_extents.y(), box.half_extents.y()),
      std::clamp(p_loc.z(), -box.half_extents.z(), box.half_extents.z()));

    const Eigen::Vector3d diff = p_loc - q;
    const double ext_dist = diff.norm();

    Eigen::Vector3d n_loc;
    Eigen::Vector3d surf_loc = q;
    double signed_dist;

    if (ext_dist > 1e-9) {
      signed_dist = ext_dist;
      n_loc = diff / ext_dist;
    } else {
      // Probe center is inside box: push out through the closest face
      const double dx = box.half_extents.x() - std::abs(p_loc.x());
      const double dy = box.half_extents.y() - std::abs(p_loc.y());
      const double dz = box.half_extents.z() - std::abs(p_loc.z());
      if (dz <= dx && dz <= dy) {
        const double s = (p_loc.z() >= 0.0) ? 1.0 : -1.0;
        n_loc = Eigen::Vector3d(0.0, 0.0, s);
        surf_loc.z() = s * box.half_extents.z();
        signed_dist = -dz;
      } else if (dx <= dy) {
        const double s = (p_loc.x() >= 0.0) ? 1.0 : -1.0;
        n_loc = Eigen::Vector3d(s, 0.0, 0.0);
        surf_loc.x() = s * box.half_extents.x();
        signed_dist = -dx;
      } else {
        const double s = (p_loc.y() >= 0.0) ? 1.0 : -1.0;
        n_loc = Eigen::Vector3d(0.0, s, 0.0);
        surf_loc.y() = s * box.half_extents.y();
        signed_dist = -dy;
      }
    }

    const double penetration = kProbeRadius - signed_dist;
    Hit h;
    if (penetration <= 0.0) {
      return h;
    }
    h.hit = true;
    h.name = box.name;
    h.penetration = penetration;
    h.normal = Eigen::Vector3d(
      box.cos_yaw * n_loc.x() - box.sin_yaw * n_loc.y(),
      box.sin_yaw * n_loc.x() + box.cos_yaw * n_loc.y(),
      n_loc.z()).normalized();
    h.surface_point = box.center + Eigen::Vector3d(
      box.cos_yaw * surf_loc.x() - box.sin_yaw * surf_loc.y(),
      box.sin_yaw * surf_loc.x() + box.cos_yaw * surf_loc.y(),
      surf_loc.z());
    return h;
  }

  static Hit eval_cylinder(const Primitive & cyl, const Eigen::Vector3d & p_world)
  {
    const Eigen::Vector3d d = p_world - cyl.center;
    const double r_xy = std::hypot(d.x(), d.y());
    const double clamped_z = std::clamp(d.z(), -cyl.half_height, cyl.half_height);

    double radial_clamped_x = d.x();
    double radial_clamped_y = d.y();
    if (r_xy > cyl.radius && r_xy > 1e-12) {
      const double scale = cyl.radius / r_xy;
      radial_clamped_x *= scale;
      radial_clamped_y *= scale;
    }
    const Eigen::Vector3d q(radial_clamped_x, radial_clamped_y, clamped_z);
    const Eigen::Vector3d diff = d - q;
    const double ext_dist = diff.norm();

    Eigen::Vector3d n_world;
    Eigen::Vector3d surf_rel = q;
    double signed_dist;

    if (ext_dist > 1e-9) {
      signed_dist = ext_dist;
      n_world = diff / ext_dist;
    } else {
      const double dr = cyl.radius - r_xy;
      const double dz = cyl.half_height - std::abs(d.z());
      if (dz <= dr) {
        const double s = (d.z() >= 0.0) ? 1.0 : -1.0;
        n_world = Eigen::Vector3d(0.0, 0.0, s);
        surf_rel.z() = s * cyl.half_height;
        signed_dist = -dz;
      } else {
        if (r_xy > 1e-9) {
          n_world = Eigen::Vector3d(d.x() / r_xy, d.y() / r_xy, 0.0);
        } else {
          n_world = Eigen::Vector3d::UnitX();
        }
        surf_rel.x() = n_world.x() * cyl.radius;
        surf_rel.y() = n_world.y() * cyl.radius;
        signed_dist = -dr;
      }
    }

    const double penetration = kProbeRadius - signed_dist;
    Hit h;
    if (penetration <= 0.0) {
      return h;
    }
    h.hit = true;
    h.name = cyl.name;
    h.penetration = penetration;
    h.normal = n_world;
    h.surface_point = cyl.center + surf_rel;
    return h;
  }

  Hit deepest_hit(const Eigen::Vector3d & p_tip) const
  {
    Hit best;
    for (const auto & prim : primitives_) {
      const Hit h = (prim.kind == Primitive::Kind::BOX) ?
        eval_box(prim, p_tip) : eval_cylinder(prim, p_tip);
      if (h.hit && (!best.hit || h.penetration > best.penetration)) {
        best = h;
      }
    }
    return best;
  }

  std::vector<Primitive> primitives_;
};

}  // namespace teleop_core
