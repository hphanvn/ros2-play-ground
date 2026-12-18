#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace external_sdk_bridge
{

/// Lightweight, dependency-free 3D perspective wrist-camera software renderer.
/// Renders the low-poly studio workcell and gripper jaws from wrist_cam_link's exact URDF pose.
class SimCameraRenderer
{
public:
  struct Vec3
  {
    double x{0.0};
    double y{0.0};
    double z{0.0};

    Vec3 operator+(const Vec3 & o) const noexcept { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3 & o) const noexcept { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator*(double s) const noexcept { return {x * s, y * s, z * s}; }
  };

  struct Color
  {
    uint8_t r{0U};
    uint8_t g{0U};
    uint8_t b{0U};
  };

  struct Mat4
  {
    std::array<double, 16> m{
      1.0, 0.0, 0.0, 0.0,
      0.0, 1.0, 0.0, 0.0,
      0.0, 0.0, 1.0, 0.0,
      0.0, 0.0, 0.0, 1.0
    };

    static Mat4 identity() noexcept { return Mat4{}; }

    static Mat4 translate(double tx, double ty, double tz) noexcept
    {
      Mat4 out;
      out.m[3] = tx;
      out.m[7] = ty;
      out.m[11] = tz;
      return out;
    }

    static Mat4 rot_x(double a) noexcept
    {
      const double c = std::cos(a);
      const double s = std::sin(a);
      Mat4 out;
      out.m[5] = c;
      out.m[6] = -s;
      out.m[9] = s;
      out.m[10] = c;
      return out;
    }

    static Mat4 rot_y(double a) noexcept
    {
      const double c = std::cos(a);
      const double s = std::sin(a);
      Mat4 out;
      out.m[0] = c;
      out.m[2] = s;
      out.m[8] = -s;
      out.m[10] = c;
      return out;
    }

    static Mat4 rot_z(double a) noexcept
    {
      const double c = std::cos(a);
      const double s = std::sin(a);
      Mat4 out;
      out.m[0] = c;
      out.m[1] = -s;
      out.m[4] = s;
      out.m[5] = c;
      return out;
    }

    Mat4 operator*(const Mat4 & o) const noexcept
    {
      Mat4 out;
      for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
          double sum = 0.0;
          for (int k = 0; k < 4; ++k) {
            sum += m[r * 4 + k] * o.m[k * 4 + c];
          }
          out.m[r * 4 + c] = sum;
        }
      }
      return out;
    }

    Vec3 transform_point(const Vec3 & p) const noexcept
    {
      return {
        m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3],
        m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7],
        m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11]
      };
    }

    Vec3 translation() const noexcept { return {m[3], m[7], m[11]}; }
  };

  struct Triangle
  {
    Vec3 p0;
    Vec3 p1;
    Vec3 p2;
    Color base_color;
    bool unlit{false};
  };

  SimCameraRenderer(uint32_t width = 640U, uint32_t height = 480U)
  : width_(std::max<uint32_t>(16U, width)),
    height_(std::max<uint32_t>(16U, height)),
    rw_(std::max<uint32_t>(16U, width_ / 2U)),
    rh_(std::max<uint32_t>(16U, height_ / 2U))
  {
    half_rgb_.resize(static_cast<std::size_t>(rw_) * rh_ * 3U);
    zbuf_.resize(static_cast<std::size_t>(rw_) * rh_);
    build_static_scene();
  }

  uint32_t width() const noexcept { return width_; }
  uint32_t height() const noexcept { return height_; }

  /// Render an `rgb8` image (size `width * height * 3`) for the given joint angles `q`.
  void render(
    const std::array<double, 6> & q,
    uint32_t frame_seq,
    std::vector<uint8_t> & out_rgb,
    double force_n = 0.0)
  {
    const std::size_t expected = static_cast<std::size_t>(width_) * height_ * 3U;
    if (out_rgb.size() != expected) {
      out_rgb.resize(expected);
    }

    bool q_changed = !has_cached_q_;
    if (!q_changed) {
      for (std::size_t i = 0; i < 6; ++i) {
        if (!std::isfinite(q[i]) || std::abs(q[i] - last_q_[i]) > 1e-5) {
          q_changed = true;
          break;
        }
      }
    }

    if (q_changed) {
      render_half_scene(q);
      last_q_ = q;
      has_cached_q_ = true;
    }

    upscale_half_to_full(out_rgb);
    draw_hud_reticle(out_rgb, frame_seq, force_n);
  }

private:
  static double dot(const Vec3 & a, const Vec3 & b) noexcept
  {
    return a.x * b.x + a.y * b.y + a.z * b.z;
  }

  static Vec3 cross(const Vec3 & a, const Vec3 & b) noexcept
  {
    return {
      a.y * b.z - a.z * b.y,
      a.z * b.x - a.x * b.z,
      a.x * b.y - a.y * b.x
    };
  }

  static Vec3 normalize(const Vec3 & v) noexcept
  {
    const double len = std::sqrt(dot(v, v));
    if (len < 1e-12) {
      return {0.0, 0.0, 1.0};
    }
    return {v.x / len, v.y / len, v.z / len};
  }

  static void compute_fk(
    const std::array<double, 6> & q,
    Mat4 & out_link6,
    Mat4 & out_cam) noexcept
  {
    std::array<double, 6> qc{};
    for (std::size_t i = 0; i < 6; ++i) {
      qc[i] = std::isfinite(q[i]) ? q[i] : 0.0;
    }
    const Mat4 t1 = Mat4::translate(0.0, 0.0, 0.12) * Mat4::rot_z(qc[0]);
    const Mat4 t2 = t1 * Mat4::translate(0.0, 0.0, 0.10) * Mat4::rot_y(qc[1]);
    const Mat4 t3 = t2 * Mat4::translate(0.0, 0.0, 0.35) * Mat4::rot_y(qc[2]);
    const Mat4 t4 = t3 * Mat4::translate(0.20, 0.0, 0.0) * Mat4::rot_x(qc[3]);
    const Mat4 t5 = t4 * Mat4::translate(0.15, 0.0, 0.0) * Mat4::rot_y(qc[4]);
    out_link6 = t5 * Mat4::translate(0.10, 0.0, 0.0) * Mat4::rot_x(qc[5]);
    out_cam = out_link6 * Mat4::translate(0.04, 0.0, 0.05) * Mat4::rot_y(0.3);
  }

  static void add_quad(
    std::vector<Triangle> & tris,
    const Vec3 & p0, const Vec3 & p1, const Vec3 & p2, const Vec3 & p3,
    Color col, bool unlit = false)
  {
    tris.push_back({p0, p1, p2, col, unlit});
    tris.push_back({p0, p2, p3, col, unlit});
  }

  static void add_box(
    std::vector<Triangle> & tris,
    double sx, double sy, double sz,
    const Mat4 & xf, Color col, bool unlit = false)
  {
    const double hx = sx * 0.5;
    const double hy = sy * 0.5;
    const double hz = sz * 0.5;
    const auto tp = [&xf](double x, double y, double z) { return xf.transform_point({x, y, z}); };

    // +Z, -Z, +X, -X, +Y, -Y (CCW outward)
    add_quad(tris, tp(-hx, -hy, hz), tp(hx, -hy, hz), tp(hx, hy, hz), tp(-hx, hy, hz), col, unlit);
    add_quad(tris, tp(-hx, hy, -hz), tp(hx, hy, -hz), tp(hx, -hy, -hz), tp(-hx, -hy, -hz), col, unlit);
    add_quad(tris, tp(hx, -hy, -hz), tp(hx, hy, -hz), tp(hx, hy, hz), tp(hx, -hy, hz), col, unlit);
    add_quad(tris, tp(-hx, hy, -hz), tp(-hx, -hy, -hz), tp(-hx, -hy, hz), tp(-hx, hy, hz), col, unlit);
    add_quad(tris, tp(hx, hy, -hz), tp(-hx, hy, -hz), tp(-hx, hy, hz), tp(hx, hy, hz), col, unlit);
    add_quad(tris, tp(-hx, -hy, -hz), tp(hx, -hy, -hz), tp(hx, -hy, hz), tp(-hx, -hy, hz), col, unlit);
  }

  static void add_cylinder(
    std::vector<Triangle> & tris,
    double radius, double height, int segs,
    const Mat4 & xf, Color side_col, Color cap_col, bool unlit = false)
  {
    const double hz = height * 0.5;
    const Vec3 top_c = xf.transform_point({0.0, 0.0, hz});
    const Vec3 bot_c = xf.transform_point({0.0, 0.0, -hz});
    constexpr double kTwoPi = 6.28318530717958647692;

    for (int i = 0; i < segs; ++i) {
      const double a0 = kTwoPi * static_cast<double>(i) / segs;
      const double a1 = kTwoPi * static_cast<double>(i + 1) / segs;
      const double x0 = radius * std::cos(a0);
      const double y0 = radius * std::sin(a0);
      const double x1 = radius * std::cos(a1);
      const double y1 = radius * std::sin(a1);

      const Vec3 b0 = xf.transform_point({x0, y0, -hz});
      const Vec3 b1 = xf.transform_point({x1, y1, -hz});
      const Vec3 t1 = xf.transform_point({x1, y1, hz});
      const Vec3 t0 = xf.transform_point({x0, y0, hz});

      add_quad(tris, b0, b1, t1, t0, side_col, unlit);
      tris.push_back({top_c, t0, t1, cap_col, unlit});
      tris.push_back({bot_c, b1, b0, cap_col, unlit});
    }
  }

  void build_static_scene()
  {
    static_tris_.clear();
    const Color c_floor{28, 34, 44};
    const Color c_floor_grid{48, 60, 78};
    const Color c_wall{24, 30, 40};
    const Color c_wall_teal{24, 150, 145};
    const Color c_obsidian{38, 42, 50};
    const Color c_gunmetal{74, 82, 94};
    const Color c_wb_grid{58, 66, 78};
    const Color c_amber{235, 145, 28};
    const Color c_red{210, 44, 48};
    const Color c_green{34, 165, 96};
    const Color c_blue{42, 112, 224};
    const Color c_silver{185, 192, 202};
    const Color c_teal{28, 175, 168};

    // Floor at z = -0.78 + subtle grid strips + safety perimeter border
    add_quad(
      static_tris_,
      {-2.5, -2.5, -0.78}, {2.5, -2.5, -0.78}, {2.5, 2.5, -0.78}, {-2.5, 2.5, -0.78},
      c_floor, true);
    for (int i = -4; i <= 4; ++i) {
      const double p = static_cast<double>(i) * 0.5;
      add_quad(
        static_tris_,
        {-2.0, p - 0.008, -0.779}, {2.0, p - 0.008, -0.779},
        {2.0, p + 0.008, -0.779}, {-2.0, p + 0.008, -0.779},
        c_floor_grid, true);
      add_quad(
        static_tris_,
        {p - 0.008, -2.0, -0.779}, {p + 0.008, -2.0, -0.779},
        {p + 0.008, 2.0, -0.779}, {p - 0.008, 2.0, -0.779},
        c_floor_grid, true);
    }

    // Floor amber safety perimeter (x in [-0.45, 1.18], y in [-0.68, 0.68])
    const double w = 0.06;
    add_quad(static_tris_, {-0.45, -0.68, -0.777}, {1.18, -0.68, -0.777}, {1.18, -0.68 + w, -0.777}, {-0.45, -0.68 + w, -0.777}, c_amber, true);
    add_quad(static_tris_, {-0.45, 0.68 - w, -0.777}, {1.18, 0.68 - w, -0.777}, {1.18, 0.68, -0.777}, {-0.45, 0.68, -0.777}, c_amber, true);
    add_quad(static_tris_, {-0.45, -0.68 + w, -0.777}, {-0.45 + w, -0.68 + w, -0.777}, {-0.45 + w, 0.68 - w, -0.777}, {-0.45, 0.68 - w, -0.777}, c_amber, true);
    add_quad(static_tris_, {1.18 - w, -0.68 + w, -0.777}, {1.18, -0.68 + w, -0.777}, {1.18, 0.68 - w, -0.777}, {1.18 - w, 0.68 - w, -0.777}, c_amber, true);

    // Back studio wall at x = 1.65 with teal accent strip
    add_box(static_tris_, 0.06, 4.0, 2.4, Mat4::translate(1.65, 0.0, 0.42), c_wall);
    add_box(static_tris_, 0.07, 3.6, 0.035, Mat4::translate(1.64, 0.0, 0.35), c_wall_teal, true);

    // Robot pedestal (0, 0, z in [-0.78, 0.0])
    add_cylinder(static_tris_, 0.11, 0.78, 12, Mat4::translate(0.0, 0.0, -0.39), c_obsidian, c_gunmetal);

    // Workbench frame legs + front safety rail + gunmetal optical breadboard top (top at z = 0.0)
    for (double sx : {-1.0, 1.0}) {
      for (double sy : {-1.0, 1.0}) {
        add_box(static_tris_, 0.045, 0.045, 0.735, Mat4::translate(0.62 + sx * 0.28, sy * 0.41, -0.4125), c_obsidian);
      }
    }
    add_box(static_tris_, 0.65, 0.90, 0.045, Mat4::translate(0.62, 0.0, -0.0225), c_gunmetal);
    add_box(static_tris_, 0.012, 0.84, 0.018, Mat4::translate(0.308, 0.0, -0.07), c_amber, true);
    // Subtle breadboard grid lines on tabletop z = 0.0005
    for (int ix = 0; ix <= 6; ++ix) {
      const double x = 0.32 + static_cast<double>(ix) * 0.10;
      add_quad(static_tris_, {x - 0.002, -0.43, 0.0006}, {x + 0.002, -0.43, 0.0006}, {x + 0.002, 0.43, 0.0006}, {x - 0.002, 0.43, 0.0006}, c_wb_grid, true);
    }
    for (int iy = -4; iy <= 4; ++iy) {
      const double y = static_cast<double>(iy) * 0.10;
      add_quad(static_tris_, {0.31, y - 0.002, 0.0006}, {0.93, y - 0.002, 0.0006}, {0.93, y + 0.002, 0.0006}, {0.31, y + 0.002, 0.0006}, c_wb_grid, true);
    }

    // Target 1: Red cube (0.07^3, yaw 0.25) at (0.52, 0.16, 0.035) + silver waist band
    const Mat4 red_xf = Mat4::translate(0.52, 0.16, 0.035) * Mat4::rot_z(0.25);
    add_box(static_tris_, 0.07, 0.07, 0.07, red_xf, c_red);
    add_box(static_tris_, 0.073, 0.073, 0.012, red_xf, c_silver);

    // Target 2: Green canister (r=0.035, h=0.090) at (0.58, -0.15, 0.045) + silver bands + teal top
    const Mat4 grn_xf = Mat4::translate(0.58, -0.15, 0.045);
    add_cylinder(static_tris_, 0.035, 0.090, 12, grn_xf, c_green, c_green);
    add_cylinder(static_tris_, 0.037, 0.010, 12, Mat4::translate(0.58, -0.15, 0.073), c_silver, c_silver);
    add_cylinder(static_tris_, 0.037, 0.010, 12, Mat4::translate(0.58, -0.15, 0.017), c_silver, c_silver);
    add_cylinder(static_tris_, 0.018, 0.004, 10, Mat4::translate(0.58, -0.15, 0.091), c_teal, c_teal, true);

    // Target 3: Blue cube (0.065^3, yaw -0.40) at (0.70, 0.02, 0.0325) + silver waist band
    const Mat4 blu_xf = Mat4::translate(0.70, 0.02, 0.0325) * Mat4::rot_z(-0.40);
    add_box(static_tris_, 0.065, 0.065, 0.065, blu_xf, c_blue);
    add_box(static_tris_, 0.068, 0.068, 0.011, blu_xf, c_silver);

    // Target 4: Amber target pad (r=0.085, h=0.010) at (0.46, -0.02, 0.005)
    add_cylinder(static_tris_, 0.085, 0.010, 14, Mat4::translate(0.46, -0.02, 0.005), c_obsidian, c_obsidian);
    add_cylinder(static_tris_, 0.068, 0.004, 14, Mat4::translate(0.46, -0.02, 0.010), c_amber, c_amber, true);
    add_cylinder(static_tris_, 0.026, 0.005, 12, Mat4::translate(0.46, -0.02, 0.011), c_obsidian, c_amber, true);

    // Target 5: Divided parts tray (0.14 x 0.20 x 0.024) at (0.83, -0.33, 0.012)
    add_box(static_tris_, 0.14, 0.20, 0.008, Mat4::translate(0.83, -0.33, 0.004), c_obsidian);
    add_box(static_tris_, 0.012, 0.20, 0.022, Mat4::translate(0.83 - 0.064, -0.33, 0.013), c_gunmetal);
    add_box(static_tris_, 0.012, 0.20, 0.022, Mat4::translate(0.83 + 0.064, -0.33, 0.013), c_gunmetal);
    add_box(static_tris_, 0.14, 0.012, 0.022, Mat4::translate(0.83, -0.33 - 0.094, 0.013), c_gunmetal);
    add_box(static_tris_, 0.14, 0.012, 0.022, Mat4::translate(0.83, -0.33, 0.013), c_gunmetal);
    add_box(static_tris_, 0.14, 0.012, 0.022, Mat4::translate(0.83, -0.33 + 0.094, 0.013), c_gunmetal);
  }

  static Color shade_triangle(const Triangle & tri) noexcept
  {
    if (tri.unlit) {
      return tri.base_color;
    }
    const Vec3 n = normalize(cross(tri.p1 - tri.p0, tri.p2 - tri.p0));
    const Vec3 l1 = normalize({-0.45, -0.35, 0.82});
    const Vec3 l2 = normalize({0.55, 0.45, 0.65});
    const double d1 = std::max(0.0, dot(n, l1));
    const double d2 = std::max(0.0, dot(n, l2));
    const double intensity = std::min(1.25, 0.38 + 0.62 * d1 + 0.22 * d2);
    return {
      static_cast<uint8_t>(std::min(255.0, tri.base_color.r * intensity)),
      static_cast<uint8_t>(std::min(255.0, tri.base_color.g * intensity)),
      static_cast<uint8_t>(std::min(255.0, tri.base_color.b * intensity))
    };
  }

  static Vec3 world_to_cam(const Mat4 & t_cam, const Vec3 & p_w) noexcept
  {
    const Vec3 p_rel{p_w.x - t_cam.m[3], p_w.y - t_cam.m[7], p_w.z - t_cam.m[11]};
    return {
      t_cam.m[0] * p_rel.x + t_cam.m[4] * p_rel.y + t_cam.m[8] * p_rel.z,
      t_cam.m[1] * p_rel.x + t_cam.m[5] * p_rel.y + t_cam.m[9] * p_rel.z,
      t_cam.m[2] * p_rel.x + t_cam.m[6] * p_rel.y + t_cam.m[10] * p_rel.z
    };
  }

  void rasterize_cam_tri(
    const Vec3 & a, const Vec3 & b, const Vec3 & c,
    Color col, double fx, double fy, double cx, double cy) noexcept
  {
    const double inv_za = 1.0 / a.x;
    const double inv_zb = 1.0 / b.x;
    const double inv_zc = 1.0 / c.x;

    const double ax = cx + fx * (-a.y * inv_za);
    const double ay = cy + fy * (-a.z * inv_za);
    const double bx = cx + fx * (-b.y * inv_zb);
    const double by = cy + fy * (-b.z * inv_zb);
    const double ccx = cx + fx * (-c.y * inv_zc);
    const double ccy = cy + fy * (-c.z * inv_zc);

    const double area = (bx - ax) * (ccy - ay) - (by - ay) * (ccx - ax);
    if (std::abs(area) < 1e-4) {
      return;
    }
    const double inv_area = 1.0 / area;

    const int min_x = std::max(0, static_cast<int>(std::floor(std::min({ax, bx, ccx}))));
    const int max_x = std::min(static_cast<int>(rw_) - 1, static_cast<int>(std::ceil(std::max({ax, bx, ccx}))));
    const int min_y = std::max(0, static_cast<int>(std::floor(std::min({ay, by, ccy}))));
    const int max_y = std::min(static_cast<int>(rh_) - 1, static_cast<int>(std::ceil(std::max({ay, by, ccy}))));
    if (min_x > max_x || min_y > max_y) {
      return;
    }

    for (int py = min_y; py <= max_y; ++py) {
      const double y = static_cast<double>(py) + 0.5;
      for (int px = min_x; px <= max_x; ++px) {
        const double x = static_cast<double>(px) + 0.5;
        const double w0 = ((bx - ax) * (y - ay) - (by - ay) * (x - ax)) * inv_area;
        const double w1 = ((ccx - bx) * (y - by) - (ccy - by) * (x - bx)) * inv_area;
        const double w2 = 1.0 - w0 - w1;
        if (w0 < -1e-5 || w1 < -1e-5 || w2 < -1e-5) {
          continue;
        }
        // w0 = edge a->b (weight for c), w1 = edge b->c (weight for a), w2 = weight for b
        const double inv_z = w1 * inv_za + w2 * inv_zb + w0 * inv_zc;
        if (inv_z <= 0.0) {
          continue;
        }
        const float depth = static_cast<float>(1.0 / inv_z);
        const std::size_t idx = static_cast<std::size_t>(py) * rw_ + static_cast<std::size_t>(px);
        if (depth < zbuf_[idx]) {
          zbuf_[idx] = depth;
          const std::size_t rgb_idx = idx * 3U;
          half_rgb_[rgb_idx + 0U] = col.r;
          half_rgb_[rgb_idx + 1U] = col.g;
          half_rgb_[rgb_idx + 2U] = col.b;
        }
      }
    }
  }

  void project_and_draw(
    const Triangle & tri, const Mat4 & t_cam,
    double fx, double fy, double cx, double cy) noexcept
  {
    constexpr double kNear = 0.04;
    const Vec3 c0 = world_to_cam(t_cam, tri.p0);
    const Vec3 c1 = world_to_cam(t_cam, tri.p1);
    const Vec3 c2 = world_to_cam(t_cam, tri.p2);

    // Quick reject if all behind near plane
    if (c0.x < kNear && c1.x < kNear && c2.x < kNear) {
      return;
    }

    const Color col = shade_triangle(tri);

    // Fast path: all in front of near plane
    if (c0.x >= kNear && c1.x >= kNear && c2.x >= kNear) {
      rasterize_cam_tri(c0, c1, c2, col, fx, fy, cx, cy);
      return;
    }

    // Sutherland-Hodgman clip against p_c.x >= kNear
    std::array<Vec3, 4> out{};
    int out_count = 0;
    const std::array<Vec3, 3> in{c0, c1, c2};
    for (int i = 0; i < 3; ++i) {
      const Vec3 & cur = in[i];
      const Vec3 & nxt = in[(i + 1) % 3];
      const bool cur_in = cur.x >= kNear;
      const bool nxt_in = nxt.x >= kNear;
      if (cur_in) {
        out[out_count++] = cur;
      }
      if (cur_in != nxt_in) {
        const double t = (kNear - cur.x) / (nxt.x - cur.x);
        out[out_count++] = {
          kNear,
          cur.y + t * (nxt.y - cur.y),
          cur.z + t * (nxt.z - cur.z)
        };
      }
    }

    if (out_count >= 3) {
      rasterize_cam_tri(out[0], out[1], out[2], col, fx, fy, cx, cy);
    }
    if (out_count == 4) {
      rasterize_cam_tri(out[0], out[2], out[3], col, fx, fy, cx, cy);
    }
  }

  void render_half_scene(const std::array<double, 6> & q)
  {
    // Studio obsidian-to-slate vertical gradient backdrop
    for (uint32_t y = 0; y < rh_; ++y) {
      const double t = static_cast<double>(y) / static_cast<double>(rh_);
      const uint8_t r = static_cast<uint8_t>(16.0 + 14.0 * t);
      const uint8_t g = static_cast<uint8_t>(20.0 + 18.0 * t);
      const uint8_t b = static_cast<uint8_t>(28.0 + 24.0 * t);
      for (uint32_t x = 0; x < rw_; ++x) {
        const std::size_t idx = (static_cast<std::size_t>(y) * rw_ + x) * 3U;
        half_rgb_[idx + 0U] = r;
        half_rgb_[idx + 1U] = g;
        half_rgb_[idx + 2U] = b;
      }
    }
    std::fill(zbuf_.begin(), zbuf_.end(), 1e6f);

    Mat4 t_link6;
    Mat4 t_cam;
    compute_fk(q, t_link6, t_cam);

    const double fx = static_cast<double>(rw_) / (2.0 * std::tan(1.047 * 0.5));
    const double fy = fx;
    const double cx = static_cast<double>(rw_) * 0.5;
    const double cy = static_cast<double>(rh_) * 0.5;

    for (const auto & tri : static_tris_) {
      project_and_draw(tri, t_cam, fx, fy, cx, cy);
    }

    // Dynamic parallel gripper jaws attached to link6 so camera sees its own gripper tips
    dynamic_tris_.clear();
    const Color c_jaw{135, 145, 160};
    const Color c_tip{235, 145, 28};
    for (double sy : {-1.0, 1.0}) {
      add_box(dynamic_tris_, 0.065, 0.014, 0.020, t_link6 * Mat4::translate(0.1125, sy * 0.030, 0.0), c_jaw);
      add_box(dynamic_tris_, 0.012, 0.016, 0.022, t_link6 * Mat4::translate(0.142, sy * 0.028, 0.0), c_tip, true);
    }
    for (const auto & tri : dynamic_tris_) {
      project_and_draw(tri, t_cam, fx, fy, cx, cy);
    }
  }

  void upscale_half_to_full(std::vector<uint8_t> & out_rgb) const noexcept
  {
    const std::size_t full_stride = static_cast<std::size_t>(width_) * 3U;
    for (uint32_t y = 0; y < height_; ++y) {
      const uint32_t sy = std::min(rh_ - 1U, y >> 1U);
      const uint8_t * src_row = half_rgb_.data() + static_cast<std::size_t>(sy) * rw_ * 3U;
      uint8_t * dst_row = out_rgb.data() + static_cast<std::size_t>(y) * full_stride;
      for (uint32_t x = 0; x < width_; ++x) {
        const uint32_t sx = std::min(rw_ - 1U, x >> 1U);
        const std::size_t sidx = static_cast<std::size_t>(sx) * 3U;
        const std::size_t didx = static_cast<std::size_t>(x) * 3U;
        dst_row[didx + 0U] = src_row[sidx + 0U];
        dst_row[didx + 1U] = src_row[sidx + 1U];
        dst_row[didx + 2U] = src_row[sidx + 2U];
      }
    }
  }

  void draw_hud_reticle(
    std::vector<uint8_t> & out_rgb,
    uint32_t frame_seq,
    double force_n) const noexcept
  {
    const auto set_px = [&](int x, int y, uint8_t r, uint8_t g, uint8_t b) {
      if (x < 0 || y < 0 || x >= static_cast<int>(width_) || y >= static_cast<int>(height_)) {
        return;
      }
      const std::size_t idx = (static_cast<std::size_t>(y) * width_ + static_cast<std::size_t>(x)) * 3U;
      out_rgb[idx + 0U] = r;
      out_rgb[idx + 1U] = g;
      out_rgb[idx + 2U] = b;
    };

    const int cx = static_cast<int>(width_ / 2U);
    const int cy = static_cast<int>(height_ / 2U);
    for (int d = -8; d <= 8; ++d) {
      if (std::abs(d) >= 2) {
        set_px(cx + d, cy, 45, 220, 210);
        set_px(cx, cy + d, 45, 220, 210);
      }
    }

    // Subtle corner brackets
    const int m = 14;
    const int len = 18;
    const int w = static_cast<int>(width_);
    const int h = static_cast<int>(height_);
    for (int i = 0; i < len; ++i) {
      set_px(m + i, m, 90, 140, 175);
      set_px(m, m + i, 90, 140, 175);
      set_px(w - 1 - m - i, m, 90, 140, 175);
      set_px(w - 1 - m, m + i, 90, 140, 175);
      set_px(m + i, h - 1 - m, 90, 140, 175);
      set_px(m, h - 1 - m - i, 90, 140, 175);
      set_px(w - 1 - m - i, h - 1 - m, 90, 140, 175);
      set_px(w - 1 - m, h - 1 - m - i, 90, 140, 175);
    }

    // Pulsing emerald live-indicator dot in top-right corner
    const double pulse = 0.55 + 0.45 * std::sin(static_cast<double>(frame_seq) * 0.2);
    const uint8_t dot_g = static_cast<uint8_t>(110.0 + 135.0 * pulse);
    const int dx0 = w - 28;
    const int dy0 = 26;
    for (int dy = -4; dy <= 4; ++dy) {
      for (int dx = -4; dx <= 4; ++dx) {
        if (dx * dx + dy * dy <= 16) {
          set_px(dx0 + dx, dy0 + dy, 30, dot_g, 110);
        }
      }
    }

    // Left-margin 12-segment Force Gauge (0..30 N)
    const double clamped_f = std::isfinite(force_n) ? std::clamp(force_n, 0.0, 30.0) : 0.0;
    const int gauge_x0 = 18;
    const int gauge_w = 12;
    const int segs = 12;
    const int seg_h = std::max(4, std::min(11, (h - 120) / (segs + 2)));
    const int seg_gap = 2;
    const int total_h = segs * seg_h + (segs - 1) * seg_gap;
    const int gauge_y_bottom = (h + total_h) / 2;

    const int active_segs = static_cast<int>(std::ceil((clamped_f / 30.0) * segs));
    for (int s = 0; s < segs; ++s) {
      const int y_top = gauge_y_bottom - (s + 1) * seg_h - s * seg_gap;
      const bool lit = (s < active_segs);
      uint8_t sr = 42U, sg = 50U, sb = 64U;
      if (lit) {
        if (s < 4) {
          sr = 38U; sg = 225U; sb = 135U;   // Emerald
        } else if (s < 8) {
          sr = 248U; sg = 170U; sb = 32U;   // Amber
        } else {
          sr = 244U; sg = 58U; sb = 58U;    // Crimson
        }
      }
      for (int dy = 0; dy < seg_h; ++dy) {
        for (int dx = 0; dx < gauge_w; ++dx) {
          set_px(gauge_x0 + dx, y_top + dy, sr, sg, sb);
        }
      }
    }

    // Subtle top/bottom contact alert strip when force > 1.0 N
    if (clamped_f > 1.0) {
      const uint8_t ar = (clamped_f >= 18.0) ? 244U : (clamped_f >= 5.0 ? 248U : 38U);
      const uint8_t ag = (clamped_f >= 18.0) ? 58U : (clamped_f >= 5.0 ? 170U : 225U);
      const uint8_t ab = (clamped_f >= 18.0) ? 58U : (clamped_f >= 5.0 ? 32U : 135U);
      for (int x = 0; x < w; ++x) {
        set_px(x, 0, ar, ag, ab);
        set_px(x, 1, ar, ag, ab);
        set_px(x, h - 2, ar, ag, ab);
        set_px(x, h - 1, ar, ag, ab);
      }
    }
  }

  uint32_t width_;
  uint32_t height_;
  uint32_t rw_;
  uint32_t rh_;
  std::vector<uint8_t> half_rgb_;
  std::vector<float> zbuf_;
  std::vector<Triangle> static_tris_;
  std::vector<Triangle> dynamic_tris_;
  std::array<double, 6> last_q_{};
  bool has_cached_q_{false};
};

}  // namespace external_sdk_bridge
