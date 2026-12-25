/*
 * SPDX-License-Identifier: GPL-2.0-only
 *
 * sa_vio.cpp — LiDAR-anchored direct photometric VIO in information form.
 * See sa_vio.h for the design and conventions.
 */

#include "sa_vio.h"
#include "patch_information.h"
#include "plane_patch_warp.h"
#include <vikit/pinhole_camera.h>

#include <omp.h>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <unordered_map>

namespace
{
inline bool textured(const std::array<float,SA_PATCH_NUM>& samples)
{
  const auto range=std::minmax_element(samples.begin(),samples.end());
  return *range.second-*range.first>=3.f;
}

// A direct residual is only meaningful when the patch represents the same
// surface. The mean alone cannot distinguish two opposite gradients.
inline double patchCorrelation(const std::array<float,SA_PATCH_NUM>& a,
                               const std::array<float,SA_PATCH_NUM>& b)
{
  double sa=0.,sb=0.,aa=0.,bb=0.,ab=0.;
  for(int k=0;k<SA_PATCH_NUM;++k) {
    const double x=a[k], y=b[k];
    sa+=x; sb+=y; aa+=x*x; bb+=y*y; ab+=x*y;
  }
  const double va=aa-sa*sa/SA_PATCH_NUM, vb=bb-sb*sb/SA_PATCH_NUM;
  if(va<1e-6 || vb<1e-6) return 0.;
  return std::min(1.,(ab-sa*sb/SA_PATCH_NUM)/std::sqrt(va*vb));
}

inline double clampVal(double v, double lo, double hi) { return std::min(std::max(v, lo), hi); }

// ⌊v⌋_× skew-symmetric matrix
inline Eigen::Matrix3d hat(const Eigen::Vector3d &v)
{
  Eigen::Matrix3d m;
  m << 0.0, -v(2), v(1), v(2), 0.0, -v(0), -v(1), v(0), 0.0;
  return m;
}
}  // namespace

// ---------------------------------------------------------------------------
// Image sampling helpers
// ---------------------------------------------------------------------------

void SAVioManager::toGray(const cv::Mat &in, cv::Mat &out)
{
  if (in.channels() == 3)
  {
    cv::cvtColor(in, out, cv::COLOR_BGR2GRAY);
  }
  else if (in.channels() == 1)
  {
    out = in;
  }
  else
  {
    out = in;
  }
}

double SAVioManager::sampleBilinear(const cv::Mat &img, double x, double y) const
{
  const int w = img.cols, h = img.rows;
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  if (x0 < 0 || y0 < 0 || x0 >= w - 1 || y0 >= h - 1) return 0.0;
  const double fx = x - x0, fy = y - y0;
  const uint8_t *row0 = img.ptr<uint8_t>(y0);
  const uint8_t *row1 = img.ptr<uint8_t>(y0 + 1);
  const double v00 = row0[x0], v01 = row0[x0 + 1];
  const double v10 = row1[x0], v11 = row1[x0 + 1];
  return (1 - fy) * ((1 - fx) * v00 + fx * v01) + fy * ((1 - fx) * v10 + fx * v11);
}

void SAVioManager::sampleCross(const cv::Mat &img, const V2D &px, std::array<float, SA_PATCH_NUM> &vals) const
{
  const double rho = static_cast<double>(std::max(1, static_cast<int>(std::floor(cfg_.patch_spacing / 2.0)) - 1));
  const double cx = px[0], cy = px[1];
  const double du[SA_PATCH_NUM] = {0, rho, -rho, 0, 0, rho, -rho, rho, -rho};
  const double dv[SA_PATCH_NUM] = {0, 0, 0, rho, -rho, rho, rho, -rho, -rho};
  for (int k = 0; k < SA_PATCH_NUM; k++)
  {
    vals[k] = static_cast<float>(sampleBilinear(img, cx + du[k], cy + dv[k]));
  }
}

// Check for a repeated local pattern in both directions, without tracking
// a feature or moving the projected measurement to a better pixel.
bool SAVioManager::corridorPatch(const cv::Mat& image,const V2D& center) const {
  const int margin=std::max(1,cfg_.patch_spacing/2-1)+1;
  auto inside=[&](const V2D& p) {
    return p.x()>=margin && p.y()>=margin && p.x()<image.cols-margin && p.y()<image.rows-margin;
  };
  if(!inside(center)) return false;
  std::array<float,SA_PATCH_NUM> ref,a,b;
  sampleCross(image,center,ref);
  if(!textured(ref)) return false;
  for(int axis=0;axis<2;++axis) for(int d:{4,6,8,12}) {
    const V2D shift=d*V2D::Unit(axis);
    if(!inside(center-shift) || !inside(center+shift)) continue;
    sampleCross(image,center-shift,a);
    if(patchCorrelation(a,ref)<.985) continue;
    sampleCross(image,center+shift,b);
    if(patchCorrelation(b,ref)>.985) return false;
  }
  return true;
}

void SAVioManager::gradientAt(double x, double y, double &gx, double &gy) const
{
  // Exact derivative of sampleBilinear().  Interpolating a separately
  // central-differenced gradient image is not the derivative of bilinear
  // intensity sampling and produced large, direction-changing Jacobian errors
  // on the text edges in Bright_Screen_Wall.
  const int w = img_gray_.cols, h = img_gray_.rows;
  const int x0 = static_cast<int>(std::floor(x));
  const int y0 = static_cast<int>(std::floor(y));
  if (x0 < 0 || y0 < 0 || x0 >= w - 1 || y0 >= h - 1)
  {
    gx = gy = 0.0;
    return;
  }
  const double fx = x - x0, fy = y - y0;
  const uint8_t *row0 = img_gray_.ptr<uint8_t>(y0);
  const uint8_t *row1 = img_gray_.ptr<uint8_t>(y0 + 1);
  const double i00 = row0[x0], i01 = row0[x0 + 1];
  const double i10 = row1[x0], i11 = row1[x0 + 1];
  gx = (1.0 - fy) * (i01 - i00) + fy * (i11 - i10);
  gy = (1.0 - fx) * (i10 - i00) + fx * (i11 - i01);
}

// ---------------------------------------------------------------------------
// Projection
// ---------------------------------------------------------------------------

bool SAVioManager::projectPoint(const StatesGroup &x, const V3D &pos_w, V3D &pc, V2D &px) const
{
  // point in IMU frame, then camera frame: pc = Rci·Rᵀ·(pw − p) + Pci
  const V3D p_i = x.rot_end.transpose() * (pos_w - x.pos_end);
  pc = Rci_ * p_i + Pci_;
  if (!pc.allFinite() || pc[2] < cfg_.depth_min) return false;
  px = cam_->world2cam(pc);
  if (!px.allFinite()) return false;
  const int rho = std::max(1, static_cast<int>(std::floor(cfg_.patch_spacing / 2.0)) - 1);
  if (!cam_->isInFrame(px.cast<int>(), rho + 1)) return false;
  if (!valid_mask_.empty()) {
    // Include the bilinear interpolation neighbours and every patch pixel.
    const int u=int(px.x()),v=int(px.y()),margin=rho+1;
    if(u-margin<0 || v-margin<0 || u+margin>=valid_mask_.cols || v+margin>=valid_mask_.rows) return false;
    for(int y=v-margin;y<=v+margin;++y)
      for(int x=u-margin;x<=u+margin;++x) if(!valid_mask_.at<unsigned char>(y,x)) return false;
  }
  return true;
}

std::array<double,4> SAVioManager::recoveryCamera() const
{
  const auto *pin = dynamic_cast<const vk::PinholeCamera *>(cam_);
  if (!pin || pin->d0() != 0. || pin->d1() != 0. || pin->d2() != 0. ||
      pin->d3() != 0. || pin->d4() != 0.) return {};
  return {pin->fx(), pin->fy(), pin->cx(), pin->cy()};
}

cv::Mat SAVioManager::recoveryMask(const cv::Mat &image, const StatesGroup &x) const
{
  if (image.empty() || image.type() != CV_8UC1 || !(recoveryCamera()[0] > 0.) ||
      image.cols != cam_->width() || image.rows != cam_->height() ||
      (!valid_mask_.empty() && (valid_mask_.type() != CV_8UC1 || valid_mask_.size() != image.size())))
    return cv::Mat::zeros(image.size(), CV_8U);
  cv::Mat mask = valid_mask_.empty() ? cv::Mat(image.size(), CV_8U, cv::Scalar(255)) : valid_mask_.clone();
  const int rho = std::max(1, cfg_.patch_spacing/2 - 1);
  const int extent = rho + std::max(0, cfg_.patch_search_px);
  // Include both bilinear neighbours, the full search area and all projected
  // patches used for affine brightness, even if their residuals were rejected.
  const auto exclude = [&](const V2D &p, int r) {
    cv::rectangle(mask, cv::Rect(int(p.x()) - r, int(p.y()) - r, 2*r+2, 2*r+2),
                  cv::Scalar(0), cv::FILLED);
  };
  for (const auto &frame : window_) {
    for (const auto &obs : frame.obs) {
      V3D now;
      V2D px;
      if (!projectPoint(x, obs.pos_w, now, px)) continue;
      exclude(px, extent);
      if (!cfg_.plane_patch_warp_en) continue;
      const M3D R_ref_w = Rci_ * frame.R_w.transpose();
      const V3D reference = R_ref_w * (obs.pos_w - frame.p_w) + Pci_;
      const M3D R_now_ref = Rci_ * x.rot_end.transpose() * R_ref_w.transpose();
      std::array<V2D,SA_PATCH_NUM> warped;
      if (yh_livo::warpPlanePatch(*cam_, obs.px_ref, reference, R_ref_w * obs.normal_w,
                                  now, R_now_ref, rho, cfg_.depth_min, warped))
        for (const auto &sample : warped) exclude(sample, 0);
    }
  }
  // An active observation can outlive its source frame during window turnover.
  for (const auto &point : used_points_) {
    V3D pc;
    V2D px;
    if (projectPoint(x, point, pc, px)) exclude(px, extent);
  }
  return mask;
}

void SAVioManager::collectFramePhotometric(const SAWindowFrame &f, const StatesGroup &x,
                                           std::vector<PhotoResid> &out) const
{
  out.clear();
  const double eps = 1e-6;
  const double sigma2 = cfg_.sigma_px * cfg_.sigma_px;
  const auto resid = [&](const StatesGroup &xx, const SAObservation &obs) -> double {
    V3D pc2;
    V2D px2;
    if (!projectPoint(xx, obs.pos_w, pc2, px2)) return 0.0;
    std::array<float, SA_PATCH_NUM> cur2;
    sampleCross(f.img, px2, cur2);
    double s = 0.0;
    for (int k = 0; k < SA_PATCH_NUM; k++)
      s += cur2[k] - static_cast<float>(f.alpha * obs.ref_intensities[k] + f.beta);
    return s / SA_PATCH_NUM;
  };
  for (const auto &obs : f.obs)
  {
    V3D pc;
    V2D px;
    if (!projectPoint(x, obs.pos_w, pc, px)) continue;
    if ((px - obs.px_ref).norm() < cfg_.parallax_min_px) continue;
    std::array<float, SA_PATCH_NUM> cur;
    sampleCross(f.img, px, cur);
    double rsum = 0.0;
    for (int k = 0; k < SA_PATCH_NUM; k++)
      rsum += cur[k] - static_cast<float>(f.alpha * obs.ref_intensities[k] + f.beta);
    const double r = rsum / SA_PATCH_NUM;
    if (std::fabs(r) > cfg_.abs_res_max) continue;
    if (r * r / sigma2 > cfg_.chi2_thres) continue;
    PhotoResid pr;
    pr.r = r;
    pr.w = 1.0 / sigma2;
    for (int dof = 0; dof < 6; dof++)
    {
      StatesGroup xp = x, xm = x;
      V3D e = V3D::Zero();
      if (dof < 3)
      {
        e[dof] = 1.0;
        xp.rot_end = x.rot_end * Exp(e, eps);
        xm.rot_end = x.rot_end * Exp(e, -eps);
      }
      else
      {
        e[dof - 3] = 1.0;
        xp.pos_end += eps * e;
        xm.pos_end -= eps * e;
      }
      pr.J(0, dof) = (resid(xp, obs) - resid(xm, obs)) / (2.0 * eps);
    }
    out.push_back(pr);
  }
}

void SAVioManager::computeProjectionJacobian(const V3D &pc, MD(2, 3) &J) const
{
  // Eq. 24 requires the Jacobian of the ACTUAL camera model.  world2cam()
  // applies radial/tangential distortion for this dataset (and may implement
  // equidistant/fisheye models elsewhere), while the old closed form assumed
  // an undistorted pinhole.  A centred numerical derivative keeps projection
  // and Jacobian exactly consistent for every vk::AbstractCamera model.
  for (int k = 0; k < 3; k++)
  {
    const double eps = 1e-6 * std::max(1.0, std::fabs(pc[k]));
    V3D p_plus = pc;
    V3D p_minus = pc;
    p_plus[k] += eps;
    p_minus[k] -= eps;
    J.col(k) = (cam_->world2cam(p_plus) - cam_->world2cam(p_minus)) / (2.0 * eps);
  }
}

// ---------------------------------------------------------------------------
// Affine brightness model (Eq. 21)
// ---------------------------------------------------------------------------

void SAVioManager::projectAndEstimateAffine(const StatesGroup &x0, SAWindowFrame &f,
                                            std::vector<ProjectedPatch> &patches) const
{
  // Accumulate the 2×2 normal equations over every pixel of every
  // observation's sparse cross pattern (Eq. 21), weighted by the frozen
  // reference gradient magnitude (constant for the observation).
  double A11 = 0, A12 = 0, A22 = 0, c1 = 0, c2 = 0;
  int used = 0;
  for (const auto &obs : f.obs)
  {
    patches.emplace_back();
    auto& patch=patches.back();
    patch.valid=projectPoint(x0, obs.pos_w, patch.pc, patch.px);
    if (!patch.valid) continue;
    auto& cur=patch.cur;
    if (cfg_.plane_patch_warp_en) {
      const M3D R_ref_w=Rci_*f.R_w.transpose();
      const V3D ref=R_ref_w*(obs.pos_w-f.p_w)+Pci_;
      const M3D R_now_ref=Rci_*x0.rot_end.transpose()*R_ref_w.transpose();
      const int rho=std::max(1,cfg_.patch_spacing/2-1);
      patch.valid=yh_livo::warpPlanePatch(*cam_,obs.px_ref,ref,R_ref_w*obs.normal_w,
                                         patch.pc,R_now_ref,rho,cfg_.depth_min,patch.warped);
      if (!patch.valid) continue;
      for(int k=0;k<SA_PATCH_NUM;++k) {
        const auto& uv=patch.warped[k];
        // A warped footprint can extend outside the original mask test.
        if(!valid_mask_.empty()) {
          const int u=int(uv.x()),v=int(uv.y());
          if(u+1>=valid_mask_.cols || v+1>=valid_mask_.rows ||
             !valid_mask_.at<uchar>(v,u) || !valid_mask_.at<uchar>(v,u+1) ||
             !valid_mask_.at<uchar>(v+1,u) || !valid_mask_.at<uchar>(v+1,u+1)) {
            patch.valid=false;
            break;
          }
        }
        cur[k]=static_cast<float>(sampleBilinear(img_gray_,uv.x(),uv.y()));
      }
      if(!patch.valid) continue;
    } else {
      sampleCross(img_gray_, patch.px, cur);
    }
    // Do not let a masked / textureless patch determine brightness for
    // its still-visible neighbours.
    if(cfg_.local_quality_en && (!textured(cur) || !textured(obs.ref_intensities) ||
        patchCorrelation(cur,obs.ref_intensities)<.8)) continue;
    const double w = cfg_.affine_equal_weight ? 1.0 : obs.ref_grad_mag;
    for (int k = 0; k < SA_PATCH_NUM; k++)
    {
      const double iref = obs.ref_intensities[k];
      const double icur = cur[k];
      A11 += w * iref * iref;
      A12 += w * iref;
      A22 += w;
      c1 += w * icur * iref;
      c2 += w * icur;
      used++;
    }
  }
  if (used == 0) return;

  const double det = A11 * A22 - A12 * A12;
  if (std::fabs(det) < 1e-9) return;

  const double alpha = clampVal((A22 * c1 - A12 * c2) / det, cfg_.alpha_min, cfg_.alpha_max);
  const double beta = clampVal((A11 * c2 - A12 * c1) / det, cfg_.beta_min, cfg_.beta_max);
  f.alpha = alpha;
  f.beta = beta;
  f.wcam = std::exp(-std::max(std::fabs(std::log(alpha)) - cfg_.delta_alpha, 0.0));
}

// ---------------------------------------------------------------------------
// Pre-loop visual information form (Sect. VI-D/G)
// ---------------------------------------------------------------------------

bool SAVioManager::buildVisualInfoForm(const cv::Mat &img_in, const StatesGroup &x0, InfoForm6 &out,
                                       double &q, double frame_time)
{
  out.reset();
  q = 0.0;
  n_valid_ = n_rej_ = 0;
  local_={};
  if(cfg_.local_quality_en) q_last_=rrms_last_=0.;
  used_points_.clear();
  int g_proj = 0, g_view = 0, g_plx = 0, g_abs = 0, g_chi2 = 0;
  res_mean_ = 0.0;
  res_cnt_ = 0;

  if (cam_ == nullptr || img_in.empty()) return false;
  if(cfg_.reference_age_s>0.) {
    // Drop stale anchors before computing residuals or suppressing duplicates.
    if(!std::isfinite(frame_time) || frame_time<=last_image_time_ ||
       (!window_.empty() && frame_time<=window_.back().t))
      window_.clear();
    last_image_time_=frame_time;
    // A slow platform can keep a useful baseline for many image periods.
    // Expire by last corroborated use, never by the most recent image alone.
    window_.erase(std::remove_if(window_.begin(),window_.end(),[&](const SAWindowFrame& f){
      return frame_time-std::max(f.t,f.last_supported)>cfg_.reference_age_s;
    }),window_.end());
  }

  // Resize to the camera-model resolution: all projection coordinates come
  // from the scaled camera model (e.g. 1280x1024 -> 640x512 at scale 0.5).
  // Sampling the raw full-res image with scaled coordinates would offset
  // every pixel by 2x (this corrupted the point-cloud colors).
  // NOTE: dst must be a fresh Mat — cv::resize(src, dst) with dst aliasing
  // src (shallow copy of the same buffer) is UB and crashes inside TBB
  // (observed via ASAN: SEGV in libopencv_imgproc resize).
  cv::Mat img;
  if (img_in.cols != cam_->width() || img_in.rows != cam_->height())
    cv::resize(img_in, img, cv::Size(cam_->width(), cam_->height()), 0, 0, cv::INTER_LINEAR);
  else
    img = img_in;

  img_cp_ = img.clone();
  toGray(img, img_gray_);

  // The first frame has no reference window yet, but the exact current image
  // must still be available to the explicit colour path.
  if (window_.empty()) return false;

  const double cos_theta_max = std::cos(cfg_.theta_max_deg * M_PI / 180.0);

  // Brightness, robust scale and residuals share the same projections at x0.
  std::vector<ProjectedPatch> tmp;
  size_t count=0;
  for (const auto& f : window_) count+=f.obs.size();
  tmp.reserve(count);
  for (auto &f : window_)
  {
    if(cfg_.local_quality_en) { f.alpha=1.; f.beta=0.; f.wcam=1.; }
    size_t index=tmp.size();
    projectAndEstimateAffine(x0,f,tmp);
    if (cfg_.patch_search_px <= 0) continue;
    for (const auto &obs : f.obs)
    {
      auto& t=tmp[index++];
      if (!t.valid) continue;
      // Robust photometric matching: search a small window around the
      // projected pixel for the best affine-compensated patch match.
      // Tolerates a few pixels of pose error (paper VI-D patch tracking).
      const int r = cfg_.patch_search_px;
      float best_cost = 1e30f;
      V2D best_px = t.px;
      auto best_cur=t.cur;
      for (int dy = -r; dy <= r; dy++)
      {
        for (int dx = -r; dx <= r; dx++)
        {
          const V2D p(t.px[0] + dx, t.px[1] + dy);
          std::array<float, SA_PATCH_NUM> cur;
          sampleCross(img_gray_, p, cur);
          float cost = 0.0f;
          for (int k = 0; k < SA_PATCH_NUM; k++)
          {
            const float e = cur[k] - static_cast<float>(f.alpha * obs.ref_intensities[k] + f.beta);
            cost += e * e;
          }
          if (cost < best_cost)
          {
            best_cost = cost;
            best_px = p;
            best_cur = cur;
          }
        }
      }
      t.px = best_px;
      t.cur = best_cur;
    }
  }

  double sum_rrms = 0.0;
  int sum_rrms_n = 0;
  double dbg_sigma_sum = 0.0, dbg_chi_sum = 0.0;
  int dbg_sigma_n = 0;

  // Empirical per-frame residual scale (verifiable noise-model correction):
  //   s_emp = 1.4826 · MAD(r) over observations passing the spatial gates
  //   (proj/view/parallax/absolute) but BEFORE the χ² gate.  With
  //   adaptive_noise_en the innovation gate and information weights use
  //   σ²_eff = max(σ²_paper, s_emp²) so the gate measures relative
  //   outlier-ness instead of an absolute noise floor.  This recovers
  //   visual information in motion segments where the frozen paper σ²
  //   underestimates the true residual variance, while still rejecting
  //   the corridor's outlier tail.
  double s_emp = 0.0;
  if (cfg_.adaptive_noise_en)
  {
    std::vector<double> resid;
    resid.reserve(tmp.size());
    int idx2 = 0;
    for (const auto &f : window_)
    {
      for (const auto &obs : f.obs)
      {
        const ProjectedPatch &t = tmp[idx2++];
        if (!t.valid) continue;
        // Measure scene-wide dispersion before selecting the best matches.
        // The texture and correlation tests below still gate every update.
        const V3D n_c = Rci_ * x0.rot_end.transpose() * obs.normal_w;
        if (std::fabs(n_c.dot(t.pc.normalized())) <= cos_theta_max) continue;
        if ((t.px - obs.px_ref).norm() < cfg_.parallax_min_px) continue;
        if(corridor_quality && !corridorPatch(img_gray_,t.px)) continue;
        const double alpha = f.alpha, beta = f.beta;
        double rsum = 0.0, ssq = 0.0;
        for (int k = 0; k < SA_PATCH_NUM; k++)
        {
          const double e = t.cur[k] - (alpha * obs.ref_intensities[k] + beta);
          rsum += e; ssq += e * e;
        }
        const double rrms = std::sqrt(ssq / SA_PATCH_NUM);
        if (rrms > cfg_.abs_res_max) continue;
        resid.push_back(rsum / SA_PATCH_NUM);
      }
    }
    if (resid.size() >= 8)
    {
      const auto mid=resid.begin()+resid.size()/2;
      std::nth_element(resid.begin(),mid,resid.end());
      const double med=*mid;
      for (double &r : resid) r=std::fabs(r-med);
      std::nth_element(resid.begin(),mid,resid.end());
      const double mad=*mid;
      s_emp = std::max(cfg_.adaptive_noise_min_sigma, 1.4826 * mad);
    }
  }

  std::map<std::pair<int,int>,int> blocks;
  std::set<std::array<int64_t,3>> accepted_depths;
  std::set<std::pair<int,int>> accepted_pixels;
  int idx = 0;
  for (auto &f : window_)
  {
    const int valid_before=n_valid_;
    const int frame_id = f.id;
    for (auto &obs : f.obs)
    {
      const ProjectedPatch &t = tmp[idx++];

      // gate (i): projection validity (depth > dmin, in frame)
      if (!t.valid) { n_rej_++; g_proj++; continue; }
      if(cfg_.local_quality_en && (!textured(t.cur) || !textured(obs.ref_intensities))) {
        ++n_rej_; ++local_.texture; continue;
      }

      if(corridor_quality && !corridorPatch(img_gray_,t.px)) {
        ++n_rej_;++local_.ambiguous;continue;
      }
      const double alpha = f.alpha, beta = f.beta;
      double rrms = 0.0;
      if (cfg_.local_quality_en || !cfg_.rrms_after_gates)
      {
        // Scene-level RRMS is evaluated for every successful projection before
        // any view/parallax/residual gate (current default).
        double sum_sq = 0.0;
        for (int k = 0; k < SA_PATCH_NUM; k++)
        {
          const double e = t.cur[k] - (alpha * obs.ref_intensities[k] + beta);
          sum_sq += e * e;
        }
        rrms = std::sqrt(sum_sq / SA_PATCH_NUM);
        sum_rrms += rrms;
        sum_rrms_n++;
      }

      const double correlation=cfg_.local_quality_en?patchCorrelation(t.cur,obs.ref_intensities):1.;
      if(correlation<.8) { ++n_rej_; ++g_abs; continue; }

      // gate (ii): view angle |n·d̂| > cos θmax
      {
        const V3D n_c = Rci_ * x0.rot_end.transpose() * obs.normal_w;
        const V3D d_hat = t.pc.normalized();
        if (std::fabs(n_c.dot(d_hat)) <= cos_theta_max) { n_rej_++; g_view++; continue; }
      }

      // gate (iii): parallax ‖px − px_ref‖ ≥ δplx
      {
        const double plx = (t.px - obs.px_ref).norm();
        if (plx < cfg_.parallax_min_px) { n_rej_++; g_plx++; continue; }
      }

      // gate (iv): absolute residual rrms ≤ δabs
      if (rrms > cfg_.abs_res_max) { n_rej_++; g_abs++; continue; }

      // Photometric residual (Eq. 23): mean over the 9-pixel cross
      double res_sum = 0.0;
      for (int k = 0; k < SA_PATCH_NUM; k++)
      {
        res_sum += t.cur[k] - (alpha * obs.ref_intensities[k] + beta);
      }
      const double res = res_sum / SA_PATCH_NUM;
      res_mean_ += res;
      res_cnt_++;

      // Jacobian of the scalar residual in Eq. 23.  The residual is the
      // MEAN of the 9 cross-pattern pixel residuals, so its image gradient
      // must be the mean gradient over the same 9 samples.  Using only the
      // centre-pixel gradient (the old code) is not the derivative of the
      // accumulated residual and produces biased high-leverage rotation
      // updates on text/edge-heavy patches.
      const double rho = static_cast<double>(std::max(1, static_cast<int>(std::floor(cfg_.patch_spacing / 2.0)) - 1));
      const double du[SA_PATCH_NUM] = {0, rho, -rho, 0, 0, rho, -rho, rho, -rho};
      const double dv[SA_PATCH_NUM] = {0, 0, 0, rho, -rho, rho, rho, -rho, -rho};
      yh_livo::PatchInformation patch;
      double gx_v = 0.0, gy_v = 0.0;
      for (int k = 0; k < SA_PATCH_NUM; k++)
      {
        double gx_k, gy_k;
        if (cfg_.plane_patch_warp_en)
          gradientAt(t.warped[k].x(),t.warped[k].y(),gx_k,gy_k);
        else
          gradientAt(t.px[0] + du[k], t.px[1] + dv[k], gx_k, gy_k);
        if (cfg_.patch_information_en)
          patch.add(gx_k,gy_k,t.cur[k]-(alpha*obs.ref_intensities[k]+beta));
        gx_v += gx_k;
        gy_v += gy_k;
      }
      gx_v /= SA_PATCH_NUM;
      gy_v /= SA_PATCH_NUM;

      // Image-to-3D gradient chain: ∇Ij = [Ix, Iy]·Jπ ∈ R^{1×3}
      MD(2, 3) Jpi;
      computeProjectionJacobian(t.pc, Jpi);
      Eigen::Matrix<double, 1, 3> grad_3d;
      grad_3d(0) = gx_v * Jpi(0, 0) + gy_v * Jpi(1, 0);
      grad_3d(1) = gx_v * Jpi(0, 1) + gy_v * Jpi(1, 1);
      grad_3d(2) = gx_v * Jpi(0, 2) + gy_v * Jpi(1, 2);

      // Depth-conditioned photometric noise (Eq. 25). The map point and its
      // full world covariance are frozen together at observation creation;
      // rebuilding a historical point's covariance from the current pose
      // would mix coordinate frames.  sigma2_live_cov instead rebuilds Σw
      // from the *current* state covariance via Eq. 12, so degenerate-scene
      // covariance growth is reflected in the innovation gate.
      const M3D R0 = x0.rot_end;
      const M3D Rcw = Rci_ * R0.transpose();
      M3D cov_w_used = obs.sigma_w;
      if (!cfg_.local_quality_en && cfg_.sigma2_live_cov)
      {
        const M3D cross = hat(obs.point_i);
        const M3D Rwl = R0 * Rli_.transpose();
        cov_w_used = Rwl * obs.sigma_b * Rwl.transpose()
                     + R0 * cross * x0.cov.block<3, 3>(0, 0) * cross.transpose() * R0.transpose()
                     + x0.cov.block<3, 3>(3, 3);
      }
      else if (cfg_.sigma2_sensor_only)
      {
        const M3D Rwl = R0 * Rli_.transpose();
        cov_w_used = Rwl * obs.sigma_b * Rwl.transpose();
      }
      const M3D cov_c = Rcw * cov_w_used * Rcw.transpose();
      const double sigpx2 = cfg_.sigma_px * cfg_.sigma_px *
                            (cfg_.patch_mean_noise_en ? (1.0 / SA_PATCH_NUM) : 1.0);
      // Pixel registration error is shared by the entire cross, unlike
      // independent intensity noise. A half-pixel standard deviation keeps
      // high-gradient patches from dominating the other sensors.
      const double alignment=cfg_.local_quality_en?
          .25*(gx_v*gx_v+gy_v*gy_v)+rrms*rrms/SA_PATCH_NUM:0.;
      const double sigma2 = sigpx2 + (grad_3d * cov_c * grad_3d.transpose()).value()+alignment;
      const double sigma2_eff = (cfg_.adaptive_noise_en && s_emp > 0.0)
          ? std::max(sigma2, s_emp * s_emp)
          : sigma2;
      dbg_sigma_sum += std::sqrt(std::max(sigma2, 0.0));
      dbg_chi_sum += res * res / std::max(sigma2_eff, 1e-6);
      dbg_sigma_n++;

      // gate (v): χ² innovation gate r²/σ² ≤ τV
      if (!cfg_.local_quality_en && res * res / std::max(sigma2_eff, 1e-6) > cfg_.chi2_thres) { n_rej_++; g_chi2++; continue; }

      if (!cfg_.local_quality_en && cfg_.rrms_after_gates)
      {
        double sum_sq = 0.0;
        for (int k = 0; k < SA_PATCH_NUM; k++)
        {
          const double e = t.cur[k] - (alpha * obs.ref_intensities[k] + beta);
          sum_sq += e * e;
        }
        rrms = std::sqrt(sum_sq / SA_PATCH_NUM);
        sum_rrms += rrms;
        sum_rrms_n++;
      }

      // Frozen Jacobian (Eq. 24, body-frame error basis; code convention
      // h = +Jᵀ with measurement sign folded into the accumulation):
      //   J_rot   = ∇Ij·⌊pc − Pci⌋_×·Rci
      //   J_trans = ∇Ij·(−Rci·Rᵀ)
      Eigen::Matrix<double, 1, 6> h;
      const V3D pc_minus_ci = t.pc - Pci_;
      // Eq.24 right-invariant (paper): J_rot = ∇Ij·⌊pc−Pci⌋_×·Rci·Rᵀ.
      if (g_right_invariant_en)
        h.block<1, 3>(0, 0) = grad_3d * hat(pc_minus_ci) * Rci_ * R0.transpose();
      else
        h.block<1, 3>(0, 0) = grad_3d * hat(pc_minus_ci) * Rci_;
      h.block<1, 3>(0, 3) = -grad_3d * Rci_ * R0.transpose();

      // Composite weight (Eq. 30): affine confidence × decorrelation.
      // A Huber loss is a non-paper diagnostic and is disabled by default.
      const double whub = cfg_.photometric_huber_en
          ? ((std::fabs(res) > 1e-12)
                 ? std::min(1.0, cfg_.abs_res_max / (2.0 * std::fabs(res)))
                 : 1.0)
          : 1.0;
      const double wdec = 1.0 / std::max(obs.nused, 1);
      double w = whub * f.wcam * wdec / sigma2_eff;
      if(cfg_.local_quality_en) {
        const double innovation=sigma2_eff+(h*x0.cov.topLeftCorner<6,6>()*h.transpose()).value();
        if(!(innovation>0.) || !(w>0.) || !std::isfinite(w) || !std::isfinite(innovation) ||
           res*res>cfg_.chi2_thres*innovation || !h.allFinite() ||
           (!cfg_.patch_information_en && h.squaredNorm()<1e-12)) {
          ++n_rej_; ++g_chi2; continue;
        }
        if (cfg_.patch_information_en) {
          Eigen::Matrix2d shared=Jpi*cov_c*Jpi.transpose();
          if (cfg_.plane_patch_warp_en)
            shared+=yh_livo::warpedRegistrationCovariance(t.warped,rho);
          else
            shared.diagonal().array()+=.25;
          // Preserve the scalar model's noise for a constant-gradient patch.
          const double independent=SA_PATCH_NUM*(sigpx2+(sigma2_eff-sigma2))+rrms*rrms;
          if (!patch.marginalize(independent,shared)) {
            ++n_rej_; ++g_chi2; continue;
          }
        }
        // Shared depth anchors (10 cm world cell) and overlapping target
        // patches must not become independent tracks across reference frames.
        const auto& p=obs.pos_w;
        const std::array<int64_t,3> depth{{std::llround(10*p.x()),std::llround(10*p.y()),std::llround(10*p.z())}};
        const auto pixel=std::make_pair(int(t.px.x()/4),int(t.px.y()/4));
        const auto block=std::make_pair(int(t.px.x()/32),int(t.px.y()/32));
        auto& count=blocks[block];
        if(accepted_depths.count(depth) || accepted_pixels.count(pixel) || count>=4) {
          ++n_rej_; ++local_.duplicate; continue;
        }
        accepted_depths.insert(depth); accepted_pixels.insert(pixel);
        if(++count==1) ++local_.blocks;
        const double scale=std::max(cfg_.delta_rms,1.);
        const double agreement=(correlation-.8)/.2;
        w*=agreement*agreement/(count*(1.+rrms*rrms/(scale*scale)));
        // Reference frame and observation index are stable within a session.
        local_.support_hash^=(uint64_t(uint32_t(frame_id))<<32)|uint32_t(&obs-f.obs.data());
        local_.support_hash*=1099511628211ULL;
      }

      // Accumulate (ΛV, bV) — sign convention: b += w·hᵀ·(−r)
      if (cfg_.patch_information_en) {
        Eigen::Matrix<double,2,6> D;
        D.leftCols<3>()=Jpi*hat(pc_minus_ci)*Rci_;
        if (g_right_invariant_en) D.leftCols<3>()=(D.leftCols<3>()*R0.transpose()).eval();
        D.rightCols<3>()=-Jpi*Rcw;
        // The patch already contains the inverse covariance. Apply only
        // confidence, robust loss and reuse weights, once per anchor.
        const double quality=w*sigma2_eff;
        out.Lambda.noalias() += quality*D.transpose()*patch.H*D;
        out.b.noalias() -= quality*D.transpose()*patch.g;
      } else {
        out.Lambda += w * h.transpose() * h;
        out.b -= w * h.transpose() * res;
      }
      n_valid_++;
      used_points_.push_back(obs.pos_w);

      // Decorrelation counter: incremented each time the observation
      // contributes to ΛV (Eq. 26)
      obs.nused++;
    }
    // Preserve the original pose, patch and reuse count. Renew only if
    // independent gated patches still agree near the original viewpoint.
    if(cfg_.reference_age_s>0. && cfg_.local_quality_en && n_valid_-valid_before>=3 &&
       (x0.pos_end-f.p_w).norm()<2.*cfg_.dup_t_m &&
       Eigen::AngleAxisd(f.R_w.transpose()*x0.rot_end).angle()<2.*cfg_.dup_R_deg*M_PI/180.)
      f.last_supported=frame_time;
  }

  // --- 3. Scene-level quality factor q (Eq. 27–29) ------------------------
  rrms_last_ = (sum_rrms_n > 0) ? (sum_rrms / sum_rrms_n) : 0.0;

  // Diagnostic per-frame information cap: prevents a handful of observations
  // with extreme photometric gradients (near-range, high-contrast) from
  // dominating the joint solve. Scales ΛV and bV isotropically so the
  // directional structure is preserved.
  if (cfg_.lamv_max > 0.0)
  {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es_cap(out.Lambda);
    const double lam_max = es_cap.eigenvalues()(5);
    if (lam_max > cfg_.lamv_max)
    {
      const double s = cfg_.lamv_max / lam_max;
      out.Lambda *= s;
      out.b *= s;
    }
  }

  // Diagnostic / tuning gain: keep the information form's directional
  // structure intact while scaling its magnitude relative to ΛL.
  out.Lambda *= cfg_.info_scale;
  out.b *= cfg_.info_scale;

  double qrms = 1.0;
  if (rrms_last_ > cfg_.delta_rms)
  {
    qrms = std::exp(-(rrms_last_ - cfg_.delta_rms) / cfg_.sigma_rms);
  }
  const double qcnt = std::min(static_cast<double>(n_valid_) / std::max(cfg_.min_obs, 1), 1.0);
  const int n_tot = n_valid_ + n_rej_;
  double qrej = 1.0;
  if (n_tot > 0)
  {
    const double rho = static_cast<double>(n_rej_) / n_tot;
    if (rho > cfg_.rho_max) qrej = 0.0;
    else if (rho > cfg_.rho_min)
      qrej = (cfg_.rho_max - rho) / std::max(cfg_.rho_max - cfg_.rho_min, 1e-6);
  }
  local_.visibility=g_proj;
  local_.photometric=g_abs+g_chi2;
  local_.geometry=g_view+g_plx;
  q = cfg_.local_quality_en ? qcnt*std::min(1.,local_.blocks/4.) : qrms*qcnt*qrej;
  q_last_ = q;

  // Per-frame diagnostics are required by the fail-closed replay harness: they
  // bind q to the individual gate counts and information spectrum.
  double sum_alpha = 0.0, sum_beta = 0.0;
  int nn = 0;
  for (const auto &f : window_)
  {
    sum_alpha += f.alpha;
    sum_beta += f.beta;
    nn++;
  }
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, 6, 6>> es(out.Lambda);
  printf("[ SA-VIO ] valid=%d rej: proj=%d view=%d plx=%d abs=%d chi2=%d | q=%.3f rrms=%.2f s_emp=%.2f"
         " | mean-res=%.3f | alpha=%.2f beta=%.1f | mean-sigma=%.2f mean-chi=%.2f"
         " | lamV=[%.1f %.1f %.1f %.1f %.1f %.1f] | |bV|=%.3f\n",
         n_valid_, g_proj, g_view, g_plx, g_abs, g_chi2, q, rrms_last_,
         s_emp,
         res_cnt_ > 0 ? res_mean_ / res_cnt_ : 0.0,
         nn > 0 ? sum_alpha / nn : 1.0, nn > 0 ? sum_beta / nn : 0.0,
         dbg_sigma_n > 0 ? dbg_sigma_sum / dbg_sigma_n : 0.0,
         dbg_sigma_n > 0 ? dbg_chi_sum / dbg_sigma_n : 0.0,
         es.eigenvalues()(0), es.eigenvalues()(1), es.eigenvalues()(2),
         es.eigenvalues()(3), es.eigenvalues()(4), es.eigenvalues()(5),
         out.b.norm());

  return n_valid_ > 0;
}

// ---------------------------------------------------------------------------
// Observation selection for a new window frame (Sect. VI-B)
// ---------------------------------------------------------------------------

void SAVioManager::selectObservations(const cv::Mat &img, const StatesGroup &x,
                                      const std::vector<pointWithVar> &pv_list,
                                      std::vector<SAObservation> &new_obs)
{
  new_obs.clear();
  if (cam_ == nullptr || pv_list.empty()) return;

  const int w = img.cols, h = img.rows;
  const double cos_theta_max = std::cos(cfg_.theta_max_deg * M_PI / 180.0);
  const int cont_r = static_cast<int>(std::ceil(cfg_.depth_cont_radius_px));

  // 1. Sparse depth image from all LiDAR-anchored points (min depth wins)
  depth_img_ = cv::Mat::zeros(h, w, CV_32FC1);
  for (const auto &pv : pv_list)
  {
    V3D pc;
    V2D px;
    if (!projectPoint(x, pv.point_w, pc, px)) continue;
    const int u = static_cast<int>(px[0]), v = static_cast<int>(px[1]);
    if (u < 0 || v < 0 || u >= w || v >= h) continue;
    float &d = depth_img_.at<float>(v, u);
    if (d <= 0.0f || pc[2] < d) d = static_cast<float>(pc[2]);
  }

  // 2. Gradient energy per point + geometric gates + one-per-cell selection
  struct Cand
  {
    V2D px;
    double depth;
    double sgrad;
    const pointWithVar *pv;
  };
  std::unordered_map<int64_t, Cand> best;  // image cell → best candidate
  auto image_cell_key = [](double u, double v, double cell) -> int64_t {
    const int64_t x = static_cast<int64_t>(std::floor(u / cell));
    const int64_t y = static_cast<int64_t>(std::floor(v / cell));
    return (x * 73856093) ^ (y * 19349663);
  };
  auto world_cell_key = [](const V3D &pw, double gs) -> int64_t {
    const int64_t x = static_cast<int64_t>(std::floor(pw[0] / gs));
    const int64_t y = static_cast<int64_t>(std::floor(pw[1] / gs));
    const int64_t z = static_cast<int64_t>(std::floor(pw[2] / gs));
    return ((x * 73856093) ^ (y * 19349663) ^ (z * 83492791));
  };

  int dbg_norm = 0, dbg_proj = 0, dbg_view = 0, dbg_depth = 0;
  for (const auto &pv : pv_list)
  {
    if (pv.normal.norm() < 0.5) continue;  // need a surface normal
    dbg_norm++;

    V3D pc;
    V2D px;
    if (!projectPoint(x, pv.point_w, pc, px)) continue;
    dbg_proj++;
    const double depth = pc[2];

    // view-angle gate (Eq. 19): |n·d̂| > cos θmax
    const V3D n_c = Rci_ * x.rot_end.transpose() * pv.normal;
    const V3D d_hat = pc.normalized();
    if (std::fabs(n_c.dot(d_hat)) <= cos_theta_max) continue;
    dbg_view++;

    // depth continuity: no valid depth in the 9×9 neighbourhood differing
    // by more than δd from the point's own depth
    const int u0 = static_cast<int>(px[0]), v0 = static_cast<int>(px[1]);
    bool occluded = false;
    for (int dv = -cont_r; dv <= cont_r && !occluded; dv++)
    {
      const int vv = v0 + dv;
      if (vv < 0 || vv >= h) continue;
      const float *row = depth_img_.ptr<float>(vv);
      for (int du = -cont_r; du <= cont_r; du++)
      {
        const int uu = u0 + du;
        if (uu < 0 || uu >= w) continue;
        const float d = row[uu];
        if (d > 0.0f && std::fabs(d - depth) > cfg_.depth_cont_thresh_m)
        {
          occluded = true;
          break;
        }
      }
    }
    if (occluded) continue;
    dbg_depth++;

    // gradient energy (Eq. 18): sgrad = Ix² + Iy² at the projected location
    double gx_v, gy_v;
    gradientAt(px[0], px[1], gx_v, gy_v);
    const double sgrad = gx_v * gx_v + gy_v * gy_v;

    const int64_t key = cfg_.point_select_image_grid
                            ? image_cell_key(px[0], px[1], cfg_.point_image_cell_px)
                            : world_cell_key(pv.point_w, cfg_.point_grid_size);
    auto it = best.find(key);
    if (it == best.end() || sgrad > it->second.sgrad)
    {
      best[key] = Cand{px, depth, sgrad, &pv};
    }
  }
  if (cfg_.debug_obs_gates)
  {
    printf("[ SA-VIO-DBG ] pv=%zu norm=%d proj=%d view=%d depth=%d cand=%zu\n",
           pv_list.size(), dbg_norm, dbg_proj, dbg_view, dbg_depth, best.size());
  }

  // 3. Cap with uniform stride downsampling (preserve spatial coverage)
  std::vector<Cand> cands;
  cands.reserve(best.size());
  for (auto &kv : best) cands.push_back(kv.second);
  if (static_cast<int>(cands.size()) > cfg_.max_obs_per_frame)
  {
    const int stride = static_cast<int>(std::ceil(static_cast<double>(cands.size()) / cfg_.max_obs_per_frame));
    std::vector<Cand> stride_sampled;
    stride_sampled.reserve(cands.size() / stride + 1);
    for (size_t i = 0; i < cands.size(); i += stride) stride_sampled.push_back(cands[i]);
    cands.swap(stride_sampled);
  }

  // 4. Create observations with frozen reference patches
  for (const auto &c : cands)
  {
    SAObservation obs;
    obs.pos_w = c.pv->point_w;
    obs.normal_w = c.pv->normal.normalized();
    // p_L = Rli_ * p_I + Pli_  =>  p_I = Rli_^T * (p_L - Pli_)
    obs.point_i = Rli_.transpose() * (c.pv->point_b - Pli_);
    obs.sigma_b = c.pv->body_var;
    obs.sigma_w = c.pv->var;
    obs.px_ref = c.px;
    obs.depth_ref = c.depth;
    if(corridor_quality && !corridorPatch(img,c.px)) continue;
    sampleCross(img, c.px, obs.ref_intensities);

    // mean reference gradient magnitude over the patch pixels
    double gm = 0.0;
    const double rho = static_cast<double>(std::max(1, static_cast<int>(std::floor(cfg_.patch_spacing / 2.0)) - 1));
    const double du[SA_PATCH_NUM] = {0, rho, -rho, 0, 0, rho, -rho, rho, -rho};
    const double dv[SA_PATCH_NUM] = {0, 0, 0, rho, -rho, rho, rho, -rho, -rho};
    for (int k = 0; k < SA_PATCH_NUM; k++)
    {
      double gxx, gyy;
      gradientAt(c.px[0] + du[k], c.px[1] + dv[k], gxx, gyy);
      gm += std::sqrt(gxx * gxx + gyy * gyy);
    }
    obs.ref_grad_mag = gm / SA_PATCH_NUM;

    obs.nused = 1;
    obs.frame_id = frame_counter_;
    new_obs.push_back(obs);
  }
}

// ---------------------------------------------------------------------------
// Sliding-window advancement
// ---------------------------------------------------------------------------

void SAVioManager::advanceWindow(const cv::Mat &img, const StatesGroup &x,
                                 const std::vector<pointWithVar> &pv_list, double frame_time)
{
  if(cfg_.reference_age_s>0. && !std::isfinite(frame_time)) return;
  // Duplicate-frame suppression: reject near-identical frames
  if (!window_.empty())
  {
    const SAWindowFrame &newest = window_.back();
    const M3D dR = newest.R_w.transpose() * x.rot_end;
    const double ang = (Eigen::AngleAxisd(dR).angle()) * 180.0 / M_PI;
    const double dt = (x.pos_end - newest.p_w).norm();
    const bool refresh=cfg_.reference_age_s>0. &&
        frame_time-std::max(newest.t,newest.last_supported)>=.75*cfg_.reference_age_s;
    if (!refresh && ang < cfg_.dup_R_deg && dt < cfg_.dup_t_m)
    {
      if (cfg_.debug_obs_gates)
        printf("[ SA-VIO-DBG ] dup-suppress: ang=%.4f deg dt=%.4f m (window=%zu)\n",
               ang, dt, window_.size());
      return;
    }
  }

  // Resize to the camera-model resolution (see buildVisualInfoForm note).
  // Fresh dst Mat: cv::resize with an aliased dst is UB (TBB crash).
  cv::Mat img_resized;
  if (img.cols != cam_->width() || img.rows != cam_->height())
    cv::resize(img, img_resized, cv::Size(cam_->width(), cam_->height()), 0, 0, cv::INTER_LINEAR);
  else
    img_resized = img;

  toGray(img_resized, img_gray_);

  SAWindowFrame f;
  f.id = frame_counter_++;
  f.t = frame_time;
  f.R_w = x.rot_end;
  f.p_w = x.pos_end;
  f.alpha = 1.0;
  f.beta = 0.0;
  f.wcam = 1.0;

  selectObservations(img_gray_, x, pv_list, f.obs);
  if(cfg_.reference_age_s>0.) {
    if(f.obs.empty()) return;
    if(cfg_.local_quality_en && std::none_of(f.obs.begin(),f.obs.end(),
          [](const SAObservation& obs){return textured(obs.ref_intensities);})) return;
  }
  f.img = img_gray_.clone();

  window_.push_back(std::move(f));

  // Evict the oldest frame beyond W
  while (static_cast<int>(window_.size()) > cfg_.window_size)
  {
    window_.pop_front();
  }
}

cv::Mat SAVioManager::featureImage(const StatesGroup &state) const
{
  if(img_cp_.empty()) return {};
  cv::Mat overlay;
  if(img_cp_.channels()==1) cv::cvtColor(img_cp_,overlay,cv::COLOR_GRAY2BGR);
  else if(img_cp_.channels()==4) cv::cvtColor(img_cp_,overlay,cv::COLOR_BGRA2BGR);
  else overlay=img_cp_.clone();
  if(!cam_) return overlay;
  const double scale_x=double(overlay.cols)/cam_->width(),scale_y=double(overlay.rows)/cam_->height();
  auto draw=[&](const V3D& point,const cv::Scalar& color,int thickness) {
    V3D camera;V2D pixel;
    if(projectPoint(state,point,camera,pixel))
      cv::circle(overlay,cv::Point(cvRound(pixel.x()*scale_x),cvRound(pixel.y()*scale_y)),2,color,thickness,cv::LINE_AA);
  };
  // Selected reference features are yellow; observations used by the current
  // visual update are green. The raw image remains available for map colouring.
  for(const auto& frame:window_) for(const auto& observation:frame.obs)
    draw(observation.pos_w,cv::Scalar(0,220,255),1);
  for(const auto& point:used_points_) draw(point,cv::Scalar(0,255,0),-1);
  return overlay;
}

void SAVioManager::printStatus() const
{
  printf("[ SA-VIO ] window: %zu frames, valid: %d, rejected: %d, q: %.3f, rrms: %.2f\n",
         window_.size(), n_valid_, n_rej_, q_last_, rrms_last_);
}

V3F SAVioManager::getInterpolatedPixelForViz(const cv::Mat &img, const V2D &pc) const
{
  V3F pixel(0, 0, 0);
  if (img.empty()) return pixel;
  const int w = img.cols, h = img.rows;
  const int x0 = static_cast<int>(std::floor(pc[0]));
  const int y0 = static_cast<int>(std::floor(pc[1]));
  if (x0 < 0 || y0 < 0 || x0 >= w - 1 || y0 >= h - 1) return pixel;
  const double fx = pc[0] - x0, fy = pc[1] - y0;
  if (img.channels() == 1)
  {
    const double v00 = img.at<uint8_t>(y0, x0), v01 = img.at<uint8_t>(y0, x0 + 1);
    const double v10 = img.at<uint8_t>(y0 + 1, x0), v11 = img.at<uint8_t>(y0 + 1, x0 + 1);
    const double v = (1 - fy) * ((1 - fx) * v00 + fx * v01) + fy * ((1 - fx) * v10 + fx * v11);
    pixel = V3F(v, v, v);
  }
  else if (img.channels() == 3)
  {
    const cv::Vec3b &p00 = img.at<cv::Vec3b>(y0, x0), &p01 = img.at<cv::Vec3b>(y0, x0 + 1);
    const cv::Vec3b &p10 = img.at<cv::Vec3b>(y0 + 1, x0), &p11 = img.at<cv::Vec3b>(y0 + 1, x0 + 1);
    for (int c = 0; c < 3; c++)
    {
      const double v = (1 - fy) * ((1 - fx) * p00[c] + fx * p01[c]) + fy * ((1 - fx) * p10[c] + fx * p11[c]);
      pixel[2 - c] = static_cast<float>(v);  // BGR → RGB order
    }
  }
  return pixel;
}
