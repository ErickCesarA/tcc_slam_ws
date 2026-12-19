// Regression tests for the live EKF initial prediction compatibility layer.
// Uses the installed MRPT and the actual TCC filter configuration, no ROS
// graph, Gazebo, navigation, ground truth or experimental map is needed.
#include <cmath>
#include <iostream>
#include <iomanip>
#include <string>
#include <map>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <mrpt/config/CConfigFile.h>
#include <mrpt/poses/CPose3D.h>
#include "mrpt_ekf_slam_2d/ekf_initial_prediction.hpp"

using Native = mrpt::slam::CRangeBearingKFSLAM2D;
using Fixed = mrpt_ekf_slam_2d::EKFInitialPrediction;
using namespace mrpt::obs;
constexpr double PI = 3.14159265358979323846;
constexpr double TOL = 1e-5;

struct State
{
  mrpt::poses::CPosePDFGaussian pose;
  std::vector<mrpt::math::TPoint2D> landmarks;
  mrpt::math::CVectorDouble mean;
  mrpt::math::CMatrixDouble covariance;
};

State read(Native & f)
{
  State r;
  std::map<unsigned int, mrpt::maps::CLandmark::TLandmarkID> ids;
  f.getCurrentState(r.pose, r.landmarks, ids, r.mean, r.covariance);
  return r;
}

Eigen::MatrixXd cov(const State & s)
{
  Eigen::MatrixXd p(s.covariance.rows(), s.covariance.cols());
  for (Eigen::Index i = 0; i < p.rows(); ++i)
    for (Eigen::Index j = 0; j < p.cols(); ++j)
      p(i,j) = s.covariance(i,j);
  return p;
}

bool valid_cov(const State & s)
{
  const Eigen::MatrixXd p = cov(s);
  if (p.rows() != p.cols() || !p.allFinite() ||
      !p.isApprox(p.transpose(), 1e-9))
    return false;
  Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> es(p);
  return es.info() == Eigen::Success && es.eigenvalues().minCoeff() >= -1e-9;
}

bool pose_is(const State & r, double x, double y, double yaw, std::size_t n)
{
  return std::abs(r.pose.mean.x()-x) < TOL &&
         std::abs(r.pose.mean.y()-y) < TOL &&
         std::abs(std::remainder(r.pose.mean.phi()-yaw,2*PI)) < TOL &&
         r.landmarks.size() == n && valid_cov(r);
}

struct Reference
{
  double x=0, y=0, yaw=0;
  Eigen::Matrix3d p=Eigen::Matrix3d::Zero();
  // Analytic SE(2) prediction independent of the adapter's PDF composition.
  void predict(const CActionRobotMovement2D & motion)
  {
    mrpt::poses::CPosePDFGaussian d;
    d.copyFrom(*motion.poseChange);
    const double dx=d.mean.x(), dy=d.mean.y(), dp=d.mean.phi();
    const double c=std::cos(yaw), s=std::sin(yaw);
    Eigen::Matrix3d F=Eigen::Matrix3d::Identity(), G=F, Q;
    F(0,2)=-s*dx-c*dy;
    F(1,2)= c*dx-s*dy;
    G(0,0)=c; G(0,1)=-s;
    G(1,0)=s; G(1,1)=c;
    for(int i=0;i<3;++i)
      for(int j=0;j<3;++j)
        Q(i,j)=d.cov(i,j);
    p=(F*p*F.transpose()+G*Q*G.transpose()).eval();
    x+=c*dx-s*dy; y+=s*dx+c*dy; yaw=std::remainder(yaw+dp,2*PI);
  }
};

void call_update(Native & f, CActionCollection::Ptr & a,
                 CSensoryFrame::Ptr & sf, const CObservationBearingRange &)
{
  f.processActionObservation(a,sf);
}
void call_update(Fixed & f, CActionCollection::Ptr & a,
                 CSensoryFrame::Ptr & sf, const CObservationBearingRange & o)
{
  f.processLiveActionObservation(a,sf,o);
}

template<typename Filter>
void update(Filter & f,double dx,double dy,double dphi,
            bool landmark=false, double range=2.0, Reference * ref=nullptr)
{
  auto sf=CSensoryFrame::Create();
  auto obs=CObservationBearingRange::Create();
  obs->timestamp=mrpt::Clock::now();
  obs->setSensorPose(mrpt::poses::CPose3D(0,0,0.15,0,0,0));
  obs->minSensorDistance=0.12;
  obs->maxSensorDistance=8.0;
  obs->sensor_std_range=0.08;
  obs->sensor_std_yaw=PI*1.5/180.0;
  obs->sensor_std_pitch=PI*0.1/180.0;
  if(landmark) {
    CObservationBearingRange::TMeasurement lm{};
    lm.range=range; lm.yaw=0.0; lm.pitch=0.0; lm.landmarkID=-1;
    obs->sensedData.push_back(lm);
  }
  sf->insert(obs);
  CActionRobotMovement2D move;
  move.timestamp=obs->timestamp;
  CActionRobotMovement2D::TMotionModelOptions opts;
  opts.modelSelection=CActionRobotMovement2D::mmGaussian;
  opts.gaussianModel.a1=0.034;
  opts.gaussianModel.a2=0.057;
  opts.gaussianModel.a3=0.014;
  opts.gaussianModel.a4=0.097;
  opts.gaussianModel.minStdXY=0.005;
  opts.gaussianModel.minStdPHI=0.05;
  move.computeFromOdometry(mrpt::poses::CPose2D(dx,dy,dphi),opts);
  if(ref) ref->predict(move);
  auto a=CActionCollection::Create();
  a->insert(move);
  call_update(f,a,sf,*obs);
}

bool check(const std::string & name, bool pass, const State & r)
{
  std::cout << std::fixed << std::setprecision(6)
            << (pass?"OK":"FALHOU") << " - " << name
            << " | pose=(" << r.pose.mean.x() << "," << r.pose.mean.y()
            << "," << r.pose.mean.phi() << ") | landmarks=" << r.landmarks.size()
            << " | trace(P)=" << cov(r).trace() << std::endl;
  return pass;
}

bool matches_reference(const State & r, const Reference & ref)
{
  return pose_is(r,ref.x,ref.y,ref.yaw,0) &&
         cov(r).isApprox(ref.p,1e-7);
}

int main(int argc,char** argv)
{
  if(argc!=2) return 2;
  mrpt::config::CConfigFile cfg(argv[1]);
  int pass=0;
  {
    Fixed f; f.loadOptions(cfg);
    update(f,0,0,0);
    const auto r=read(f);
    pass+=check("Origem sem movimento",pose_is(r,0,0,0,0) &&
        cov(r).norm()<1e-12,r);
  }
  {
    Fixed f; f.loadOptions(cfg);
    update(f,0,0,0);
    Reference ref;
    for(int i=0;i<10;++i) update(f,0.1,0,0,false,2.0,&ref);
    const auto r=read(f);
    pass+=check("Predicao antes de landmarks: 1 m e covariancia",
        pose_is(r,1,0,0,0) && matches_reference(r,ref) &&
        cov(r).trace()>0,r);
  }
  {
    Fixed f; f.loadOptions(cfg);
    update(f,0,0,0);
    Reference ref;
    for(int i=0;i<10;++i) update(f,0,0,PI/20,false,2.0,&ref);
    for(int i=0;i<5;++i) update(f,0.1,0,0,false,2.0,&ref);
    const auto r=read(f);
    pass+=check("Rotacao e translacao sem landmarks",
        pose_is(r,0,0.5,PI/2,0) && matches_reference(r,ref),r);
  }
  {
    Fixed f; f.loadOptions(cfg);
    update(f,0,0,0);
    Reference ref;
    for(int i=0;i<10;++i) update(f,0.1,0,0,false,2.0,&ref);
    // First detection has a nonzero increment, which must be applied once.
    update(f,0.2,0,0,true,2.0,&ref);
    const auto r=read(f);
    const Eigen::MatrixXd p=cov(r);
    bool ok=pose_is(r,1.2,0,0,1) &&
      std::abs(r.landmarks[0].x-3.2)<TOL &&
      std::abs(r.landmarks[0].y)<TOL &&
      p.topLeftCorner(3,3).isApprox(ref.p,1e-7) &&
      p.topRightCorner(3,2).norm()>1e-9;
    pass+=check("Primeiro landmark: pose, covariancia e correlacao preservadas",ok,r);
    update(f,0.1,0,0);
    const auto next=read(f);
    pass+=check("Predicao nativa apos a primeira deteccao",
      pose_is(next,1.3,0,0,1) &&
      std::abs(next.landmarks[0].x-3.2)<TOL,next);
  }
  {
    // A first landmark at the origin is the ordinary, already working case:
    // the adapter must exactly preserve native MRPT outputs subsequently.
    Native native; native.loadOptions(cfg);
    Fixed f; f.loadOptions(cfg);
    update(native,0,0,0,true); update(f,0,0,0,true);
    for(int i=0;i<10;++i) {
      update(native,0.1,0,0); update(f,0.1,0,0);
    }
    update(native,0,0,0,true,1.0); update(f,0,0,0,true,1.0);
    const auto a=read(native), b=read(f);
    bool same=pose_is(b,a.pose.mean.x(),a.pose.mean.y(),a.pose.mean.phi(),a.landmarks.size()) &&
      cov(a).isApprox(cov(b),1e-9) && a.mean.size()==b.mean.size();
    for(std::size_t i=0;same && i<a.mean.size();++i)
      same=std::abs(a.mean[i]-b.mean[i])<1e-9;
    pass+=check("Mesmo resultado do MRPT nativo quando landmark inicial existe",same,b);
  }
  {
    // Comparable number of observations to the observed freeze; include
    // heading changes and a delayed first measurement, without special maps.
    Fixed f; f.loadOptions(cfg);
    update(f,0,0,0);
    Reference ref;
    for(int i=0;i<650;++i) {
      const double dyaw=(i%100==0)?0.3:0.0;
      update(f,0.01,0,dyaw,false,2.0,&ref);
    }
    const auto r=read(f);
    pass+=check("650 incrementos sem deteccoes: estado e covariancia finitos",
      matches_reference(r,ref) && cov(r).trace()>0,r);
  }
  constexpr int total=7;
  std::cout << "TOTAL: " << pass << "/" << total
            << " verificacoes OK." << std::endl;
  return pass==total?0:1;
}
