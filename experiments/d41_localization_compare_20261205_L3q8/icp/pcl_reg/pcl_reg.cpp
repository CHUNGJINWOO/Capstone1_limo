// 시스템에 이미 설치된 PCL 1.12 의 정합기를 같은 입력으로 돌리는 비교 도구(오프라인, ROS·로봇 없음).
// 사용: pcl_reg <목록 파일>   목록 한 줄 = "이름 src.bin tgt.bin m00 ... m33(초기 4x4, 행 우선)"
// bin = float32 x y z r g b 반복. 출력: 한 줄에 "이름 방법 수렴 ms m00 ... m33".
// 학습 메모
//   * p2p      : 점-점 ICP. 가장 단순, 평면 위에서 미끄러지기 어렵다고 착각해 느리게 수렴한다.
//   * p2plane  : 목표 점의 법선 방향 거리만 줄인다(점-평면).
//   * gicp     : 양쪽 점 주변을 작은 평면 분포로 보고 맞춘다(Generalized ICP).
//   * gicp6d   : PCL 의 색 포함 GICP(Lab 색을 대응점 찾기에 더한다). Open3D 의 Colored ICP(Park 2017)와 다른 방법이다.
//   * ndt      : 목표를 복셀마다 정규분포로 바꿔 놓고 맞춘다.
//   VGICP 는 PCL 에 없다(fast_gicp 미설치). 별도 파이썬 구현으로만 본다.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <pcl/features/normal_3d.h>
#include <pcl/point_types.h>
#include <pcl/registration/gicp.h>
#include <pcl/registration/gicp6d.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>

using P = pcl::PointXYZ;
using C = pcl::PointXYZRGBA;
using N = pcl::PointNormal;

static pcl::PointCloud<C>::Ptr load(const std::string& f) {
  auto cloud = pcl::PointCloud<C>::Ptr(new pcl::PointCloud<C>);
  std::ifstream in(f, std::ios::binary);
  float v[6];
  while (in.read(reinterpret_cast<char*>(v), sizeof(v))) {
    C p;
    p.x = v[0]; p.y = v[1]; p.z = v[2];
    p.r = static_cast<std::uint8_t>(v[3]); p.g = static_cast<std::uint8_t>(v[4]); p.b = static_cast<std::uint8_t>(v[5]); p.a = 255;
    cloud->push_back(p);
  }
  return cloud;
}

static pcl::PointCloud<N>::Ptr normals(const pcl::PointCloud<P>::Ptr& c) {
  auto out = pcl::PointCloud<N>::Ptr(new pcl::PointCloud<N>);
  pcl::NormalEstimation<P, N> ne;
  pcl::search::KdTree<P>::Ptr tree(new pcl::search::KdTree<P>);
  ne.setInputCloud(c); ne.setSearchMethod(tree); ne.setKSearch(15);
  ne.compute(*out);
  for (std::size_t i = 0; i < c->size(); ++i) { (*out)[i].x = (*c)[i].x; (*out)[i].y = (*c)[i].y; (*out)[i].z = (*c)[i].z; }
  std::vector<int> idx;
  pcl::removeNaNNormalsFromPointCloud(*out, *out, idx);
  return out;
}

template <typename Reg, typename Cloud>
static void run(const std::string& name, const char* method, Reg& reg, const Cloud& src, const Cloud& tgt, const Eigen::Matrix4f& init,
                const Eigen::Matrix4f& post = Eigen::Matrix4f::Identity()) {
  // 환경변수 ONLY 가 있으면 그 방법만 돈다(방법별 메모리·시간 측정용).
  if (const char* only = std::getenv("ONLY")) if (std::string(only) != method) return;
  auto t0 = std::chrono::steady_clock::now();
  Eigen::Matrix4f T = init;
  bool ok = false;
  try {
    reg.setInputSource(src); reg.setInputTarget(tgt);
    typename std::remove_reference<decltype(*src)>::type aligned;
    reg.align(aligned, init);
    ok = reg.hasConverged();
    T = reg.getFinalTransformation();
  } catch (const std::exception& e) {
    std::cerr << name << " " << method << " " << e.what() << "\n";
  }
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  T = (T * post).eval();   // 미리 옮긴 입력이면 원래 입력 기준 변환으로 되돌린다
  std::printf("%s %s %d %.2f", name.c_str(), method, ok ? 1 : 0, ms);
  for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) std::printf(" %.7f", T(r, c));
  std::printf("\n");
}

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  std::ifstream list(argv[1]);
  std::string line;
  while (std::getline(list, line)) {
    std::istringstream s(line);
    std::string name, fs, ft;
    s >> name >> fs >> ft;
    Eigen::Matrix4f init;
    for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) s >> init(r, c);
    if (!s) continue;
    auto cs = load(fs), ct = load(ft);
    if (cs->size() < 100 || ct->size() < 100) { std::cerr << name << " too few points\n"; continue; }
    pcl::PointCloud<P>::Ptr a(new pcl::PointCloud<P>), b(new pcl::PointCloud<P>);
    pcl::copyPointCloud(*cs, *a); pcl::copyPointCloud(*ct, *b);
    {
      pcl::IterativeClosestPoint<P, P> r;
      r.setMaxCorrespondenceDistance(0.35); r.setMaximumIterations(50); r.setTransformationEpsilon(1e-8);
      run(name, "pcl_p2p", r, a, b, init);
    }
    {
      auto an = normals(a), bn = normals(b);
      pcl::IterativeClosestPointWithNormals<N, N> r;
      r.setMaxCorrespondenceDistance(0.35); r.setMaximumIterations(50); r.setTransformationEpsilon(1e-8);
      run(name, "pcl_p2plane", r, an, bn, init);
    }
    {
      pcl::GeneralizedIterativeClosestPoint<P, P> r;
      r.setMaxCorrespondenceDistance(0.35); r.setMaximumIterations(50); r.setTransformationEpsilon(1e-6);
      run(name, "pcl_gicp", r, a, b, init);
    }
    {
      pcl::GeneralizedIterativeClosestPoint6D r(0.032f);
      r.setMaxCorrespondenceDistance(0.35); r.setMaximumIterations(50); r.setTransformationEpsilon(1e-6);
      // PCL 1.12 의 GICP6D 는 align() 의 초기값이 항등이 아니면 입력을 그대로 돌려주는 모습이었다(synth3d_r1, sim3d_r1).
      // 그래서 원본 점을 초기값으로 미리 옮기고 항등에서 시작한 뒤, 결과에 초기값을 곱해 되돌린다.
      auto moved = pcl::PointCloud<C>::Ptr(new pcl::PointCloud<C>(*cs));
      for (auto& p : *moved) {
        Eigen::Vector4f q = init * Eigen::Vector4f(p.x, p.y, p.z, 1.0f);
        p.x = q.x(); p.y = q.y(); p.z = q.z();
      }
      run(name, "pcl_gicp6d_color", r, moved, ct, Eigen::Matrix4f::Identity(), init);
    }
    {
      pcl::NormalDistributionsTransform<P, P> r;
      r.setResolution(0.4f); r.setStepSize(0.1); r.setMaximumIterations(50); r.setTransformationEpsilon(1e-6);
      run(name, "pcl_ndt", r, a, b, init);
    }
    std::fflush(stdout);
  }
  return 0;
}
