#include <iostream>
#include <string>
#include <gazebo/transport/transport.hh>
#include "adaptive_lidar_request.pb.h"

int main(int argc, char** argv)
{
  // Defaults
  int hSamples = 64;
  double hRes = 1.0;
  double hMin = -0.6;
  double hMax = 0.6;
  int vSamples = 32;
  double vRes = 1.0;
  double vMin = -0.3;
  double vMax = 0.3;
  double rMin = 0.2;
  double rMax = 4.0;
  double rRes = 0.01;
  double nMean = 0.0;
  double nStd = 0.05;

  // Simple argv parser: key=value
  for (int i = 1; i < argc; ++i)
  {
    std::string a(argv[i]);
    auto eq = a.find('=');
    if (eq == std::string::npos) continue;
    std::string k = a.substr(0, eq);
    std::string v = a.substr(eq + 1);
    try {
      if (k == "hsamples") hSamples = std::stoi(v);
      else if (k == "hres") hRes = std::stod(v);
      else if (k == "hmin") hMin = std::stod(v);
      else if (k == "hmax") hMax = std::stod(v);
      else if (k == "vsamples") vSamples = std::stoi(v);
      else if (k == "vres") vRes = std::stod(v);
      else if (k == "vmin") vMin = std::stod(v);
      else if (k == "vmax") vMax = std::stod(v);
      else if (k == "rmin") rMin = std::stod(v);
      else if (k == "rmax") rMax = std::stod(v);
      else if (k == "rres") rRes = std::stod(v);
      else if (k == "nmean") nMean = std::stod(v);
      else if (k == "nstd") nStd = std::stod(v);
    } catch (...) {
      std::cerr << "Invalid value for " << k << " => " << v << "\n";
    }
  }

  // Init gazebo transport
  gazebo::transport::init();
  gazebo::transport::run();

  gazebo::transport::NodePtr node(new gazebo::transport::Node());
  node->Init();

  gazebo::transport::PublisherPtr pub = node->Advertise<adaptive_lidar_msgs::msgs::AdaptiveLidarRequest>("~/adaptive_lidar");
  pub->WaitForConnection();

  adaptive_lidar_msgs::msgs::AdaptiveLidarRequest msg;
  msg.set_hsamples(hSamples);
  msg.set_hres(hRes);
  msg.set_hminangle(hMin);
  msg.set_hmaxangle(hMax);
  msg.set_vsamples(vSamples);
  msg.set_vres(vRes);
  msg.set_vminangle(vMin);
  msg.set_vmaxangle(vMax);
  msg.set_rmin(rMin);
  msg.set_rmax(rMax);
  msg.set_rres(rRes);
  msg.set_nmean(nMean);
  msg.set_nstd(nStd);

  pub->Publish(msg);
  std::cout << "Published AdaptiveLidarRequest on ~/adaptive_lidar" << std::endl;

  gazebo::transport::fini();
  return 0;
}


