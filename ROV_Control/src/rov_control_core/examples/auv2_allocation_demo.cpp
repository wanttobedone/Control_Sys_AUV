// 本地命令行算例。每行六个物理量，只向标准输出写 JSON，整个程序不依赖 ROS。
#include "rov_control_core/io/auv2_yaml.h"
#include <iomanip>
#include <iostream>
#include <sstream>

namespace
{
template <typename Vector> void writeVector(const Vector &v)
{
  std::cout << "[";
  for (int i = 0; i < v.size(); ++i)
  {
    if (i > 0)
    {
      std::cout << ",";
    }
    std::cout << v(i);
  }
  std::cout << "]";
}
} // namespace

int main(int argc, char **argv)
{
  using namespace rov_control_core;
  if (argc != 2)
  {
    std::cerr << "用法 auv2_allocation_demo <几何.yaml>，标准输入每行 Fx Fy Fz Mx My Mz\n";
    return 2;
  }
  try
  {
    const auto build = Auv2Allocator::create(readAuv2Geometry(YAML::LoadFile(argv[1])));
    if (!build.ok())
    {
      throw std::invalid_argument(build.status().message);
    }
    std::cout << std::setprecision(16);
    std::string line;
    while (std::getline(std::cin, line))
    {
      BodyWrench w;
      std::istringstream input(line);
      for (int i = 0; i < 6; ++i)
      {
        if (!(input >> w(i)))
        {
          throw std::invalid_argument("输入需要六个有限数");
        }
      }
      if (!(input >> std::ws).eof())
      {
        throw std::invalid_argument("输入多于六列");
      }
      const auto result = build.value().allocate(w);
      if (!result.ok())
      {
        throw std::runtime_error(result.status().message);
      }
      const auto &a = result.value();
      std::cout << "{\"rank\":" << a.rank << ",\"iterations\":" << a.iterations << ",\"forces_N\":";
      writeVector(a.forces_N);
      std::cout << ",\"achieved\":";
      writeVector(a.achieved);
      std::cout << ",\"residual\":";
      writeVector(a.residual);
      std::cout << "}\n";
    }
    return 0;
  }
  catch (const std::exception &e)
  {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
