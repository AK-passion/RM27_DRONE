// 配置辅助函数：封装 YAML 数值、向量等读取，供模块配置加载函数复用。
#pragma once
// Small helpers for the plain-YAML configuration files under real/configs/.
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace rm_drone
{

// Returns the named section when present, otherwise the document itself. This
// keeps a module usable with both `main.yaml` sections and a single-module file.
inline YAML::Node configSection(const YAML::Node & root, const std::string & name)
{
  return root[name] ? root[name] : root;
}

template<typename T>
inline T get(const YAML::Node & node, const char * key, const T & fallback)
{
  return node[key] ? node[key].as<T>() : fallback;
}

inline std::vector<double> getVec(const YAML::Node & node, const char * key, const std::vector<double> & fallback)
{
  return node[key] ? node[key].as<std::vector<double>>() : fallback;
}

}  // namespace rm_drone
