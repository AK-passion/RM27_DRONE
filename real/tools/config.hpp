// 配置辅助函数：封装 YAML 数值、向量等读取，供模块配置加载函数复用。
#pragma once
// Small helpers for the plain-YAML configuration files under real/configs/.
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

// 所有模块共用的 YAML 文件加载和必填参数读取。
namespace tools
{
inline YAML::Node load(const std::string &path)
{
  try {
    return YAML::LoadFile(path);
  } catch (const YAML::Exception &error) {
    throw std::runtime_error("Config " + path + ": " + error.what());
  }
}

// 读取必填字段并转换到指定类型，缺失或类型错误时报告字段名。
template<typename T>
inline T read(const YAML::Node &node, const std::string &key)
{
  try {
    return node[key].as<T>();
  } catch (const YAML::Exception &error) {
    throw std::runtime_error("Config key " + key + ": " + error.what());
  }
}
}  // 结束 tools 命名空间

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

}  // // 所有模块共用的 YAML 文件加载和必填参数读取。
namespace tools
{
inline YAML::Node load(const std::string &path)
{
  try {
    return YAML::LoadFile(path);
  } catch (const YAML::Exception &error) {
    throw std::runtime_error("Config " + path + ": " + error.what());
  }
}

// 读取必填字段并转换到指定类型，缺失或类型错误时报告字段名。
template<typename T>
inline T read(const YAML::Node &node, const std::string &key)
{
  try {
    return node[key].as<T>();
  } catch (const YAML::Exception &error) {
    throw std::runtime_error("Config key " + key + ": " + error.what());
  }
}
}  // 结束 tools 命名空间

namespace rm_drone
