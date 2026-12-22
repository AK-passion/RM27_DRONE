#pragma once
#include <filesystem>
#include <stdexcept>
#include <string>

#include <yaml-cpp/yaml.h>

// 所有模块共用的 YAML 文件加载和必填参数读取。
namespace tools
{
// 两个跟随入口共用位置参数，默认读取可执行文件上一级的 configs/main.yaml。
inline std::string config_path(int argc, char **argv)
{
  if (argc > 2 || (argc == 2 && argv[1][0] == '-'))
    throw std::invalid_argument(std::string("Usage: ") + argv[0] + " [MAIN_YAML]");
  if (argc == 2) return argv[1];
  return (std::filesystem::canonical(argv[0]).parent_path().parent_path() / "configs/main.yaml").string();
}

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

}  // namespace rm_drone
