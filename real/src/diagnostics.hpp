#pragma once

#include <string>

// 执行台架诊断命令，返回进程退出码。
int run_diagnostics(int argc, char **argv, const std::string &mode);
