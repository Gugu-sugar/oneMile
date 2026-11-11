// 入口：解析命令行，交给 core::runApp。参数说明见 core/cli.cpp 或运行 --help。
#include <cstdio>
#include <exception>
#include <string>

#include "core/app.h"
#include "core/cli.h"

int main(int argc, char** argv) {
    core::CliArgs args;
    std::string err;
    if (!core::parseCli(argc, argv, args, err)) {
        std::fprintf(stderr, "[FATAL] %s\n%s", err.c_str(), core::cliUsage());
        return 1;
    }
    if (args.help) {
        std::fprintf(stdout, "%s", core::cliUsage());
        return 0;
    }
    try {
        return core::runApp(args);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "[FATAL] %s\n", e.what());
        return 1;
    }
}
