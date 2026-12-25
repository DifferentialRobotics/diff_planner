#include <plan_manage/crash_diagnostics.h>
#include <plan_manage/backward.hpp>
#include <sys/resource.h>
#include <cstdio>
#include <cerrno>
#include <cstring>

namespace diff_planner {
void initializeCrashDiagnostics()
{
  static backward::SignalHandling signals;
  if (!signals.loaded())
    std::fprintf(stderr, "[crash] Failed to install some fatal signal handlers.\n");
  struct rlimit limit;
  if (getrlimit(RLIMIT_CORE, &limit) != 0) {
    std::fprintf(stderr, "[crash] getrlimit: %s\n", std::strerror(errno));
    return;
  }
  limit.rlim_cur = limit.rlim_max;
  if (setrlimit(RLIMIT_CORE, &limit) != 0)
    std::fprintf(stderr, "[crash] setrlimit: %s\n", std::strerror(errno));
  else if (limit.rlim_cur == 0)
    std::fprintf(stderr, "[crash] Core hard limit is zero; enable it in the launcher/service.\n");
}
}
