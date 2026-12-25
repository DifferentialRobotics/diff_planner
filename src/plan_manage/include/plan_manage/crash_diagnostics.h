#pragma once

namespace diff_planner {
// Install fatal-signal stack traces and raise the process core soft limit.
void initializeCrashDiagnostics();
}
