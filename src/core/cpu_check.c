/**
 * @file cpu_check.c
 * @brief Refuse to run on x86-64 CPUs below the build's ISA level.
 *
 * x86-64 builds compile all code for SUPERTOOTH_X86_LEVEL (default
 * x86-64-v3: AVX2/FMA/BMI2; see the top-level CMakeLists.txt). On an older
 * CPU the first such instruction would kill the process with SIGILL at some
 * arbitrary point, so this constructor checks first and exits with a
 * readable message. It runs before main() and is itself compiled for
 * generic x86-64, so it cannot trip over the instructions it guards against.
 *
 * Only built for x86-64 when the level is one of x86-64-v2/v3/v4
 * (src/core/CMakeLists.txt), which also force-links it into every binary via
 * an undefined reference to supertooth_cpu_check_linked: a constructor in a
 * static library is otherwise dropped by the linker.
 */

#ifndef SUPERTOOTH_X86_LEVEL_STR
#error "cpu_check.c is built by CMake with SUPERTOOTH_X86_LEVEL_STR defined"
#endif

#include <unistd.h>

const int supertooth_cpu_check_linked = 1;

__attribute__((constructor(101), target("arch=x86-64")))
static void supertooth_cpu_check(void)
{
    __builtin_cpu_init();
    if (__builtin_cpu_supports(SUPERTOOTH_X86_LEVEL_STR))
        return;

    static const char msg[] =
        "supertooth: this CPU is not supported.\n"
        "This build requires an x86-64 CPU with " SUPERTOOTH_X86_LEVEL_STR
        " support (for x86-64-v3: AVX2, FMA, BMI2 -- Intel Haswell / AMD Zen"
        " or newer).\n";
    ssize_t r = write(STDERR_FILENO, msg, sizeof(msg) - 1u);
    (void)r;
    _exit(1);
}
