/* Keep CRT failures visible in unattended Windows simulator runs. */
#ifdef _WIN32
#ifdef __STRICT_ANSI__
#undef __STRICT_ANSI__
#endif
#include <stdlib.h>
#include <windows.h>

__attribute__((constructor)) static void simulatorDiagnostics(void)
{
    _set_error_mode(_OUT_TO_STDERR);
    SetErrorMode(SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX | SEM_NOOPENFILEERRORBOX);
}
#endif
